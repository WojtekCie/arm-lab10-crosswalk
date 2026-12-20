"""Seria przejazdów z oceną na podstawie topiców /debug.

  ros2 run crosswalk_evaluation evaluator --ros-args -p attempts:=30 -p label:=hard -p out:=/out

Tylko ten node czyta /debug i niczego stamtąd nie przekazuje rozwiązaniu: wysyła cel akcji
i reset, a po przejeździe zapisuje zdarzenia sędziego. Przy okazji porównuje światło,
lokalizację i śledzenie z prawdą z symulatora.

Wyniki: <out>/<label>_przejazdy.jsonl (jeden wiersz na przejazd), <out>/<label>_percepcja.json.
"""

import json
import math
import os
import time
from collections import Counter, deque

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Empty, String
from tf2_msgs.msg import TFMessage

from crosswalk_interfaces.action import CrossStreet
from crosswalk_interfaces.msg import Scene, TrafficLight

LIGHTS = {TrafficLight.UNKNOWN: 'UNKNOWN', TrafficLight.RED: 'RED',
          TrafficLight.GREEN: 'GREEN', TrafficLight.BLINKING: 'GREEN_BLINKING'}
LANE_DIR = (1, -1)


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Evaluator(Node):
    def __init__(self):
        super().__init__('evaluator')
        self.attempts = self.declare_parameter('attempts', 30).value
        self.label = self.declare_parameter('label', 'default').value
        self.out = self.declare_parameter('out', '/out').value
        self.timeout = self.declare_parameter('timeout', 150.0).value
        os.makedirs(self.out, exist_ok=True)

        self.now = 0.0                     # czas symulacji ze stempli IMU
        self.offset = None                 # zegar sędziego minus czas symulacji
        self.truth = deque(maxlen=60)      # ostatnie 6 s prawdy
        self.offsets = deque(maxlen=100)
        self.events = []
        self.pending = deque()             # pomiary czekające na prawdę z tej samej chwili
        self.anchor = None
        self.settle_until = 0.0            # po resecie lokalizacja jeszcze się ustala

        self.light_pairs = Counter()
        self.false_green = []
        self.loc_err = {'ekf': [], 'odom': []}
        self.car_first = {}                # id przejazdu auta -> odległość pierwszego wykrycia
        self.car_err, self.ped_err, self.ped_count = [], [], Counter()
        self.prev_light = None

        latched = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.reset_pub = self.create_publisher(Empty, '/crosswalk/reset', 1)
        self.client = ActionClient(self, CrossStreet, '/cross_street')
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(String, '/debug/crosswalk/events', self.on_event, 50)
        self.create_subscription(String, '/debug/crosswalk/ground_truth/state', self.on_truth, 20)
        self.create_subscription(TFMessage, '/tf_static', self.on_tf, latched)
        self.create_subscription(Odometry, '/odom', lambda m: self.on_odom('odom', m), 20)
        self.create_subscription(Odometry, '/odometry/filtered', lambda m: self.on_odom('ekf', m), 20)
        self.create_subscription(TrafficLight, '/traffic_light',
                                 lambda m: self.pending.append((sec(m.header.stamp), 'light', m)), 20)
        self.create_subscription(Scene, '/scene',
                                 lambda m: self.pending.append((sec(m.header.stamp), 'scene', m)), 20)

    # ------------------------------------------------------------ subskrypcje
    def on_imu(self, msg):
        self.now = sec(msg.header.stamp)

    def on_event(self, msg):
        e = json.loads(msg.data)
        if e['type'] == 'collision':                # ostatnie 2.5 s ruchu obu uczestników
            key = 'cars' if e['with'] == 'car' else 'pedestrians'
            e['slad'] = [[s['t'], s['robot']['x'], s['robot']['y'], s['robot']['yaw'], o['x'], o['y']]
                         for s in list(self.truth)[-25:] if 'robot' in s
                         for o in s[key] if o['id'] == e['id']]
        self.events.append(e)

    def on_tf(self, msg):
        for t in msg.transforms:
            if t.child_frame_id == 'odom':
                self.anchor = (t.transform.translation.x, t.transform.translation.y,
                               yaw_of(t.transform.rotation))
                self.settle_until = self.now + 1.0

    def on_odom(self, which, msg):
        if self.anchor is None:
            return
        ax, ay, a = self.anchor
        p = msg.pose.pose
        x = ax + math.cos(a) * p.position.x - math.sin(a) * p.position.y
        y = ay + math.sin(a) * p.position.x + math.cos(a) * p.position.y
        self.pending.append((sec(msg.header.stamp), which, (x, y, a + yaw_of(p.orientation))))

    def on_truth(self, msg):
        s = json.loads(msg.data)
        if self.now > 0:
            # zegar scenariusza jest przesunięty względem stempli czujników; mediana z 10 s nie boi się
            # pojedynczych opóźnionych wiadomości (np. przy starcie symulacji)
            self.offsets.append(s['t'] - self.now)
            self.offset = sorted(self.offsets)[len(self.offsets) // 2] if len(self.offsets) >= 20 else None
        self.truth.append(s)
        if self.offset is None:
            return
        newest = s['t'] - self.offset
        while self.pending and self.pending[0][0] <= newest - 0.1:
            t, kind, data = self.pending.popleft()
            self.compare(t, kind, data)

    def truth_at(self, t):
        t += self.offset
        for a, b in zip(self.truth, list(self.truth)[1:]):
            if a['t'] <= t < b['t']:
                return a, b, (t - a['t']) / (b['t'] - a['t'])
        return None

    # ------------------------------------------------------------- porównania
    def compare(self, t, kind, data):
        found = self.truth_at(t)
        if not found or 'robot' not in found[0] or 'robot' not in found[1] or t < self.settle_until:
            return
        a, b, k = found

        def mix(u, v):
            return u + k * (v - u)
        ra, rb = a['robot'], b['robot']
        if math.hypot(rb['x'] - ra['x'], rb['y'] - ra['y']) > 0.5:
            return                                                  # skok przy resecie
        rx, ry = mix(ra['x'], rb['x']), mix(ra['y'], rb['y'])
        if kind in ('ekf', 'odom'):
            dyaw = (data[2] - ra['yaw'] + math.pi) % (2 * math.pi) - math.pi
            self.loc_err[kind].append((math.hypot(data[0] - rx, data[1] - ry), abs(dyaw)))
        elif kind == 'light':
            if ry < -3.5 and a['pedestrian_light'] == b['pedestrian_light']:
                seen = LIGHTS[data.state]
                self.light_pairs[f"{a['pedestrian_light']}->{seen}"] += 1
                if seen == 'GREEN' and a['pedestrian_light'] == 'RED':
                    self.false_green.append({'t': round(a['t'], 2), 'wiek_min': round(data.age_min, 2),
                                             'wiek_maks': round(data.age_max, 2), 'y': round(ry, 2)})
        elif kind == 'scene':
            self.compare_scene(a, b, mix, data, rx, ry)

    def compare_scene(self, a, b, mix, scene, rx, ry):
        if abs(ry) > 4.2:
            return
        later = {c['id']: c for c in b['cars']}
        for c in a['cars']:
            d = later.get(c['id'])
            if d is None:
                continue
            lane = 0 if c['y'] < 0 else 1
            front = LANE_DIR[lane] * mix(c['x'], d['x']) + c['length'] / 2
            if front > -2.0 or front < -45.0:
                if front > 10:
                    self.car_first.pop(c['id'], None)
                continue
            near = [m for m in scene.cars if m.lane == lane and abs(m.front - front) < 2.5]
            if near:
                m = min(near, key=lambda m: abs(m.front - front))
                if c['id'] not in self.car_first and c['speed'] > 5:
                    self.car_first[c['id']] = True
                    self.car_err.append({'pierwsze_wykrycie': -front})
                if m.hits >= 5 and c['speed'] > 3:
                    self.car_err.append({'polozenie': m.front - front, 'predkosc': m.speed - c['speed']})
        later = {p['id']: p for p in b['pedestrians']}
        for p in a['pedestrians']:
            q = later.get(p['id'])
            if q is None:
                continue
            x, y = mix(p['x'], q['x']), mix(p['y'], q['y'])
            if abs(x) > 3.0 or math.hypot(x - rx, y - ry) > 8.0:
                continue
            dist = min((math.hypot(m.x - x, m.y - y) for m in scene.pedestrians), default=9.0)
            self.ped_count['wszyscy'] += 1
            if dist < 0.6:
                self.ped_count['wykryci'] += 1
                self.ped_err.append(dist)

    # -------------------------------------------------------------- przejazdy
    def spin_for(self, seconds):
        end = self.now + seconds
        while self.now < end:
            rclpy.spin_once(self, timeout_sec=0.5)

    def wait_for(self, future):
        while not future.done():
            rclpy.spin_once(self, timeout_sec=0.5)
        return future.result()

    def run(self):
        limit = time.monotonic() + 90.0
        while self.now == 0.0 or self.offset is None or not self.client.server_is_ready():
            rclpy.spin_once(self, timeout_sec=0.5)
            if time.monotonic() > limit:
                raise SystemExit('Symulacja albo rozwiązanie nie wystartowało w 90 s (patrz logi).')
        self.spin_for(3.0)
        path = os.path.join(self.out, f'{self.label}_przejazdy.jsonl')
        for f in (path, path.replace('_przejazdy', '_odrzucone')):
            open(f, 'w').close()
        good = n = 0
        while n < self.attempts:
            # każdy przejazd zaczyna się na czerwonym, co najmniej 8 s przed zielonym
            while self.truth[-1]['pedestrian_light'] != 'RED' or \
                    self.truth[-1]['pedestrian_light_remaining'] < 10.0:
                rclpy.spin_once(self, timeout_sec=0.5)
            self.settle_until = self.now + 2.0       # skok pozy nie jest błędem lokalizacji
            self.reset_pub.publish(Empty())
            self.spin_for(2.0)
            self.events.clear()
            start, wall = self.now, time.monotonic()
            handle = self.wait_for(self.client.send_goal_async(
                CrossStreet.Goal(target=Point(x=0.0, y=6.0), timeout=float(self.timeout))))
            if not handle.accepted:
                self.get_logger().error('cel odrzucony')
                continue
            # bezpiecznik: gdy robot utknie na jezdni albo przed celem, przejazd jest przerywany
            future = handle.get_result_async()
            while not future.done() and self.now < start + self.timeout + 60:
                rclpy.spin_once(self, timeout_sec=0.5)
            result = future.result().result if future.done() else None
            self.spin_for(0.5)
            row = self.summary(n + 1, start, result)
            row['rtf'] = round((self.now - start) / (time.monotonic() - wall), 2)
            if row['rtf'] < 0.9:
                # zwolniona symulacja daje robotowi więcej czasu na obliczenia: powtórka
                with open(path.replace('_przejazdy', '_odrzucone'), 'a') as f:
                    f.write(json.dumps(row, ensure_ascii=False) + '\n')
                continue
            n += 1
            good += row['sukces']
            with open(path, 'a') as f:
                f.write(json.dumps(row, ensure_ascii=False) + '\n')
            self.get_logger().info(f'[{self.label}] {n}/{self.attempts}: '
                                   f'{"OK" if row["sukces"] else "BŁĄD"}  razem {good}/{n}  {row}')
            self.save_perception()
        self.reset_pub.publish(Empty())
        self.spin_for(0.5)

    def summary(self, n, start, result):
        ev = self.events
        crossed = [e for e in ev if e['type'] == 'crossed']
        hits = [e for e in ev if e['type'] == 'collision']
        road = [e for e in hits if abs(e['robot']['y']) < 3.5]
        row = {
            'nr': n, 't': round(start, 1),
            'sukces': bool(crossed and crossed[-1]['result'] == 'SUCCESS'
                           and any(e['type'] == 'goal_reached' for e in ev) and not hits),
            'auto': sum(e['with'] == 'car' for e in hits),
            'auto_na_czerwonym': sum(e.get('red_runner', False) for e in hits),
            'pieszy_jezdnia': sum(e['with'] == 'pedestrian' for e in road),
            'pieszy_chodnik': sum(e['with'] == 'pedestrian' for e in hits if e not in road),
            'naruszenia': [e['violation'] for e in ev if e['type'] == 'violation'],
            'wjazd_na_migajacym': sum(e['type'] == 'warning' for e in ev),
            'near_miss': [round(e['distance'], 2) for e in ev if e['type'] == 'near_miss'],
            'wjazdy': sum(e['type'] == 'entered_road' for e in ev),
            'wycofania': sum(e['type'] == 'aborted' for e in ev),
            'rozpedzone_auta': sum(e['type'] == 'red_runner_at_crosswalk' for e in ev),
            'czas_na_jezdni': round(crossed[-1]['time_on_road'], 2) if crossed else None,
            'kolizje': hits,
        }
        if not crossed:                  # gdzie wszystko stało, gdy robot nie przejechał
            row['stan_koncowy'] = self.truth[-1]
        if result:
            row.update(wynik_akcji=result.message, azyl=result.used_refuge,
                       czekanie=round(result.wait_time, 1), czas=round(self.now - start, 1))
        else:
            row['wynik_akcji'] = 'przekroczony czas'
        return row

    def save_perception(self):
        def stats(v):
            if not v:
                return None
            v = sorted(v)
            return {'n': len(v), 'srednia': round(sum(v) / len(v), 4),
                    'mediana': round(v[len(v) // 2], 4), 'p95': round(v[int(0.95 * len(v))], 4),
                    'min': round(v[0], 4), 'maks': round(v[-1], 4)}
        data = {
            'swiatlo': dict(self.light_pairs), 'falszywe_zielone': self.false_green,
            'lokalizacja': {k: {'polozenie_m': stats([e[0] for e in v]),
                                'kurs_rad': stats([e[1] for e in v])} for k, v in self.loc_err.items()},
            'auta': {'pierwsze_wykrycie_m': stats([e['pierwsze_wykrycie'] for e in self.car_err
                                                   if 'pierwsze_wykrycie' in e]),
                     'blad_polozenia_m': stats([e['polozenie'] for e in self.car_err if 'polozenie' in e]),
                     'blad_predkosci_ms': stats([e['predkosc'] for e in self.car_err if 'predkosc' in e])},
            'piesi': {'blad_polozenia_m': stats(self.ped_err), **self.ped_count},
        }
        with open(os.path.join(self.out, f'{self.label}_percepcja.json'), 'w') as f:
            json.dump(data, f, ensure_ascii=False, indent=1)


def main():
    rclpy.init()
    node = Evaluator()
    try:
        node.run()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
