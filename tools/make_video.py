"""Builds the video from material recorded by record_demo.py.

  python3 make_video.py <output.mp4> <run.pkl> [<run.pkl> ...] [--captions TEXT ...] [--lead SEC] [--fps 25]

1920x1080 layout: overview camera, robot camera with the recognized light, lidar top view
(pedestrians, cars, visible range) and a panel with the robot's decision.
--lead: how many seconds before entering the road to start (default 4); long waits for green are cut out.
"""

import argparse
import math
import pickle
import subprocess

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H = 1920, 1080
BG, PANEL, INK, MUTED = (17, 21, 28), (27, 33, 43), (236, 240, 245), (140, 152, 168)
RED, GREEN, AMBER, BLUE, ORANGE = (255, 82, 82), (72, 214, 120), (255, 196, 61), (86, 170, 255), (255, 146, 43)
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans%s.ttf'
LANE_Y, LANE_DIR = (-1.75, 1.75), (1, -1)

LIGHT = {0: ('NOT VISIBLE', MUTED), 1: ('RED', RED), 2: ('GREEN', GREEN), 3: ('BLINKING', AMBER)}
DECISION = {
    ('APPROACH', ''): ('APPROACH', 'takes a place behind the people', BLUE),
    ('WAITING', ''): ('WAITING', 'watches the light and both lanes', MUTED),
    ('CROSSING', 'GO'): ('CROSSING', 'both lanes free all the way across', GREEN),
    ('CROSSING', 'REFUGE'): ('REFUGE', 'stops between the lanes, lets a car pass', AMBER),
    ('CROSSING', 'RETREAT'): ('RETREAT', 'car not braking, back to the sidewalk', RED),
    ('DEPARTING', ''): ('DEPARTING', 'drives to the goal between people', BLUE),
    ('IDLE', ''): ('GOAL REACHED', '', GREEN),
}


def font(size, bold=False):
    return ImageFont.truetype(FONT % ('-Bold' if bold else ''), size)


F = {k: font(*v) for k, v in {'xl': (46, True), 'l': (30, True), 'm': (22, False),
                              'mb': (22, True), 's': (18, False)}.items()}


def load(path):
    frames = []
    with open(path, 'rb') as f:
        while True:
            try:
                frames.append(pickle.load(f))
            except EOFError:
                return frames


class TopView:
    """Top view drawn only from lidar data and the map."""
    w, h, scale = 1280, 360, 23.0

    def __init__(self):
        img = Image.new('RGB', (self.w, self.h), (44, 50, 60))
        d = ImageDraw.Draw(img)
        d.rectangle((*self.px(-40, 3.5), *self.px(40, -3.5)), fill=(30, 34, 41))
        for i in range(7):
            y = -3 + i
            d.rectangle((*self.px(-2, y + 0.25), *self.px(2, y - 0.25)), fill=(92, 99, 110))
        x = -28.0
        while x < 28:
            if abs(x) > 5:
                d.rectangle((*self.px(x, 0.05), *self.px(x + 1.2, -0.05)), fill=(120, 126, 136))
            x += 2.6
        d.rectangle((*self.px(-5.4, 0), *self.px(-5.0, -3.5)), fill=(150, 156, 166))
        d.rectangle((*self.px(5.0, 3.5), *self.px(5.4, 0)), fill=(150, 156, 166))
        gx, gy = self.px(0, 6)
        d.ellipse((gx - 12, gy - 12, gx + 12, gy + 12), outline=BLUE, width=3)
        self.base = img

    def px(self, x, y):
        return self.w / 2 + x * self.scale, self.h / 2 - y * self.scale

    def draw(self, fr):
        img = self.base.copy()
        d = ImageDraw.Draw(img, 'RGBA')
        x, y, yaw, _ = fr['pose']
        for lane in (0, 1):                       # visible part of the lane the cars come from
            r = min(fr['visible'][lane], 29.0)
            s = LANE_DIR[lane]
            a, b = self.px(x, LANE_Y[lane] + 1.5), self.px(x - s * r, LANE_Y[lane] - 1.5)
            d.rectangle((min(a[0], b[0]), a[1], max(a[0], b[0]), b[1]), fill=(86, 170, 255, 26))
        for px, py, pz in fr['cloud'][::2]:
            u, v = self.px(px, py)
            c = int(90 + 70 * min(1.0, pz / 1.8))
            d.point((u, v), fill=(c, c + 30, c + 50, 255))
        for _, lane, front, rear, speed, _, hits in fr['cars']:
            if hits < 2:
                continue
            s, yl = LANE_DIR[lane], LANE_Y[lane]
            length = max(4.0, min(6.0, front - rear))
            a, b = self.px(s * front, yl + 0.95), self.px(s * (front - length), yl - 0.95)
            standing = speed < 0.5
            col = MUTED if standing else ORANGE
            d.rounded_rectangle((min(a[0], b[0]), a[1], max(a[0], b[0]), b[1]), 7, fill=(*col, 110),
                                outline=(*col, 255), width=3)
            if not standing:
                u, v = self.px(s * (front + 0.4), yl)
                d.line((u, v, u + s * speed * 4, v), fill=(*col, 255), width=4)
            d.text(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), f'{speed * 3.6:.0f}', font=F['s'], anchor='mm', fill=INK)
        for px, py, vx, vy in fr['peds']:
            u, v = self.px(px, py)
            d.ellipse((u - 7, v - 7, u + 7, v + 7), fill=(64, 208, 230, 230))
            if math.hypot(vx, vy) > 0.3:
                d.line((u, v, u + vx * 22, v - vy * 22), fill=(64, 208, 230, 255), width=3)
        c, s = math.cos(yaw), math.sin(yaw)
        body = [self.px(x + c * a - s * b, y + s * a + c * b)
                for a, b in ((.42, 0), (.3, .32), (-.36, .32), (-.36, -.32), (.3, -.32))]
        d.polygon(body, fill=(255, 255, 255, 255), outline=(*BLUE, 255), width=2)
        d.text((14, 10), 'Lidar view: pedestrians, cars [km/h], visible part of the lanes', font=F['s'], fill=(*INK, 255))
        return img


TOP = TopView()


def compose(fr, caption, clock):
    img = Image.new('RGB', (W, H), BG)
    over = Image.fromarray(cv2.cvtColor(cv2.imdecode(fr['overview'], 1), cv2.COLOR_BGR2RGB))
    img.paste(over, (0, 0))
    img.paste(TOP.draw(fr), (0, 720))
    d = ImageDraw.Draw(img)
    if 'camera' in fr:
        cam = cv2.cvtColor(cv2.imdecode(fr['camera'], 1), cv2.COLOR_BGR2RGB)
        cam[:46] = PANEL                                    # hides the debug text of the light node
        img.paste(Image.fromarray(cam), (1280, 0))
        d.text((1296, 12), 'Robot camera', font=F['s'], fill=INK)

    state, maneuver, _, speed, _, _ = fr['status'].split('|')
    title, note, col = DECISION.get((state, maneuver), (state, maneuver, INK))
    if caption == 'end':
        title, note, col = DECISION[('IDLE', '')]
    x0 = 1312
    d.rectangle((1280, 480, W, H), fill=PANEL)
    d.rectangle((1280, 480, 1288, H), fill=col)
    d.text((x0, 506), 'ROBOT DECISION', font=F['s'], fill=MUTED)
    d.text((x0, 532), title, font=F['xl'], fill=col)
    d.text((x0, 592), note, font=F['m'], fill=INK)

    d.line((x0, 642, W - 32, 642), fill=(52, 61, 76), width=2)
    code, age = fr.get('light', (0, -1))
    name, lcol = LIGHT[code]
    on_road = abs(fr['pose'][1]) < 3.5
    d.text((x0, 660), 'LIGHT SEEN BY THE CAMERA', font=F['s'], fill=MUTED)
    d.ellipse((x0, 694, x0 + 34, 728), fill=lcol)
    d.text((x0 + 50, 711), name, font=F['l'], anchor='lm', fill=lcol)
    if age >= 0 and code == 2:
        d.text((W - 32, 711), f'for {age:.1f} s', font=F['m'], anchor='rm', fill=INK)
    elif code == 0 and on_road:
        d.text((W - 32, 711), 'out of view', font=F['m'], anchor='rm', fill=MUTED)

    d.text((x0, 752), 'SPEED', font=F['s'], fill=MUTED)
    v = float(speed)
    v = v if abs(v) >= 0.05 else 0.0
    d.text((x0, 780), f'{v:+.1f} m/s', font=F['l'], fill=INK)
    d.rectangle((x0 + 190, 788, W - 32, 808), fill=(52, 61, 76))
    mid, half = (x0 + 190 + W - 32) / 2, (W - 32 - x0 - 190) / 2
    end = mid + half * max(-1, min(1, v / 1.6))
    d.rectangle((min(mid, end), 788, max(mid, end), 808), fill=col)

    d.text((x0, 840), 'NEAREST CAR MOVING TO THE CROSSING', font=F['s'], fill=MUTED)
    moving = [c for c in fr['cars'] if c[6] >= 3 and c[4] > 1.0 and c[2] < -2.0]
    if moving:
        c = min(moving, key=lambda c: (-2 - c[2]) / c[4])
        braking = c[5] < -1.0
        d.text((x0, 868), f'{-c[2] - 2:.0f} m,  {c[4] * 3.6:.0f} km/h', font=F['l'], fill=INK)
        d.text((W - 32, 886), 'braking' if braking else 'not braking', font=F['mb'], anchor='rm',
               fill=GREEN if braking else RED)
    else:
        d.text((x0, 868), 'none', font=F['l'], fill=GREEN)
    d.line((x0, 932, W - 32, 932), fill=(52, 61, 76), width=2)
    d.text((x0, 952), 'SIMULATION REFEREE', font=F['s'], fill=MUTED)
    text, tcol = judge(fr)
    d.text((x0, 982), text, font=F['mb'], fill=tcol)
    d.text((W - 32, 1046), clock, font=F['s'], anchor='rs', fill=MUTED)
    if caption and caption != 'end':
        d.rounded_rectangle((24, 652, 24 + d.textlength(caption, font=F['mb']) + 36, 700), 10, fill=BG)
        d.text((42, 676), caption, font=F['mb'], anchor='lm', fill=INK)
    return np.asarray(img)


def judge(fr):
    last = fr.get('event')
    if not last:
        return '—', MUTED
    e = last[1]
    kind = e['type']
    if kind == 'entered_road':
        return f'entered, light: {e["pedestrian_light"]}', INK
    if kind == 'red_runner_at_crosswalk':
        return f'red-light runner! {e["speed"] * 3.6:.0f} km/h', RED
    if kind == 'red_runner_scheduled':
        return '—', MUTED
    if kind == 'near_miss':
        return f'car passed the robot at {e["distance"]:.2f} m', AMBER
    if kind == 'collision':
        return 'COLLISION', RED
    if kind == 'aborted':
        return 'robot back on the sidewalk', AMBER
    if kind == 'crossed':
        return f'crossing: {e["result"]}', GREEN if e['result'] == 'SUCCESS' else RED
    if kind == 'goal_reached':
        return 'goal reached, SUCCESS', GREEN
    return kind, INK


def split_waiting(frames, longest=6.0, before=2.0, after=2.5):
    """Splits a run so that the long wait for the next green (after a retreat) is cut out."""
    parts, start, i = [], 0, 0
    waiting = [f['status'].split('|')[0] in ('WAITING', 'APPROACH') for f in frames]
    while i < len(frames):
        if not waiting[i]:
            i += 1
            continue
        j = i
        while j + 1 < len(frames) and waiting[j + 1]:
            j += 1
        if frames[j]['t'] - frames[i]['t'] > longest and i > 0:
            a = next(k for k in range(i, j + 1) if frames[k]['t'] >= frames[i]['t'] + before)
            b = next(k for k in range(i, j + 1) if frames[k]['t'] >= frames[j]['t'] - after)
            parts.append(frames[start:a])
            start = b
        i = j + 1
    return parts + [frames[start:]]


def waiting_card(img, gap):
    img = Image.fromarray((img * 0.35).astype(np.uint8))
    ImageDraw.Draw(img).text((W / 2, H / 2), f'… {gap:.0f} s of waiting for the next green …', font=F['xl'],
                             anchor='mm', fill=INK)
    return np.asarray(img)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('clips', nargs='+')
    ap.add_argument('--captions', nargs='*', default=[])
    ap.add_argument('--lead', type=float, default=4.0)
    ap.add_argument('--fps', type=int, default=25)
    a = ap.parse_args()
    enc = subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}',
         '-r', str(a.fps), '-i', '-', '-c:v', 'libx264', '-crf', '21', '-preset', 'slow',
         '-pix_fmt', 'yuv420p', '-movflags', '+faststart', a.out], stdin=subprocess.PIPE)
    for i, path in enumerate(a.clips):
        frames = [f for f in load(path) if 'status' in f and 'cloud' in f and 'visible' in f]
        enter = next(f['t'] for f in frames if f['status'].startswith('CROSSING'))
        frames = [f for f in frames if f['t'] >= enter - a.lead]
        caption = a.captions[i] if i < len(a.captions) else ''
        t0 = frames[0]['t']
        parts = split_waiting(frames)
        for m, part in enumerate(parts):
            if m:
                gap = part[0]['t'] - parts[m - 1][-1]['t']
                card = waiting_card(compose(parts[m - 1][-1], caption, ''), gap).tobytes()
                for _ in range(int(1.6 * a.fps)):
                    enc.stdin.write(card)
            # constant frame rate in simulation time, regardless of lost frames
            k = 0
            for j in range(int((part[-1]['t'] - part[0]['t']) * a.fps)):
                t = part[0]['t'] + j / a.fps
                while k + 1 < len(part) and part[k + 1]['t'] <= t:
                    k += 1
                enc.stdin.write(compose(part[k], caption, f't = {t - t0:.1f} s').tobytes())
        last = compose(frames[-1], caption, f't = {frames[-1]["t"] - t0:.1f} s').tobytes()
        for _ in range(a.fps):
            enc.stdin.write(last)
    enc.stdin.close()
    enc.wait()


if __name__ == '__main__':
    main()
