"""Omijanie pieszych: wybór prędkości przez próbkowanie krótkich trajektorii. Bez ROS-a."""

import math

import numpy as np

from . import street

HALF_LENGTH, HALF_WIDTH = 0.36, 0.32
TIMES = np.arange(0.0, 1.61, 0.2)


def clearance(px, py, pyaw, peds, times):
    """Najmniejszy odstęp obudowy robota od przewidywanych środków pieszych dla chwil `times`.

    px, py, pyaw: tablice (..., T) z pozą robota; peds: (N, 4) x, y, vx, vy.
    Zwraca tablicę (..., T) z odstępem od najbliższego pieszego.
    """
    if len(peds) == 0:
        return np.full(px.shape, 9.0)
    ex = peds[:, 0, None] + peds[:, 2, None] * times      # (N, T)
    ey = peds[:, 1, None] + peds[:, 3, None] * times
    dx = ex - px[..., None, :]
    dy = ey - py[..., None, :]
    c, s = np.cos(pyaw)[..., None, :], np.sin(pyaw)[..., None, :]
    lon = np.maximum(0.0, np.abs(c * dx + s * dy) - HALF_LENGTH)
    lat = np.maximum(0.0, np.abs(-s * dx + c * dy) - HALF_WIDTH)
    return np.hypot(lon, lat).min(axis=-2)


def crossing_motion(x, y, x_lane, v_wanted, peds, urgent=False, x_preferred=1.0):
    """Na jezdni: (prędkość, x toru). Robot jedzie wzdłuż y, może przesunąć tor w bok.

    urgent: auto jest blisko, więc liczy się tylko bezpośrednie zderzenie z człowiekiem.
    """
    if abs(v_wanted) < 1e-3:
        return 0.0, x_lane
    sign = math.copysign(1.0, v_wanted)
    near = peds[(np.abs(peds[:, 0] - x) < 3.0) & (np.abs(peds[:, 1] - y) < 5.5)] if len(peds) else peds
    need = 0.32 if urgent else 0.42
    times = TIMES[TIMES < 0.7] if urgent else TIMES
    speeds = np.array([1.0, 0.75, 0.5, 0.25, 0.0]) * abs(v_wanted)
    offsets = np.array([0.0, 0.25, -0.25, 0.5, -0.5])
    offsets = offsets[(x_lane + offsets >= -1.5) & (x_lane + offsets <= 1.5)]
    V, O = np.meshgrid(speeds, offsets, indexing='ij')
    target = x_lane + O
    shift = 1.0 - np.exp(-0.8 * np.abs(V)[..., None] * times)       # tor zbiega do nowego x
    px = x + (target[..., None] - x) * shift
    py = y + sign * V[..., None] * times
    gap = clearance(px, py, np.full(px.shape, math.pi / 2), near, times)
    # pieszy, który już jest bliżej niż `need`, nie może zablokować odjazdu od niego
    start = gap[..., :1]
    ok = (gap >= np.minimum(need, start - 0.02) - 1e-9).all(axis=-1)
    cost = 2.0 * (abs(v_wanted) - V) + 0.3 * np.abs(O) + 0.5 * np.abs(target - x_preferred) + 0.6 * np.maximum(0.0, 0.7 - gap.min(axis=-1))
    cost = np.where(ok, cost, np.inf)
    if not np.isfinite(cost).any():
        return 0.0, x_lane
    i, j = np.unravel_index(np.argmin(cost), cost.shape)
    return sign * float(V[i, j]), float(target[i, j])


def admissible(gap, need):
    """Ruch jest dopuszczalny, gdy odstęp nie spada poniżej `need`. Jeśli już jest mniejszy,
    wolno tylko go nie zmniejszać (inaczej robot co krok podpełzałby do człowieka)."""
    return (gap >= np.minimum(need, gap[..., :1]) - 1e-3).all(axis=-1)


def sidewalk_motion(pose, goal, peds, side):
    """Na chodniku: okno dynamiczne (v, w) z przewidywaniem ruchu pieszych.

    pose: (x, y, yaw); side: -1 chodnik południowy, +1 północny. Zwraca (v, w).
    """
    x, y, yaw = pose
    dist = math.hypot(goal[0] - x, goal[1] - y)
    v_top = min(0.8, math.sqrt(2 * 0.8 * dist))
    V, W = np.meshgrid(np.array([-0.35, 0.0, 0.25, 0.5, 0.75, 1.0]) * v_top,
                       np.linspace(-1.6, 1.6, 17), indexing='ij')
    dt = TIMES[1]
    th = yaw + W[..., None] * TIMES
    px = x + (np.cumsum(np.cos(th), axis=-1) - np.cos(th[..., :1])) * V[..., None] * dt
    py = y + (np.cumsum(np.sin(th), axis=-1) - np.sin(th[..., :1])) * V[..., None] * dt
    near = peds[np.hypot(peds[:, 0] - x, peds[:, 1] - y) < 4.5] if len(peds) else peds
    gap = clearance(px, py, th, near, TIMES)
    ok = admissible(gap, 0.45)
    # nie wyjeżdżaj na jezdnię ani poza chodnik
    inner, outer = street.ROAD_HALF + 0.02 + HALF_LENGTH, street.SIDEWALK_OUTER - HALF_LENGTH
    s = side * py
    ok &= ((s >= np.minimum(inner, side * y)) & (s <= np.maximum(outer, side * y))).all(axis=-1)
    end = np.hypot(goal[0] - px, goal[1] - py)
    to_goal = np.arctan2(goal[1] - py[..., 3], goal[0] - px[..., 3])
    turn = np.abs((to_goal - th[..., 3] + math.pi) % (2 * math.pi) - math.pi)
    cost = end.min(axis=-1) + 0.35 * turn * min(1.0, dist) + 0.05 * np.abs(W) + 0.3 * (V < 0)
    cost += 1.5 * np.maximum(0.0, 0.6 - gap.min(axis=-1))
    cost = np.where(ok, cost, np.inf)
    if not np.isfinite(cost).any():
        return 0.0, 0.0
    i, j = np.unravel_index(np.argmin(cost), cost.shape)
    return float(V[i, j]), float(W[i, j])


def someone_passing(pose, peds, distance=1.1, horizon=1.5):
    """Czy idący człowiek jest blisko albo zaraz będzie? Wtedy robot na chodniku stoi i przepuszcza."""
    if len(peds) == 0:
        return False
    moving = peds[np.hypot(peds[:, 2], peds[:, 3]) > 0.2]
    t = np.linspace(0.0, horizon, 6)
    dx = moving[:, 0, None] + moving[:, 2, None] * t - pose[0]
    dy = moving[:, 1, None] + moving[:, 3, None] * t - pose[1]
    return bool((np.hypot(dx, dy) < distance).any())


def someone_crossing_path(pose, peds, horizon=1.5):
    """Czy ktoś idzie w poprzek tuż przed robotem (wzdłuż krawężnika)?"""
    if len(peds) == 0:
        return False
    x, y, _ = pose
    side = peds[(np.abs(peds[:, 2]) > 0.3) & (np.abs(peds[:, 2]) > 0.8 * np.abs(peds[:, 3]))
                & (peds[:, 1] > y - 0.2) & (peds[:, 1] < min(y + 1.8, -street.ROAD_HALF + 0.2))]
    t = np.linspace(0.0, horizon, 6)
    return bool((np.abs(side[:, 0, None] + side[:, 2, None] * t - x) < 0.8).any())


def turn_in_place(pose, yaw_goal, peds):
    """Prędkość kątowa obrotu do yaw_goal; 0, jeśli narożnik zahaczyłby o człowieka."""
    x, y, yaw = pose
    err = (yaw_goal - yaw + math.pi) % (2 * math.pi) - math.pi
    if abs(err) < 0.02:
        return 0.0
    k = np.linspace(0.0, 1.0, 6)
    gap = clearance(np.full(6, x), np.full(6, y), yaw + err * k,
                    np.hstack([peds[:, :2], np.zeros((len(peds), 2))]) if len(peds) else peds, k)
    return 2.0 * err if admissible(gap, 0.27) else 0.0


def wait_spot(pose, peds, queue_x, queue_y, current=None):
    """Miejsce czekania wolne od stojących ludzi, możliwie blisko (queue_x, queue_y)."""
    still = peds[np.hypot(peds[:, 2], peds[:, 3]) < 0.5] if len(peds) else peds
    best, best_cost = (pose[0], min(pose[1], queue_y)), 9.0
    for wy in (queue_y, queue_y - 0.5, queue_y - 1.0):
        for wx in queue_x + np.array([0.0, 0.3, -0.3, 0.6, -0.6, 1.0]):
            if len(still):
                lat = np.maximum(0, np.abs(still[:, 0] - wx) - HALF_WIDTH)
                lon = np.maximum(0, np.abs(still[:, 1] - wy) - HALF_LENGTH)
                if np.hypot(lat, lon).min() < 0.45:
                    continue
            cost = 0.5 * abs(wx - queue_x) + (queue_y - wy) \
                + 0.5 * math.hypot(wx - pose[0], wy - pose[1])
            if current is not None and math.hypot(wx - current[0], wy - current[1]) < 0.05:
                cost -= 0.4                 # bez powodu nie zmieniaj wybranego miejsca
            if cost < best_cost:
                best, best_cost = (float(wx), wy), cost
    return best
