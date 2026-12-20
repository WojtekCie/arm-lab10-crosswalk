"""Traffic light recognition: lamp color in an image crop + a filter over time. No ROS here."""

import math

import cv2
import numpy as np

RED, GREEN, OFF, HIDDEN = 'RED', 'GREEN', 'OFF', 'HIDDEN'     # result for one frame
UNKNOWN, BLINKING = 'UNKNOWN', 'BLINKING'                     # extra states of the filter


def classify_lamps(bgr, red_px, green_px, radius):
    """Lamp state in one frame.

    red_px, green_px: predicted lamp centers (u, v), radius: lamp radius in pixels.
    A lamp is on when there is a blob of the right color and of lamp size around it.
    OFF = dark housing visible, no lamp lit; HIDDEN = something covers the signal.
    """
    h, w = bgr.shape[:2]
    m = 2.2 * radius + 2.0                       # margin for pose error (1 deg of heading = about 8 px)
    u0, u1 = int(min(red_px[0], green_px[0]) - m), int(max(red_px[0], green_px[0]) + m) + 1
    v0, v1 = int(red_px[1] - m), int(green_px[1] + m) + 1
    if u0 < 0 or v0 < 0 or u1 > w or v1 > h or radius < 2.0:
        return HIDDEN
    roi = bgr[v0:v1, u0:u1]
    hue, sat, val = (c.astype(int) for c in cv2.split(cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)))
    bright = (sat > 110) & (val > 130)
    split = int(round((red_px[1] + green_px[1]) / 2)) - v0    # red above, green below
    red = bright & ((hue < 10) | (hue > 170))
    green = bright & (hue > 45) & (hue < 85)

    area = math.pi * radius ** 2
    red_on = 0.3 * area < red[:split].sum() < 2.2 * area and red[split:].sum() < 0.3 * area
    green_on = 0.3 * area < green[split:].sum() < 2.2 * area and green[:split].sum() < 0.3 * area
    if red_on != green_on:
        return RED if red_on else GREEN

    # none is lit: is the dark housing visible? (narrow strip through the lamp centers)
    c = int(round((red_px[0] + green_px[0]) / 2)) - u0
    r = max(1, int(radius * 0.8))
    housing = val[int(red_px[1]) - v0:int(green_px[1]) - v0 + 1, c - r:c + r + 1]
    return OFF if np.mean(housing < 90) > 0.8 else HIDDEN


class LightFilter:
    """State over time: rejects single wrong frames, detects blinking, measures the age of green."""

    CONFIRM = 2          # this many frames in a row confirm a color change
    OFF_TIME = 0.15      # [s] off for this long after green = blinking
    HIDDEN_TIME = 0.3    # [s] hidden for this long = state unknown
    SURE_GREEN = 11.0    # [s] green is certainly still steady for this long (plan: 12 s)
    STEADY_TIME = 0.8    # [s] green lit for longer is not blinking (blinking: 0.5 s on, 0.5 s off)

    def __init__(self):
        self.state = UNKNOWN
        self.last_red = None        # last frame with red
        self.first_green = None     # first frame with green in this cycle
        self.blinking = False
        self._pulses = []           # end times of dark gaps as long as in blinking
        self._seen = (None, 0, 0.0)   # (observation, times in a row, since when)

    def update(self, t, obs):
        prev, count, since = self._seen
        if obs == GREEN and prev == OFF and 0.3 < t - since < 0.7:
            self._pulses = [p for p in self._pulses if t - p < 1.5] + [t]
        self._seen = (obs, count + 1, since) if obs == prev else (obs, 1, t)
        _, count, since = self._seen

        if obs == RED and count >= self.CONFIRM:
            self.state, self.last_red = RED, t
            self.first_green, self.blinking = None, False
        elif obs == GREEN and count >= self.CONFIRM:
            if self.first_green is None:
                self.first_green = since
            if t - since > self.STEADY_TIME:
                self.blinking = False   # the lamp was not really off, e.g. someone covered it
            self.state = BLINKING if self.blinking else GREEN
        elif (obs == OFF and self.first_green is not None and t - since >= self.OFF_TIME
              and (self.age(t) is None or self.age(t)[1] > self.SURE_GREEN or self._pulses)):
            # early in green a single dark gap is rather someone in dark clothes in front of the lamp;
            # only a second one, in the blinking rhythm, is credible
            self.blinking = True
            self.state = BLINKING
        elif t - since >= self.HIDDEN_TIME and (obs == HIDDEN or obs == OFF and not self.blinking):
            self.state = UNKNOWN        # the start of green and the blinking flag are kept
        return self.state

    def age(self, t):
        """Interval (min, max) of the time since green came on, or None."""
        if self.first_green is None or self.last_red is None:
            return None
        return t - self.first_green, t - self.last_red
