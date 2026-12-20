"""Rozpoznawanie świateł: kolor lamp w wycinku obrazu + automat czasowy. Bez ROS-a."""

import math

import cv2
import numpy as np

RED, GREEN, OFF, HIDDEN = 'RED', 'GREEN', 'OFF', 'HIDDEN'     # wynik z jednej klatki
UNKNOWN, BLINKING = 'UNKNOWN', 'BLINKING'                     # dodatkowe stany automatu


def classify_lamps(bgr, red_px, green_px, radius):
    """Stan lamp w jednej klatce.

    red_px, green_px: przewidywane środki lamp (u, v), radius: promień lampy w pikselach.
    Lampa świeci, gdy w jej otoczeniu jest plama właściwego koloru o rozmiarze lampy.
    OFF = widać ciemną obudowę bez świecącej lampy, HIDDEN = coś zasłania sygnalizator.
    """
    h, w = bgr.shape[:2]
    m = 2.2 * radius + 2.0                       # zapas na błąd pozy (1 st. kursu = ok. 8 px)
    u0, u1 = int(min(red_px[0], green_px[0]) - m), int(max(red_px[0], green_px[0]) + m) + 1
    v0, v1 = int(red_px[1] - m), int(green_px[1] + m) + 1
    if u0 < 0 or v0 < 0 or u1 > w or v1 > h or radius < 2.0:
        return HIDDEN
    roi = bgr[v0:v1, u0:u1]
    hue, sat, val = (c.astype(int) for c in cv2.split(cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)))
    bright = (sat > 110) & (val > 130)
    split = int(round((red_px[1] + green_px[1]) / 2)) - v0    # czerwona nad, zielona pod
    red = bright & ((hue < 10) | (hue > 170))
    green = bright & (hue > 45) & (hue < 85)

    area = math.pi * radius ** 2
    red_on = 0.3 * area < red[:split].sum() < 2.2 * area and red[split:].sum() < 0.3 * area
    green_on = 0.3 * area < green[split:].sum() < 2.2 * area and green[:split].sum() < 0.3 * area
    if red_on != green_on:
        return RED if red_on else GREEN

    # żadna nie świeci: czy widać ciemną obudowę? (wąski pas przez środki lamp)
    c = int(round((red_px[0] + green_px[0]) / 2)) - u0
    r = max(1, int(radius * 0.8))
    housing = val[int(red_px[1]) - v0:int(green_px[1]) - v0 + 1, c - r:c + r + 1]
    return OFF if np.mean(housing < 90) > 0.8 else HIDDEN


class LightFilter:
    """Stan w czasie: odrzuca pojedyncze błędne klatki, wykrywa miganie, liczy wiek zielonego."""

    CONFIRM = 2          # tyle klatek z rzędu potwierdza zmianę koloru
    OFF_TIME = 0.15      # [s] tak długo zgaszone po zielonym = miganie
    HIDDEN_TIME = 0.3    # [s] po takim zasłonięciu stan jest nieznany
    SURE_GREEN = 11.0    # [s] tak długo po zapaleniu zielone na pewno jest jeszcze ciągłe (plan: 12 s)
    STEADY_TIME = 0.8    # [s] zielone palące się dłużej nie miga (miganie: 0.5 s świeci, 0.5 s nie)

    def __init__(self):
        self.state = UNKNOWN
        self.last_red = None        # ostatnia klatka z czerwonym
        self.first_green = None     # pierwsza klatka z zielonym w tym cyklu
        self.blinking = False
        self._pulses = []           # kiedy kończyły się zgaśnięcia o długości typowej dla migania
        self._seen = (None, 0, 0.0)   # (obserwacja, ile razy z rzędu, od kiedy)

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
                self.blinking = False   # zgaszenie było pozorne, np. ktoś zasłonił lampę
            self.state = BLINKING if self.blinking else GREEN
        elif (obs == OFF and self.first_green is not None and t - since >= self.OFF_TIME
              and (self.age(t) is None or self.age(t)[1] > self.SURE_GREEN or self._pulses)):
            # na początku zielonego jedno zgaśnięcie to raczej ktoś w ciemnym ubraniu przed lampą,
            # dopiero drugie, w rytmie migania, jest wiarygodne
            self.blinking = True
            self.state = BLINKING
        elif t - since >= self.HIDDEN_TIME and (obs == HIDDEN or obs == OFF and not self.blinking):
            self.state = UNKNOWN        # pamięć o początku zielonego i o miganiu zostaje
        return self.state

    def age(self, t):
        """Przedział (min, max) czasu od zapalenia zielonego albo None."""
        if self.first_green is None or self.last_red is None:
            return None
        return t - self.first_green, t - self.last_red
