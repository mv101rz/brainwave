#!/usr/bin/env python3
"""
Ball mask + colour measurement for the BRAINWAVE sorter.

The old mask kept only pixels with HSV saturation >= 80. Under strong light a ball is
washed out (pale pink / pale yellow / nearly white), so that mask caught only a slice of
it and the round check then rejected a healthy ball.

Here every pixel is compared with the BELT of the same picture (Lab colour space):
  ball = clearly more colourful than the belt, OR much brighter than it.
The colour is the hue angle in the Lab a/b plane, which hardly moves when the light
washes the ball out. Pure white (burnt) pixels belong to the ball but do not vote.
"""
import cv2
import numpy as np

WORK = 256                      # the mask is computed on a picture of this height
CHROMA_OVER_BELT = 14.0         # colour difference from the belt that counts as "ball"
LIGHT_OVER_BELT = 75.0          # or: this much brighter than the belt (0..255)
MIN_EDGE = 28.0                 # step across the outline (glare has a soft edge)
MIN_AREA = 0.02                 # of the picture; smaller blobs are ignored
VOTE_MIN_CHROMA = 10.0          # a pixel needs this much colour to vote

# Lab hue angle ranges in degrees (from, to); from > to wraps past 360
ANGLES = {
    "pink": (322, 24),
    "orange": (30, 78),
    "yellow": (84, 128),
    "turquoise": (138, 238),
    "blue": (246, 300),
}


class Ball:
    """What the mask found: contour (ROI pixels), circ, axis, whole, colour, share, angle."""
    __slots__ = ("contour", "circ", "axis", "area", "whole", "colour", "share", "angle", "chroma")


def _in(angle, rng):
    lo, hi = rng
    return (angle >= lo) & (angle <= hi) if lo <= hi else (angle >= lo) | (angle <= hi)


def _prepare(roi):
    k = WORK / roi.shape[0]
    small = cv2.resize(roi, (max(8, round(roi.shape[1] * k)), WORK), interpolation=cv2.INTER_AREA)
    lab = cv2.cvtColor(cv2.GaussianBlur(small, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    light, a, b = lab[..., 0], lab[..., 1] - 128, lab[..., 2] - 128
    belt = (np.hypot(a, b) < 14) & (light < 150) & (light > 8)
    if belt.mean() > 0.05:
        light0, a0, b0 = np.median(light[belt]), np.median(a[belt]), np.median(b[belt])
    else:
        light0, a0, b0 = 70.0, 0.0, 0.0
    a, b = a - a0, b - b0
    burnt = np.sort(small, axis=2)[..., 1] >= 248             # two clipped channels = hue is lost
    # near clipping the hue drifts (pale pink -> orange): trust the less exposed pixels more
    trust = np.clip((252.0 - small.max(axis=2)) / 50.0, 0.04, 1.0)
    return k, light, light0, np.hypot(a, b), np.degrees(np.arctan2(b, a)) % 360, burnt, trust


def _edge_contrast(contour, light, chroma):
    """Step in brightness + colour across the outline: big for a ball, small for glare."""
    blob = np.zeros(light.shape, np.uint8)
    cv2.drawContours(blob, [contour], -1, 255, -1)
    kern = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    inside = (blob > 0) & (cv2.erode(blob, kern) == 0)
    outside = (cv2.dilate(blob, kern) > 0) & (blob == 0)
    if not inside.any() or not outside.any():
        return 999.0                                           # fills the whole picture
    look = light + chroma
    return float(np.median(look[inside]) - np.median(look[outside]))


def find(roi):
    """(Ball or None, mask 0/255 with the size of the roi) for a BGR picture."""
    h, w = roi.shape[:2]
    k, light, light0, chroma, angle, burnt, trust = _prepare(roi)
    # weak colour only counts on a bright pixel: the lamp's glare on the belt is slightly yellow
    colourful = (light > light0 - 15) & ((chroma > CHROMA_OVER_BELT + 8)
                                         | ((chroma > CHROMA_OVER_BELT) & (light > light0 + 40)))
    bright = light > light0 + LIGHT_OVER_BELT
    m = (colourful | bright).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11)))
    contours = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[-2]
    full = np.zeros((h, w), np.uint8)
    contours = [c for c in contours if cv2.contourArea(c) >= MIN_AREA * m.size and len(c) >= 5
                and _edge_contrast(c, light, chroma) > MIN_EDGE]
    if not contours:
        return None, full

    def score(c):                                                # big AND ball-like
        hull = cv2.convexHull(c)
        return cv2.contourArea(c) * (cv2.contourArea(c) / max(cv2.contourArea(hull), 1)) ** 2
    c = max(contours, key=score)
    hull = cv2.convexHull(c)
    blob = np.zeros(m.shape, np.uint8)
    cv2.drawContours(blob, [c], -1, 255, -1)                     # holes (tape, glare) filled

    ball = Ball()
    area = cv2.contourArea(hull)
    ball.area = area / m.size
    ball.circ = 4 * np.pi * area / max(cv2.arcLength(hull, True), 1) ** 2
    (_, _), (d1, d2), _ = cv2.fitEllipse(hull) if len(hull) >= 5 else ((0, 0), (0, 1), 0)
    ball.axis = min(d1, d2) / max(d1, d2, 1e-6)
    x, y, bw, bh = cv2.boundingRect(c)
    ball.whole = x > 2 and y > 2 and x + bw < m.shape[1] - 2 and y + bh < m.shape[0] - 2
    ball.contour = np.round(c / k).astype(np.int32)
    cv2.drawContours(full, [ball.contour], -1, 255, -1)

    inner = cv2.erode(blob, np.ones((5, 5), np.uint8)) > 0       # the rim mixes with the belt
    vote = inner & (chroma > VOTE_MIN_CHROMA) & ~burnt
    ball.colour, ball.share, ball.angle, ball.chroma = "none", 0.0, 0.0, 0.0
    n = int(inner.sum())
    if n and vote.sum() > 0.10 * n:                              # else burnt / black / grey
        wgt, ang = chroma[vote] * trust[vote], angle[vote]
        total = wgt.sum()
        shares = {name: float(wgt[_in(ang, r)].sum() / total) for name, r in ANGLES.items()}
        ball.colour = max(shares, key=shares.get)
        ball.share = shares[ball.colour] * min(1.0, vote.sum() / (0.5 * n))
        rad = np.radians(ang)
        ball.angle = float(np.degrees(np.arctan2((wgt * np.sin(rad)).sum(), (wgt * np.cos(rad)).sum())) % 360)
        ball.chroma = float(np.median(chroma[vote]))
    return ball, full
