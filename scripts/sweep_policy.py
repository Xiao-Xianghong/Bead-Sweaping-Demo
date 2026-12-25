"""RGB-only tabletop observations and blade strokes, in metres."""
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

# Overhead calibration: optical axis hits this table point, image down/right = +X/+Y.
AXIS = np.array([.312, 0.])
HEIGHT = .8
R = .007
HALF_WIDTH = .060
MARGIN = .0015


def observe(rgb):
    red, green, blue = rgb[:, :, :3].astype(np.int16).transpose(2, 0, 1)
    origin = (np.array(red.shape) - 1) / 2
    focal = red.shape[1] * 24 / 20
    # The amber blade stays visible at the image edge after a side retreat.
    line = (red > 130) & (red > green * 2) & (red > blue * 1.55) & (abs(green-blue) < 45)
    xy = (np.argwhere(line) - origin) * HEIGHT / focal
    if len(xy) < 150:
        raise ValueError("Red circle obscured")
    x, y, c = np.linalg.lstsq(np.c_[2*xy, np.ones(len(xy))], (xy**2).sum(1), rcond=None)[0]
    center = AXIS + [x, y]
    radius = np.sqrt(c + x*x + y*y)
    mask = (blue > 75) & (blue > 1.32 * green) & (blue > 1.6 * red)
    mask = ndimage.binary_opening(mask, iterations=2)
    scale = (HEIGHT - R) / focal
    if mask.sum() < 0.8 * 37 * np.pi * (R/scale)**2:
        raise ValueError("Too little bead area visible. Check occlusion or lost beads.")
    points = AXIS + (np.argwhere(mask) - origin) * scale
    return center, radius, points, mask


@dataclass
class Stroke:
    start: np.ndarray
    end: np.ndarray
    angle: float
    fine: bool
    selected: np.ndarray
    swing: float = 0.


def plan(center, radius, points, coarse_swing=0.):
    delta = points - center
    distance = np.linalg.norm(delta, axis=1)
    outside = distance > radius - MARGIN
    if not outside.any():
        return None
    # Estimate remaining workload from visible area, even when beads touch.
    fraction = outside.mean()
    fine = fraction < 5/37
    if fine:
        # Centroid of the exposed cap around the outermost bead.
        tip = delta[distance.argmax()]
        selected = np.linalg.norm(delta - tip, axis=1) < R
        cap = delta[selected]
        normal = cap.mean(0)
        normal /= np.linalg.norm(normal)
    else:
        angles = np.arange(24) * np.pi/12
        directions = np.array([np.cos(angles), np.sin(angles)]).T
        def contribution(n):
            side = delta @ [-n[1], n[0]]
            along = delta @ n
            return np.where(np.abs(side) < HALF_WIDTH-R, np.maximum(along-radius, 0), 0)
        normal = max(directions, key=lambda n: contribution(n).sum())
        selected = contribution(normal) > 0
    side = delta @ [-normal[1], normal[0]]
    along = delta @ normal
    # Include the entire plate footprint when checking descent clearance.
    outer = along[np.abs(side) < HALF_WIDTH + .003].max()
    start = center + normal * (outer + .007)
    end = center + normal * (radius - (.011 if fine else .014))
    return Stroke(start, end, np.arctan2(normal[1], normal[0]), fine, selected,
                  0. if fine else coarse_swing)
