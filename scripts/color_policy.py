"""Two-color sweeping from calibrated overhead images. All lengths in metres."""

import numpy as np
from scipy import ndimage as ndi
from scipy.signal import fftconvolve
from scipy.spatial.distance import cdist

from color_controller import tick
from sweep_policy import AXIS, HEIGHT, R, Stroke

WIDTH = .080
RING = .0455
LIMIT = RING - R - .001
N = 18
COLORS = np.repeat([0, 1], N)


def masks(rgb):
    red, green, blue = rgb[:, :, :3].astype(np.int16).transpose(2, 0, 1)
    return ((blue > 75) & (blue > 1.32*green) & (blue > 1.6*red),
            (red > 130) & (red > green*2) & (red > blue*1.55) & (abs(green-blue) < 45))


def locate_rings(rgb):
    """Match the visible thin circular strokes before the first sweep."""
    focal = rgb.shape[1]*1.2
    scale = HEIGHT/focal
    r = RING/scale
    n = int(np.ceil(r+4))
    y, x = np.ogrid[-n:n+1, -n:n+1]
    template = (abs(np.hypot(x, y)-r) < .0015/scale).astype(np.float32)
    centers = []
    for mask in masks(rgb):
        line = mask & ~ndi.binary_opening(mask, iterations=5)
        scores = fftconvolve(line.astype(np.float32), template, mode="same")
        if scores.max() < .25*template.sum():
            raise ValueError("Cannot see enough of both target rings")
        center = ndi.center_of_mass(np.maximum(scores-.85*scores.max(), 0))
        centers.append(AXIS+(np.array(center)-(np.array(mask.shape)-1)/2)*scale)
    return np.array(centers)


def detect(rgb):
    """Disc peaks survive touching neighbors; narrow ring lines cannot fill a disc."""
    scale = (HEIGHT-R)/(rgb.shape[1]*1.2)
    r = R/scale
    n = int(np.ceil(1.21*r))
    y, x = np.ogrid[-n:n+1, -n:n+1]
    distance = np.hypot(x, y)
    disk = distance < .96*r
    template = disk.astype(np.float32)
    template[(~disk) & (distance < 1.21*r)] = -.45
    centers = []
    for mask in masks(rgb):
        scores = fftconvolve(mask.astype(np.float32), template, mode="same")
        peaks = (scores > .62*disk.sum()) & (scores == ndi.maximum_filter(scores, size=15))
        indices = np.argwhere(peaks)
        # Adjacent pixels can tie at a peak. Keep one center per disc.
        indices = indices[np.argsort(-scores[tuple(indices.T)])]
        indices = indices[~np.triu(cdist(indices, indices) < 1.55*r, 1).any(0)]
        if len(indices) != N:
            raise ValueError(f"Visible beads: {len(indices)}/{N} for color {len(centers)}")
        centers.append(AXIS+(indices-(np.array(mask.shape)-1)/2)*scale)
    return np.vstack(centers)


def separated(points, goals):
    distances = np.linalg.norm(points[:, None]-goals, axis=2)
    return all(distances[COLORS == i, i].max() < distances[COLORS != i, i].min()
               for i in range(2))


def plan(points, goals):
    result = tick({"points": points.tolist(), "goals": goals.tolist()}, {}, {})
    if result["done"]:
        return None
    cmd = result["command"]
    if not cmd:
        raise ValueError("No open blade approach")
    selected = np.zeros(len(points), dtype=bool)
    selected[cmd["selected"]] = True
    return Stroke(np.array(cmd["start"]), np.array(cmd["end"]), cmd["angle"], cmd["fine"], selected)


class ColorCamera:
    """Cache the stationary ring centers for one episode."""
    def __init__(self):
        self.goals = None

    def observe(self, rgb):
        points = detect(rgb)
        if self.goals is None:
            self.goals = locate_rings(rgb)
        blue, red = masks(rgb)
        return self.goals, RING, points, blue | red
