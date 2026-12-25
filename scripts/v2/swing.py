"""Fixed-pivot finish for the PiPER blade, with the flange +Z pointing down."""
import numpy as np


def wrist_swing(endpoint, amplitude, dt):
    # Positive joint 6 is clockwise viewed from above. The lower-edge center
    # lies on this axis. Cosine easing stops smoothly at both turning points.
    quarter = round(.45 / dt)
    t = np.linspace(0., 1., quarter+1)
    outward = .5 * (1 - np.cos(np.pi*t))
    across = np.cos(np.linspace(0., np.pi, 2*quarter+1))
    offsets = amplitude * np.r_[outward, across[1:], -outward[-2::-1]]
    q = np.tile(endpoint, (len(offsets), 1))
    q[:, 5] += offsets
    return q
