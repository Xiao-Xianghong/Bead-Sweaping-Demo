"""Plan all joint targets before lowering the blade."""
import numpy as np
from scipy.interpolate import PchipInterpolator


def trajectory(kin, current, stroke, table_z, dt):
    start, end = stroke.start, stroke.end
    length = np.linalg.norm(end-start)
    fast, slow, brake = (.030, .010, .015) if stroke.fine else (.080, .020, .040)
    high, low = table_z+.040, table_z+.002
    angle = stroke.angle

    def pose(xy, z):
        return kin.vertical(*xy, z, angle)

    # Pick one continuous wrist branch for the complete down/sweep/up motion.
    nodes = np.linspace(0, length, max(4, int(length/.004)+1))
    sweep = [pose(start+(end-start)*s/length, low) for s in nodes]
    heights = np.linspace(high, low, 11)
    down = [pose(start, z) for z in heights]
    up = [pose(end, z) for z in heights[::-1]]
    all_q = np.array(down+sweep+up)
    rolls = np.unwrap(all_q[:, 5], period=np.pi)
    for offset in (0, np.pi, -np.pi):
        if np.all(np.abs(rolls+offset) < kin.upper[5]-.002):
            all_q[:, 5] = rolls+offset
            break
    else:
        raise ValueError("Wrist limit")
    down, sweep, up = np.split(all_q, [len(down), len(down)+len(nodes)])

    def smooth(seconds):
        t = np.linspace(0, 1, int(np.ceil(seconds/dt))+1)
        return t*t*(3-2*t)

    def transfer(a, b):
        duration = max(.5, 1.5*np.max(np.abs(a-b))/1.6)
        return a + smooth(duration)[:, None]*(b-a)

    def lift(q):
        return PchipInterpolator(np.linspace(0, 1, len(q)), q)(smooth(.65))

    # Smooth terminal speed reduction, with a short ramp from rest.
    s = np.linspace(0, length, 200)
    u = np.clip((length-s)/brake, 0, 1)
    v = slow + (fast-slow)*u*u*(3-2*u)
    v = np.minimum(v, np.sqrt(.5*np.minimum(s, length-s)))
    times = np.r_[0, np.cumsum(2*np.diff(s)/(v[:-1]+v[1:]))]
    path = np.interp(np.arange(0, times[-1], dt), times, s)
    targets = np.vstack([transfer(current, down[0]), lift(down),
                         PchipInterpolator(nodes, sweep)(path), lift(up),
                         transfer(up[-1], np.zeros(6))])
    if np.max(np.abs(np.diff(targets, axis=0)))/dt > 3:
        raise ValueError("Joint speed limit")
    return targets
