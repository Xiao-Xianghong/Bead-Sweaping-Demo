"""One observation per stroke. The tick function also runs in the agentic worker."""
from math import atan2, cos, hypot, pi, sin


def tick(obs, state, facts):
    """XY in robot-frame metres. The first half of points is blue, the rest red."""
    points, goals = obs["points"], obs["goals"]
    if len(points) != 36 or len(goals) != 2:
        return {"command": {}, "done": False}
    colors = [0] * 18 + [1] * 18
    limit = .0455 - .007 - .001  # full bead plus a millimetre of visual margin

    def distance(p, g):
        return hypot(p[0]-g[0], p[1]-g[1])

    dist = [distance(p, goals[c]) for p, c in zip(points, colors)]
    other = [distance(p, goals[1-c]) for p, c in zip(points, colors)]
    active = [j for j, d in enumerate(dist) if d > limit]
    if not active:
        return {"command": {}, "done": True}
    gather = max(dist[:18]) < min(other[18:]) and max(dist[18:]) < min(other[:18])
    wrong = [d > o for d, o in zip(dist, other)]
    extract = any(wrong)
    stop, minimum, short = (.033, .026, .014) if extract else (.040, .008, .008)
    fan = 4 if gather else 10
    half = .040

    def candidate(i, angle, offset):
        dx, dy = cos(angle), sin(angle)
        x = points[i][0] - .012*dx - offset*dy
        y = points[i][1] - .012*dy + offset*dx
        if not .112 <= hypot(x, y) <= .513:
            return None
        # Test the whole plate at touchdown. Reserve room for the pushed row.
        obstacle = 1.
        row = []
        for j, (px, py) in enumerate(points):
            across = abs((py-y)*dx - (px-x)*dy)
            if across >= half+.009:
                continue
            along = (px-x)*dx + (py-y)*dy
            if abs(along) < .010:
                return None
            if along > 0:
                if colors[j] != colors[i]:
                    obstacle = min(obstacle, along)
                if across < half+.005:
                    row.append((j, along))

        gx, gy = goals[colors[i]]
        depth = (gx-x)*dx + (gy-y)*dy
        length = min(max(depth-stop, minimum), obstacle-.026)
        if length < short:
            if gather:
                return None
            length = .046  # make space with a short, slow push
        ex, ey = x+length*dx, y+length*dy
        if not .112 <= hypot(ex, ey) <= .513:
            return None
        yaw = atan2(y, x)
        roll = (yaw-angle+pi/2) % pi-pi/2
        if abs(roll+atan2(ey, ex)-yaw) >= 119*pi/180:
            return None

        # Estimate progress at the leading face. No rolling model or object IDs.
        score = -.002*abs(offset)/half
        if length >= obstacle-.026:
            score -= .008
        selected = []
        for j, along in row:
            travel = length+.009-along
            if travel <= 0:
                continue
            px, py = points[j][0]+travel*dx, points[j][1]+travel*dy
            if abs(px-.312) > .191 or abs(py) > .241:
                return None
            after = distance((px, py), goals[colors[j]])
            gain = max(dist[j]-limit, 0) - max(after-limit, 0)
            if after > dist[j]:
                gain *= 2
            if extract and not wrong[j]:
                gain *= .23
            score += gain
            if colors[j] != colors[i]:
                score -= .018
            selected.append(j)
        if extract and not wrong[i] and any(wrong[j] for j in selected):
            score += .15
        return score, {"start": [x, y], "end": [ex, ey], "angle": angle,
                       "fine": length < .055, "selected": selected}

    # Extract misplaced beads first. If buried, try moving their neighbors.
    for priority in ([True, False] if extract else [False]):
        best = None
        for i in active:
            if wrong[i] != priority:
                continue
            gx, gy = goals[colors[i]]
            direct = atan2(gy-points[i][1], gx-points[i][0])
            for turn in range(-fan, fan+1):
                for offset in [-.038, -.026, 0., .026, .038]:
                    result = candidate(i, direct+turn*pi/12, offset)
                    if result and (not best or result[0] > best[0]):
                        best = result
        if best:
            return {"command": best[1], "done": False}
    return {"command": {}, "done": False}
