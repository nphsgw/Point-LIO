"""Evaluate the preregistered J5(c) and J6 limits on the development runs."""
import math


def jump(points):
    if len(points) < 2 or any(len(p) != 3 or not all(map(math.isfinite, p)) for p in points):
        raise ValueError('expected at least two finite positions')
    return any(math.dist(a, b) > 10 for a, b in zip(points, points[1:]))


def noninferior(b, c):
    if len(b) < 5 or len(c) != 10 or not all(math.isfinite(v) and v >= 0 for v in [*b, *c]):
        raise ValueError('expected all B representatives and ten finite C errors')
    delta = max(b)
    limit = delta + (delta - min(b))
    return all(x <= limit for x in c)
