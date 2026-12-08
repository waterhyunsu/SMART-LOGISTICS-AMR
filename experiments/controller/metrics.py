"""World-frame geometric distances, in metres."""
import numpy as np


def distance(xy):
    return float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum())


def errors(xy, route):
    # Project onto line segments, not just the nearest sampled waypoint.
    a = np.asarray(route, dtype=float)[:, :2]
    d = np.diff(a, axis=0)
    lengths = (d*d).sum(axis=1)
    if not lengths.any():
        raise ValueError("empty path")
    delta = np.asarray(xy)[:, None, :2] - a[:-1]
    u = ((delta*d).sum(axis=2) / np.maximum(lengths, 1e-16)).clip(0, 1)
    return np.linalg.norm(delta - u[:, :, None]*d, axis=2).min(axis=1)


def pauses(seconds, stopped):
    changes = np.diff(np.r_[0, stopped, 0])
    times = np.asarray(seconds)
    return int(np.sum(times[np.where(changes == -1)[0]-1] -
                      times[np.where(changes == 1)[0]] >= 1))


def reverse_distance(xy, yaw):
    heading = np.column_stack((np.cos(yaw[:-1]), np.sin(yaw[:-1])))
    forward = np.sum(np.diff(xy, axis=0)*heading, axis=1)
    return float(np.maximum(-forward, 0).sum())
