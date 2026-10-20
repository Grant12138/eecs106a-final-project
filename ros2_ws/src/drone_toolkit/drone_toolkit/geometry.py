"""Small geometric utilities."""
import math
import numpy as np


def wrap_angle(a: float) -> float:
    """Wrap to (-pi, pi]."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def horizontal_distance(a, b) -> float:
    a, b = np.asarray(a, float), np.asarray(b, float)
    return float(np.hypot(a[0] - b[0], a[1] - b[1]))


def clip_norm(v, max_norm: float) -> np.ndarray:
    """Scale vector down so its norm <= max_norm (direction preserved; better than per-axis clip)."""
    v = np.asarray(v, float); n = np.linalg.norm(v)
    return v if n <= max_norm or n < 1e-12 else v * (max_norm / n)


def lead_point(pos, vel, horizon: float) -> np.ndarray:
    """Constant-velocity prediction."""
    return np.asarray(pos, float) + np.asarray(vel, float) * horizon


def intercept_time(drone_pos, target_pos, target_vel, drone_speed: float):
    """Time to intercept a constant-velocity target at `drone_speed` (xy only). None if impossible."""
    r = np.asarray(target_pos, float)[:2] - np.asarray(drone_pos, float)[:2]
    v = np.asarray(target_vel, float)[:2]
    a = v @ v - drone_speed ** 2; b = 2 * r @ v; c = r @ r
    if abs(a) < 1e-9:
        return None if abs(b) < 1e-9 else max(-c / b, 0.0)
    disc = b * b - 4 * a * c
    if disc < 0:
        return None
    ts = [(-b - math.sqrt(disc)) / (2 * a), (-b + math.sqrt(disc)) / (2 * a)]
    ts = [t for t in ts if t >= 0]
    return min(ts) if ts else None


def bearing_to(from_xy, to_xy) -> float:
    d = np.asarray(to_xy, float)[:2] - np.asarray(from_xy, float)[:2]
    return math.atan2(d[1], d[0])


def cov_xy_std(P: np.ndarray) -> float:
    """Largest 1-sigma extent of the xy block of a covariance."""
    P = np.asarray(P, float)
    return float(math.sqrt(max(np.linalg.eigvalsh(P[:2, :2]).max(), 0.0)))
