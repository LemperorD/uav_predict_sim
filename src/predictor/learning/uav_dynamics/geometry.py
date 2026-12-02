"""Small NumPy-only SO(3) operations, body-to-world and quaternion wxyz."""
import numpy as np


def skew(v):
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def exp(v):
    a = np.linalg.norm(v)
    k = skew(v)
    if a < 1e-7:
        return np.eye(3) + k + 0.5 * k @ k
    return np.eye(3) + np.sin(a) / a * k + (1 - np.cos(a)) / a ** 2 * k @ k


def quaternion(r):
    # Largest-component branch remains well-conditioned near pi.
    s = np.maximum(
        [
            1 + np.trace(r),
            1 + 2 * r[0, 0] - np.trace(r),
            1 + 2 * r[1, 1] - np.trace(r),
            1 + 2 * r[2, 2] - np.trace(r),
        ],
        0,
    )
    i = int(np.argmax(s))
    candidates = np.array(
        [
            [s[0], r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]],
            [r[2, 1] - r[1, 2], s[1], r[0, 1] + r[1, 0], r[0, 2] + r[2, 0]],
            [r[0, 2] - r[2, 0], r[0, 1] + r[1, 0], s[2], r[1, 2] + r[2, 1]],
            [r[1, 0] - r[0, 1], r[0, 2] + r[2, 0], r[1, 2] + r[2, 1], s[3]],
        ]
    )
    q = candidates[i]
    return q / np.linalg.norm(q)


def matrix(q):
    w, x, y, z = np.asarray(q) / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def log(r):
    q = quaternion(r)
    if q[0] < 0:
        q = -q
    a = np.linalg.norm(q[1:])
    return 2 * q[1:] if a < 1e-9 else 2 * np.arctan2(a, q[0]) * q[1:] / a
