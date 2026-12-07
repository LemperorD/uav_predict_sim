"""机体系到世界系的 SO(3) 映射和 WXYZ 四元数转换。"""
import ctypes
from functools import lru_cache
import os
from pathlib import Path

import numpy as np


@lru_cache(maxsize=1)
def _so3_library():
    override = os.environ.get("PREDICTOR_SO3_LIBRARY")
    built = Path(__file__).resolve().parents[4] / "build/predictor/libpredictor_so3.so"
    if override:
        path = str(Path(override).expanduser().resolve())
    else:
        path = str(built) if built.is_file() else built.name
    try:
        library = ctypes.CDLL(path)
    except OSError as error:
        raise RuntimeError(
            f"无法加载 {path}。请先构建 predictor，或将 PREDICTOR_SO3_LIBRARY 指向该共享库。"
        ) from error
    vector = np.ctypeslib.ndpointer(dtype=np.float64, shape=(3,), flags="C_CONTIGUOUS")
    rotation = np.ctypeslib.ndpointer(dtype=np.float64, shape=(3, 3), flags="C_CONTIGUOUS")
    library.predictor_so3_exp.argtypes = (vector, rotation)
    library.predictor_so3_exp.restype = None
    library.predictor_so3_log.argtypes = (rotation, vector)
    library.predictor_so3_log.restype = None
    return library


def exp(v):
    rotation = np.empty((3, 3), dtype=np.float64)
    _so3_library().predictor_so3_exp(np.ascontiguousarray(v, dtype=np.float64), rotation)
    return rotation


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
    vector = np.empty(3, dtype=np.float64)
    _so3_library().predictor_so3_log(np.ascontiguousarray(r, dtype=np.float64), vector)
    return vector
