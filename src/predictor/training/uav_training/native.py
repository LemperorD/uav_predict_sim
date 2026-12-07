"""Offline replay calls the same C++ code as the deployed ROS node."""
import struct
import subprocess

import numpy as np

from .dataset import COUNT, HISTORY_SECONDS, INPUT_STEP, STEP


def replay(executable, method, histories, model=None, dynamics_propagation=None, *, dynamics_state=False):
    args = [str(executable), method, str(INPUT_STEP), str(STEP), str(COUNT), str(HISTORY_SECONDS)]
    if model is not None:
        args.append(str(model))
    if dynamics_propagation is not None:
        args.extend(["--dynamics-propagation", *map(str, dynamics_propagation)])
    if dynamics_state:
        args.append("--dynamics-state")
    header = struct.pack("=QQ", *histories.shape[:2])
    payload = np.ascontiguousarray(histories, dtype=np.float64).tobytes()
    response = subprocess.run(args, input=header + payload, capture_output=True)
    if response.returncode:
        raise RuntimeError(f"{method}: {response.stderr.decode().strip()}")
    return np.frombuffer(response.stdout, dtype=np.float64).reshape(len(histories), COUNT, -1)
