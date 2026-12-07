#!/usr/bin/env python3
"""Record x500 ground truth from local PX4 SITL and Gazebo Harmonic flights."""

import argparse
from contextlib import ExitStack, contextmanager
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
from pymavlink import mavutil


WORLD = "default"
TOPIC = f"/world/{WORLD}/dynamic_pose/info"
MAV = mavutil.mavlink


@contextmanager
def process(command, cwd, log):
    with log.open("w") as stream:
        child = subprocess.Popen(command, cwd=cwd, stdin=subprocess.DEVNULL, stdout=stream,
                                 stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield child
        finally:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGTERM)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()


def setpoint(family, level, t):
    amplitude = (1.0 if level == "nominal" else 1.35)
    phase = t * (0.46 if level == "nominal" else 0.92)
    # PX4 interprets these references as north, east and down.
    if family == "circle":
        return (amplitude * 3 * math.sin(phase), amplitude * 3 * (1 - math.cos(phase)), -5.0)
    if family == "figure8":
        return (amplitude * 4 * math.sin(phase), amplitude * 2.5 * math.sin(2 * phase), -5.0)
    return (amplitude * 4 * math.sin(phase), 0.0, -5.0 - amplitude * math.sin(1.7 * phase))


def fly(connection, samples, children, instance, family, level, duration):
    target_system = instance + 1
    component = MAV.MAV_COMP_ID_AUTOPILOT1
    armed = offboard = False
    position = None
    sim_time = None
    starting = airborne = flight_start = None
    last_command = last_heartbeat = last_point = -math.inf
    deadline = time.monotonic() + 55 + 3 * duration
    takeoff = (0.0, 0.0, -5.0)
    mask = (MAV.POSITION_TARGET_TYPEMASK_VX_IGNORE | MAV.POSITION_TARGET_TYPEMASK_VY_IGNORE |
            MAV.POSITION_TARGET_TYPEMASK_VZ_IGNORE | MAV.POSITION_TARGET_TYPEMASK_AX_IGNORE |
            MAV.POSITION_TARGET_TYPEMASK_AY_IGNORE | MAV.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
            MAV.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)

    while time.monotonic() < deadline:
        for child in children:
            if child.poll() is not None:
                raise RuntimeError(f"Simulator process exited with code {child.returncode}")
        now = time.monotonic()
        if now - last_heartbeat >= 0.5:
            connection.mav.heartbeat_send(MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID,
                                          0, 0, MAV.MAV_STATE_ACTIVE)
            last_heartbeat = now
        while (msg := connection.recv_match()) is not None:
            if (msg.get_srcSystem(), msg.get_srcComponent()) != (target_system, component):
                continue
            if msg.get_type() == "HEARTBEAT" and msg.autopilot == MAV.MAV_AUTOPILOT_PX4:
                armed = bool(msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)
                offboard = (msg.custom_mode >> 16) & 0xff == 6
            if msg.get_type() == "LOCAL_POSITION_NED" and all(
                    math.isfinite(v) for v in (msg.x, msg.y, msg.z)):
                position = (msg.x, msg.y, msg.z)
        if samples:
            sim_time = samples[-1][0]
        if position is None or sim_time is None or now - last_point < 0.04:
            time.sleep(0.01)
            continue

        if starting is None:
            starting = sim_time
        if flight_start is not None and (not armed or not offboard):
            raise RuntimeError("PX4 left armed Offboard mode during the maneuver")
        elapsed = sim_time - flight_start if flight_start is not None else 0.0
        reference = setpoint(family, level, elapsed) if flight_start is not None else takeoff
        connection.mav.set_position_target_local_ned_send(
            0, target_system, component, MAV.MAV_FRAME_LOCAL_NED, mask,
            *reference, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        last_point = now

        if sim_time - starting >= 2.0 and now - last_command >= 1.0 and not (armed and offboard):
            if not offboard:
                connection.mav.command_long_send(target_system, component, MAV.MAV_CMD_DO_SET_MODE,
                                                 0, MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 6, 0, 0, 0, 0, 0)
            else:
                connection.mav.command_long_send(target_system, component, MAV.MAV_CMD_COMPONENT_ARM_DISARM,
                                                 0, 1, 0, 0, 0, 0, 0, 0)
            last_command = now

        if flight_start is None and armed and offboard and samples[-1][3] > 4.5:
            if airborne is None:
                airborne = sim_time
            if sim_time - airborne >= 2.0:
                flight_start = sim_time
                print(f"{family}/{level}: airborne, starting maneuver", flush=True)
        if flight_start is not None and elapsed >= duration:
            return flight_start
    raise RuntimeError(f"Flight timed out (Gazebo time={sim_time}, position={position}, "
                       f"armed={armed}, offboard={offboard})")


def record(args):
    build = args.px4_dir.resolve() / "build/px4_sitl_default"
    px4 = build / "bin/px4"
    if not px4.is_file() or not (build / "gz_env.sh").is_file():
        raise ValueError(f"Build PX4's gz_x500 SITL target first: {build}")
    # Import the existing build's Gazebo resource paths, keeping this run's settings isolated.
    gz_environment = subprocess.check_output(
        ["bash", "-c", 'source "$1" && env -0', "bash", str(build / "gz_env.sh")])
    for item in gz_environment.decode().split("\0"):
        name, _, value = item.partition("=")
        if name.startswith(("GZ_SIM_", "PX4_GZ_")):
            os.environ[name] = value
    for name in ("PX4_GZ_MODEL_NAME", "PX4_GZ_MODEL_POSE", "PX4_NET_INTERFACE", "PX4_SIM_SPEED_FACTOR"):
        os.environ.pop(name, None)
    os.environ.update(HEADLESS="1", GZ_PARTITION=f"uav_predict_{os.getpid()}", GZ_IP="127.0.0.1",
                      PX4_GZ_STANDALONE="1", PX4_GZ_WORLD=WORLD, PX4_SIM_MODEL="gz_x500",
                      PX4_PARAM_COM_RC_IN_MODE="4", PX4_ROS2_MIDDLEWARE="none")

    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    work = output / "px4"
    work.mkdir()
    samples = []
    model = f"x500_{args.instance}"

    def capture(message):
        stamp = message.header.stamp.sec + message.header.stamp.nsec * 1e-9
        for pose in message.pose:
            if pose.name == model:
                p, q = pose.position, pose.orientation
                samples.append((stamp, p.x, p.y, p.z, q.w, q.x, q.y, q.z))
                break

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    world = Path(os.environ["PX4_GZ_WORLDS"]) / f"{WORLD}.sdf"
    node = Node()
    if not node.subscribe(Pose_V, TOPIC, capture):
        raise RuntimeError(f"Unable to subscribe to {TOPIC}")
    link = mavutil.mavlink_connection(f"udpin:127.0.0.1:{14540 + args.instance}",
                                      source_system=245, source_component=MAV.MAV_COMP_ID_MISSIONPLANNER)
    try:
        with ExitStack() as stack:
            gazebo = stack.enter_context(process(["gz", "sim", "-r", "-s", str(world)],
                                                  output, output / "gazebo.log"))
            sitl = stack.enter_context(process([str(px4), "-d", "-i", str(args.instance), str(build / "etc")],
                                                work, output / "px4.log"))
            start = fly(link, samples, (gazebo, sitl), args.instance, args.family, args.level, args.duration)
    finally:
        link.close()
        node.unsubscribe(TOPIC)
        with (output / "ground_truth.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("t", "px", "py", "pz", "qw", "qx", "qy", "qz"))
            writer.writerows(samples)
    metadata = {"family": args.family, "level": args.level, "world": WORLD, "model": model,
                "truth_topic": TOPIC, "frame": "Gazebo ENU, body-to-world quaternion WXYZ",
                "start_s": start, "duration_s": args.duration, "raw_samples": len(samples),
                "px4_version": subprocess.check_output(["git", "-C", str(args.px4_dir), "describe", "--always"],
                                                       text=True).strip(),
                "gazebo_version": subprocess.check_output(["gz", "sim", "--versions"], text=True).strip()}
    (output / "flight.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(f"{args.family}/{args.level}: recorded {len(samples)} poses in {output}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--instance", type=int, choices=range(1, 10), default=1)
    parser.add_argument("--family", choices=("circle", "figure8", "reversal"), required=True)
    parser.add_argument("--level", choices=("nominal", "high"), required=True)
    parser.add_argument("--duration", type=float, default=18.0)
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration < 6.0:
        parser.error("--duration must be finite and at least six seconds")
    record(args)


if __name__ == "__main__":
    main()
