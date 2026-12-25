#!/usr/bin/env python3
"""Passes the messages of one ROS 2 topic to mscal on stdout (ADR-0008). Started by mscal, not by hand.

Listens only: it creates one subscription, publishes nothing, and calls no service and no parameter of any node.
One process per topic, so that copying images does not delay the receive time of IMU messages. A message is passed
as it was serialised; mscal reads its fields (src/devices/src/ros2_device.cpp).

Each message: "<4sIqQ" = b"MSR2", 1, host receive time (CLOCK_MONOTONIC, ns), length; then the serialised message.
b"LOST" instead of b"MSR2": the count in the time's place is how many messages the middleware lost so far (sent once
with 0 at the start when it can count them); length 0. b"RELY": how it listens, 1 reliable, 0 best effort, in the
time's place; sent once, before the first message. Messages to the user go to stderr. Exits when mscal is gone.
"""

import argparse
import os
import struct
import sys
import time

HEADER = struct.Struct("<4sIqQ")
TYPES = {"images": "sensor_msgs/msg/Image", "imu": "sensor_msgs/msg/Imu"}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--kind", choices=sorted(TYPES), required=True)
    ap.add_argument("--topic", required=True)
    a = ap.parse_args()

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
    from sensor_msgs.msg import Image, Imu

    parent = os.getppid()
    out = os.fdopen(os.dup(sys.stdout.fileno()), "wb", buffering=0)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())  # nothing else may write into the stream

    def write(data) -> None:
        view = memoryview(data)
        while len(view):
            view = view[out.write(view):]

    def on_message(data: bytes) -> None:
        received = time.monotonic_ns()
        try:
            write(HEADER.pack(b"MSR2", 1, received, len(data)))
            write(data)
        except BrokenPipeError:
            os._exit(0)
        state["n"] += 1

    def on_lost(info) -> None:
        try:
            write(HEADER.pack(b"LOST", 1, info.total_count, 0))
        except BrokenPipeError:
            os._exit(0)

    state = {"n": 0}
    rclpy.init(args=[])
    node = rclpy.create_node(f"mscal_listen_{a.kind}_{os.getpid()}", start_parameter_services=False)

    def listen() -> None:
        """Subscribes once a driver is there, as rosbag2 does: reliable when every publisher offers it (best effort loses
        pieces of large pictures), else best effort, because a reliable listener gets nothing from a best-effort driver."""
        offers = node.get_publishers_info_by_topic(a.topic)
        if not offers:
            return
        wait.cancel()
        reliable = all(o.qos_profile.reliability == QoSReliabilityPolicy.RELIABLE for o in offers)
        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=5 if a.kind == "images" else 500,
                         reliability=QoSReliabilityPolicy.RELIABLE if reliable else QoSReliabilityPolicy.BEST_EFFORT)
        kind = Image if a.kind == "images" else Imu
        write(HEADER.pack(b"RELY", 1, int(reliable), 0))
        try:
            try:
                from rclpy.event_handler import SubscriptionEventCallbacks  # since Iron
            except ImportError:
                from rclpy.qos_event import SubscriptionEventCallbacks
            node.create_subscription(kind, a.topic, on_message, qos, raw=True,
                                     event_callbacks=SubscriptionEventCallbacks(message_lost=on_lost))
        except Exception:  # this middleware cannot count losses: mscal then records them as not known
            node.create_subscription(kind, a.topic, on_message, qos, raw=True)
        else:
            write(HEADER.pack(b"LOST", 1, 0, 0))

    wait = node.create_timer(0.1, listen)

    def check() -> None:
        if os.getppid() != parent:
            os._exit(0)
        if state["n"] or state.get("said"):
            return
        state["checks"] = state.get("checks", 0) + 1
        if state["checks"] < 3:
            return
        state["said"] = True
        others = sorted(name for name, types in node.get_topic_names_and_types() if TYPES[a.kind] in types and name != a.topic)
        here = node.count_publishers(a.topic)
        print(("its driver is connected but sends nothing" if here else "nothing publishes it")
              + (f"; topics of this kind: {', '.join(others)}" if others else ""), file=sys.stderr, flush=True)

    node.create_timer(1.0, check)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # SIGTERM between two waits: rclpy (Humble) then fails on the context that its own handler has ended
        if rclpy.ok():
            raise
    return 0


if __name__ == "__main__":
    sys.exit(main())
