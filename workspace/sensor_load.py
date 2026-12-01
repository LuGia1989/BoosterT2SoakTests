#!/usr/bin/env python3
"""Sensor load for the Booster T2 stress test.

Finds every sensor-type topic the robot publishes (cameras, depth, LiDAR, IMU,
joint and low-level state, odometry, TF), subscribes to all of them at once,
deserializes every message and checksums image and point-cloud payloads. That
loads the sensor drivers, DDS and memory bandwidth the way a full perception
stack would, and measures what each stream actually delivers:

  rate (Hz), throughput (MB/s), longest gap between messages, and latency
  from the message timestamp to arrival.

Results print every --interval seconds and go to <out>/sensors.csv.

    python3 sensor_load.py --list                 # show what would be subscribed
    python3 sensor_load.py --duration 300 --out runs/test1
"""
import argparse
import csv
import os
import re
import signal
import sys
import threading
import time
import zlib

SENSOR_TYPES = {
    "sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/CameraInfo",
    "sensor_msgs/msg/PointCloud2", "sensor_msgs/msg/LaserScan", "sensor_msgs/msg/Imu",
    "sensor_msgs/msg/JointState", "sensor_msgs/msg/MagneticField", "sensor_msgs/msg/Range",
    "sensor_msgs/msg/Temperature", "sensor_msgs/msg/BatteryState",
    "nav_msgs/msg/Odometry", "tf2_msgs/msg/TFMessage",
    "booster_interface/msg/LowState", "booster_interface/msg/Odometer",
    "booster_interface/msg/FallDownState", "booster_interface/msg/RobotStatesMsg",
    "booster_interface/msg/HandDdsMsg", "booster_interface/msg/BatteryState",
}
SKIP_TOPICS = {"/rosout", "/parameter_events"}


class TopicStats:
    __slots__ = ("topic", "type", "lock", "count", "nbytes", "last", "max_gap", "lat_sum", "lat_max", "lat_n", "total")

    def __init__(self, topic, type_name):
        self.topic, self.type = topic, type_name
        self.lock = threading.Lock()
        self.total = 0
        self.last = None
        self._reset()

    def _reset(self):
        self.count = 0
        self.nbytes = 0
        self.max_gap = 0.0
        self.lat_sum = 0.0
        self.lat_max = 0.0
        self.lat_n = 0

    def add(self, nbytes, latency):
        now = time.monotonic()
        with self.lock:
            if self.last is not None:
                self.max_gap = max(self.max_gap, now - self.last)
            self.last = now
            self.count += 1
            self.total += 1
            self.nbytes += nbytes
            if latency is not None:
                self.lat_sum += latency
                self.lat_max = max(self.lat_max, latency)
                self.lat_n += 1

    def take(self):
        with self.lock:
            out = (self.count, self.nbytes, self.max_gap,
                   self.lat_sum / self.lat_n if self.lat_n else None,
                   self.lat_max if self.lat_n else None)
            self._reset()
            return out


def make_callback(stats, touch):
    def callback(msg):
        nbytes = 0
        data = getattr(msg, "data", None)
        if data is not None and hasattr(data, "__len__"):
            try:
                nbytes = len(data) * getattr(data, "itemsize", 1)
                if touch and nbytes:
                    zlib.crc32(memoryview(data))   # read every byte of the payload
            except TypeError:
                pass
        latency = None
        header = getattr(msg, "header", None)
        if header is not None:
            try:
                stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
            except AttributeError:         # a field named "header" that is not a std_msgs/Header
                stamp = 0
            if stamp > 0:
                lat = time.time() - stamp
                if -1.0 < lat < 10.0:      # ignore streams stamped from another clock
                    latency = lat
        stats.add(nbytes, latency)
    return callback


def read_phase(out_dir):
    try:
        with open(os.path.join(out_dir, "phase.txt")) as f:
            return f.read().strip() or "none"
    except OSError:
        return "none"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--duration", type=float, default=300.0)
    ap.add_argument("--interval", type=float, default=5.0, help="seconds between reports")
    ap.add_argument("--out", default=".", help="directory for sensors.csv")
    ap.add_argument("--all", action="store_true", help="subscribe to every topic, not only sensor types")
    ap.add_argument("--include", default="", help="also subscribe to topics matching this regex")
    ap.add_argument("--exclude", default="", help="skip topics matching this regex")
    ap.add_argument("--no-touch", action="store_true", help="do not checksum image / point-cloud payloads")
    ap.add_argument("--discover", type=float, default=3.0, help="seconds to wait for topic discovery")
    ap.add_argument("--list", action="store_true", help="list the topics that would be subscribed, then exit")
    args = ap.parse_args()

    try:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message
    except ImportError as exc:
        sys.exit(f"ROS 2 not available ({exc}).\n"
                 "Run on the robot after: source /opt/booster/BoosterRos2Interface/install/setup.bash")

    rclpy.init()
    node = rclpy.create_node("t2_sensor_load")
    time.sleep(args.discover)
    include = re.compile(args.include) if args.include else None
    exclude = re.compile(args.exclude) if args.exclude else None

    chosen, skipped = [], []
    for topic, types in sorted(node.get_topic_names_and_types()):
        if topic in SKIP_TOPICS or not types:
            continue
        type_name = types[0]
        wanted = args.all or type_name in SENSOR_TYPES or (include and include.search(topic))
        if exclude and exclude.search(topic):
            wanted = False
        (chosen if wanted else skipped).append((topic, type_name))

    if args.list or not chosen:
        print("Would subscribe to:" if chosen else "No sensor-type topics found.")
        for topic, type_name in chosen:
            print(f"  {topic:45s} {type_name}")
        print("Other topics on the graph (add with --include REGEX or --all):")
        for topic, type_name in skipped:
            print(f"  {topic:45s} {type_name}")
        node.destroy_node()
        rclpy.shutdown()
        return 0 if args.list else 1

    stats = []
    for topic, type_name in chosen:
        try:
            msg_type = get_message(type_name)
        except (AttributeError, ModuleNotFoundError, ValueError) as exc:
            print(f"skipping {topic}: cannot load {type_name} ({exc})")
            continue
        st = TopicStats(topic, type_name)
        node.create_subscription(msg_type, topic, make_callback(st, not args.no_touch),
                                 qos_profile_sensor_data)
        stats.append(st)
    print(f"Subscribed to {len(stats)} topics.")

    # Everything runs on this one thread: the loop below takes each message, runs
    # its callback, and prints the reports in between. Do not switch back to
    # rclpy's MultiThreadedExecutor: it re-queues every callback that is still
    # waiting for a free thread, that bookkeeping starves the threads that would
    # run them, and throughput collapses (on Jazzy it delivered 1-13 Hz of topics
    # published at 15-100 Hz). Python runs one callback at a time anyway.
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())

    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, "sensors.csv")
    new_file = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        writer = csv.writer(f)
        if new_file:
            writer.writerow(["t", "phase", "topic", "type", "hz", "mb_per_s", "max_gap_ms",
                             "latency_mean_ms", "latency_max_ms"])
        t_start = last = time.monotonic()
        cpu_last = time.thread_time()
        while not stop.is_set() and time.monotonic() - t_start < args.duration:
            due = last + args.interval
            while not stop.is_set() and time.monotonic() < due:
                # One message, or nothing within 0.1 s. Keep the timeout constant:
                # rclpy rebuilds its wait set whenever the arguments change.
                executor.spin_once(timeout_sec=0.1)
            now = time.monotonic()
            window = now - last
            last = now
            # Share of the window this thread spent working instead of waiting for
            # messages. Near 100% it has no headroom left, and the rates it reports
            # may be its own limit rather than the sensors'.
            cpu_now = time.thread_time()
            busy = (cpu_now - cpu_last) / window
            cpu_last = cpu_now
            phase = read_phase(args.out)
            rows = []
            for st in stats:
                count, nbytes, gap, lat_mean, lat_max = st.take()
                rows.append((nbytes / window / 1e6, count / window, gap, lat_mean, lat_max, st))
            rows.sort(key=lambda r: (-r[0], -r[1]))
            total_mb = sum(r[0] for r in rows)
            print(f"\n[{now - t_start:6.0f}s] phase={phase}  total {total_mb:.1f} MB/s  sensor_load busy {busy:.0%}")
            if busy > 0.9:
                print("  WARNING: sensor_load.py has no headroom left, so the rates below may be its own\n"
                      "  limit rather than the sensors'. Use --no-touch, or fewer topics with --exclude.")
            print(f"  {'topic':42s} {'Hz':>7s} {'MB/s':>7s} {'gap ms':>7s} {'lat ms':>7s}")
            for mb, hz, gap, lat_mean, lat_max, st in rows:
                lat = f"{lat_mean * 1000:7.1f}" if lat_mean is not None else "      -"
                flag = "  <-- silent" if hz == 0 else ""
                print(f"  {st.topic[:42]:42s} {hz:7.1f} {mb:7.2f} {gap * 1000:7.0f} {lat}{flag}")
                writer.writerow([round(time.time(), 1), phase, st.topic, st.type, f"{hz:.2f}", f"{mb:.3f}",
                                 f"{gap * 1000:.1f}",
                                 f"{lat_mean * 1000:.1f}" if lat_mean is not None else "",
                                 f"{lat_max * 1000:.1f}" if lat_max is not None else ""])
            f.flush()

    silent = [st.topic for st in stats if st.total == 0]
    if silent:
        print("\nTopics that never delivered a message: " + ", ".join(silent))
    executor.shutdown()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
