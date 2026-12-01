#!/usr/bin/env python3
"""Telemetry logger for the Booster T2 stress test.

Writes three CSV files into --out, once per second unless noted:

  system.csv   CPU load and clock (average and per core), memory, swap, thermal
               zones, GPU utilization / memory / temperature / power
  loop.csv     /low_state message rate and the longest gap between messages
               (how well the control loop keeps up), IMU attitude, battery
  motors.csv   one row per motor at --motor-hz: position, velocity, torque,
               temperature, lost-packet count, error flag, bus frequency

Each row carries the current phase name, read from <out>/phase.txt. run_soak.sh
writes that file; by hand, use --phase NAME at start or, while it runs,
    echo cpu > <out>/phase.txt
Without ROS 2 it still logs system.csv, so it can be tried on any Linux
machine:  python3 telemetry_logger.py --out /tmp/t --no-ros

Stop with Ctrl+C.
"""
import argparse
import csv
import glob
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

try:
    import t2_config as C
    JOINT_NAMES = C.JOINT_NAMES
except Exception:  # the logger still works without the config file
    JOINT_NAMES = []


# ----------------------------------------------------------------- system --
def read_cpu_times():
    """Return {cpu_name: (idle, total)} from /proc/stat."""
    out = {}
    with open("/proc/stat") as f:
        for line in f:
            if not line.startswith("cpu"):
                break
            parts = line.split()
            vals = [int(v) for v in parts[1:9]]
            idle = vals[3] + vals[4]          # idle + iowait
            out[parts[0]] = (idle, sum(vals))
    return out


def cpu_percent(prev, cur):
    """Per-CPU busy percentage between two read_cpu_times() samples."""
    pct = {}
    for name, (idle, total) in cur.items():
        if name not in prev:
            continue
        d_total = total - prev[name][1]
        d_idle = idle - prev[name][0]
        pct[name] = 100.0 * (1.0 - d_idle / d_total) if d_total > 0 else 0.0
    return pct


def read_meminfo():
    info = {}
    with open("/proc/meminfo") as f:
        for line in f:
            key, _, rest = line.partition(":")
            info[key] = int(rest.split()[0]) / 1024.0  # MiB
    return info


def read_thermal():
    """Return {zone_type: deg C} for every readable thermal zone."""
    zones = {}
    for path in sorted(glob.glob("/sys/class/thermal/thermal_zone*")):
        try:
            with open(os.path.join(path, "type")) as f:
                kind = f.read().strip()
            with open(os.path.join(path, "temp")) as f:
                milli = int(f.read().strip())
        except (OSError, ValueError):
            continue
        if milli <= -40000:   # unpowered sensors report a large negative value
            continue
        name = kind
        k = 2
        while name in zones:
            name = f"{kind}{k}"
            k += 1
        zones[name] = milli / 1000.0
    return zones


def read_core_clocks():
    """Return {cpu_name: current clock as a percentage of that core's hardware maximum}.

    Cores that share a clock read the same: on Thor, each pair (cpu0+cpu1, cpu2+cpu3, ...)."""
    clocks = {}
    for path in glob.glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq"):
        try:
            with open(os.path.join(path, "scaling_cur_freq")) as f:
                cur = int(f.read())
            with open(os.path.join(path, "cpuinfo_max_freq")) as f:
                top = int(f.read())
        except (OSError, ValueError):
            continue
        if top > 0:
            clocks[os.path.basename(os.path.dirname(path))] = 100.0 * cur / top
    return clocks


def read_cpufreq(clocks=None):
    """Mean current CPU frequency as a percentage of the hardware maximum."""
    clocks = read_core_clocks() if clocks is None else clocks
    return sum(clocks.values()) / len(clocks) if clocks else float("nan")


class GpuProbe:
    """GPU numbers from nvidia-smi when it works, otherwise from tegrastats."""

    FIELDS = ("gpu_util_pct", "gpu_mem_mib", "gpu_temp_c", "power_w")

    def __init__(self, out_dir):
        self.source = "none"
        self._latest = {}
        self._proc = None
        self._lock = threading.Lock()
        if shutil.which("nvidia-smi") and self._smi() is not None:
            self.source = "nvidia-smi"
        if shutil.which("tegrastats"):
            # tegrastats also reports board power, so run it whenever present.
            raw = open(os.path.join(out_dir, "tegrastats.log"), "w")
            try:
                self._proc = subprocess.Popen(["tegrastats", "--interval", "1000"],
                                              stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
                threading.Thread(target=self._read_tegrastats, args=(raw,), daemon=True).start()
                if self.source == "none":
                    self.source = "tegrastats"
            except OSError:
                raw.close()

    @staticmethod
    def _num(text):
        try:
            return float(text)
        except (TypeError, ValueError):
            return float("nan")

    def _smi(self):
        try:
            res = subprocess.run(
                ["nvidia-smi", "--query-gpu=utilization.gpu,memory.used,temperature.gpu,power.draw",
                 "--format=csv,noheader,nounits"],
                capture_output=True, text=True, timeout=3)
        except (OSError, subprocess.TimeoutExpired):
            return None
        if res.returncode != 0 or not res.stdout.strip():
            return None
        parts = [p.strip() for p in res.stdout.strip().splitlines()[0].split(",")]
        if len(parts) < 4:
            return None
        return dict(zip(self.FIELDS, (self._num(p) for p in parts[:4])))

    def _read_tegrastats(self, raw):
        for line in self._proc.stdout:
            raw.write(line)
            raw.flush()
            vals = {}
            m = re.search(r"GR3D_FREQ (\d+)%", line)
            if m:
                vals["gpu_util_pct"] = float(m.group(1))
            m = re.search(r"VDD_IN (\d+)mW", line)
            if m:
                vals["power_w"] = float(m.group(1)) / 1000.0
            m = re.search(r"gpu@(-?[\d.]+)C", line, re.I)
            if m:
                vals["gpu_temp_c"] = float(m.group(1))
            with self._lock:
                self._latest.update(vals)

    def sample(self):
        vals = {k: float("nan") for k in self.FIELDS}
        with self._lock:
            vals.update(self._latest)
        if self.source == "nvidia-smi":
            smi = self._smi() or {}
            for k, v in smi.items():
                if v == v:   # keep tegrastats values where nvidia-smi reports N/A
                    vals[k] = v
        return vals

    def close(self):
        if self._proc:
            self._proc.terminate()


# -------------------------------------------------------------------- ROS --
class RobotTap:
    """Subscribes to /low_state (and battery, if the message type exists)."""

    def __init__(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from booster_interface.msg import LowState

        self._rclpy = rclpy
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node("t2_telemetry_logger")
        self._lock = threading.Lock()
        self._last = None
        self._last_t = None
        self._count = 0
        self._max_gap = 0.0
        self._battery = None
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.node.create_subscription(LowState, "/low_state", self._on_state, qos)
        try:
            from booster_interface.msg import BatteryState
            self.node.create_subscription(BatteryState, "/battery_state", self._on_battery, qos)
            self.has_battery = True
        except ImportError:
            self.has_battery = False
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._spin = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin.start()

    def _on_state(self, msg):
        now = time.monotonic()
        with self._lock:
            if self._last_t is not None:
                self._max_gap = max(self._max_gap, now - self._last_t)
            self._last_t = now
            self._last = msg
            self._count += 1

    def _on_battery(self, msg):
        with self._lock:
            self._battery = (float(msg.voltage), float(msg.current), float(msg.soc))

    def take(self):
        """Return (latest msg, messages since last call, longest gap in s, battery) and reset the counters.

        The gap includes a silence that is still going on, so a stream that has
        stopped shows a growing gap instead of zero.
        """
        with self._lock:
            ongoing = time.monotonic() - self._last_t if self._last_t is not None else 0.0
            out = (self._last, self._count, max(self._max_gap, ongoing), self._battery)
            self._count = 0
            self._max_gap = 0.0
            return out

    def close(self):
        try:
            self._executor.shutdown()
            self._spin.join(timeout=1.0)   # a spin thread still running at exit aborts the interpreter (rclpy)
            self.node.destroy_node()
            if self._rclpy.ok():
                self._rclpy.shutdown()
        except Exception:
            pass


def read_phase(out_dir):
    try:
        with open(os.path.join(out_dir, "phase.txt")) as f:
            return f.read().strip() or "none"
    except OSError:
        return "none"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True, help="directory for the CSV files")
    ap.add_argument("--motor-hz", type=float, default=2.0, help="rows per motor per second in motors.csv")
    ap.add_argument("--duration", type=float, default=0.0, help="stop after this many seconds (0 = until Ctrl+C)")
    ap.add_argument("--no-ros", action="store_true", help="log system.csv only")
    ap.add_argument("--phase", default="", help="label for the rows, e.g. baseline (writes <out>/phase.txt)")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    if args.phase:
        with open(os.path.join(args.out, "phase.txt"), "w") as f:
            f.write(args.phase + "\n")

    tap = None
    if not args.no_ros:
        try:
            tap = RobotTap()
        except ImportError as exc:
            print(f"ROS 2 / booster_interface not available ({exc}); logging system.csv only.", file=sys.stderr)

    gpu = GpuProbe(args.out)
    zones0 = sorted(read_thermal())
    cores0 = sorted((n for n in read_cpu_times() if n != "cpu"), key=lambda n: int(n[3:]))
    print(f"Logging to {args.out}   cores: {len(cores0)}   thermal zones: {len(zones0)}   "
          f"GPU source: {gpu.source}   robot: {'yes' if tap else 'no'}"
          + (f"   battery: {'yes' if tap.has_battery else 'no'}" if tap else ""))

    sys_f = open(os.path.join(args.out, "system.csv"), "w", newline="")
    sys_w = csv.writer(sys_f)
    sys_w.writerow(["t", "phase", "cpu_pct", "cpu_min_core_pct", "load1", "mem_used_mib", "mem_avail_mib",
                    "swap_used_mib", "cpu_freq_pct", "temp_max_c", *GpuProbe.FIELDS,
                    *[f"core:{c}" for c in cores0], *[f"zone:{z}" for z in zones0],
                    *[f"freq:{c}" for c in cores0]])
    loop_f = loop_w = mot_f = mot_w = None
    if tap:
        loop_f = open(os.path.join(args.out, "loop.csv"), "w", newline="")
        loop_w = csv.writer(loop_f)
        loop_w.writerow(["t", "phase", "low_state_hz", "max_gap_ms", "roll", "pitch", "yaw",
                         "motor_temp_max_c", "motor_bus_hz_min", "battery_v", "battery_a", "battery_soc"])
        mot_f = open(os.path.join(args.out, "motors.csv"), "w", newline="")
        mot_w = csv.writer(mot_f)
        mot_w.writerow(["t", "phase", "index", "joint", "q", "dq", "tau_est", "temp_c", "lost", "error_flag", "bus_hz"])

    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())

    t0 = time.time()
    mono0 = time.monotonic()
    prev_cpu = read_cpu_times()
    motor_period = 1.0 / max(0.1, args.motor_hz)
    next_motor = 0.0
    last_tick = time.monotonic()
    k = 0
    while not stop.is_set():
        k += 1
        stop.wait(max(0.0, mono0 + k - time.monotonic()))   # 1 Hz tick
        now_m = time.monotonic()
        elapsed = now_m - last_tick
        last_tick = now_m
        t = round(time.time(), 3)
        phase = read_phase(args.out)

        cur_cpu = read_cpu_times()
        pct = cpu_percent(prev_cpu, cur_cpu)
        prev_cpu = cur_cpu
        # Each core's clock, read right after its load: analyze.py checks the clocks of busy cores.
        clocks = read_core_clocks()
        per_core = [pct.get(c, float("nan")) for c in cores0]
        mem = read_meminfo()
        zones = read_thermal()
        g = gpu.sample()
        temps = list(zones.values()) + ([g["gpu_temp_c"]] if g["gpu_temp_c"] == g["gpu_temp_c"] else [])
        sys_w.writerow([t, phase, f"{pct.get('cpu', float('nan')):.1f}",
                        f"{min(per_core) if per_core else float('nan'):.1f}",
                        f"{os.getloadavg()[0]:.2f}",
                        f"{mem['MemTotal'] - mem['MemAvailable']:.0f}", f"{mem['MemAvailable']:.0f}",
                        f"{mem.get('SwapTotal', 0) - mem.get('SwapFree', 0):.0f}",
                        f"{read_cpufreq(clocks):.0f}", f"{max(temps) if temps else float('nan'):.1f}",
                        *[f"{g[f]:.1f}" for f in GpuProbe.FIELDS],
                        *[f"{v:.0f}" for v in per_core],
                        *[f"{zones.get(z, float('nan')):.1f}" for z in zones0],
                        *[f"{clocks.get(c, float('nan')):.0f}" for c in cores0]])
        sys_f.flush()

        if tap:
            msg, count, gap, battery = tap.take()
            hz = count / elapsed if elapsed > 0 else 0.0
            if msg is None:
                loop_w.writerow([t, phase, "0.0", "", "", "", "", "", "", "", "", ""])
            else:
                motors = msg.motor_state_serial
                rpy = msg.imu_state.rpy
                bat = battery or ("", "", "")
                loop_w.writerow([t, phase, f"{hz:.1f}", f"{gap * 1000:.1f}",
                                 f"{rpy[0]:.3f}", f"{rpy[1]:.3f}", f"{rpy[2]:.3f}",
                                 max((int(m.temperature) for m in motors), default=""),
                                 min((int(m.reserve[1]) for m in motors), default=""), *bat])
                if now_m - mono0 >= next_motor:
                    next_motor = now_m - mono0 + motor_period - 0.001
                    for i, m in enumerate(motors):
                        name = JOINT_NAMES[i] if i < len(JOINT_NAMES) and len(motors) == len(JOINT_NAMES) else f"motor_{i}"
                        mot_w.writerow([t, phase, i, name, f"{m.q:.4f}", f"{m.dq:.3f}", f"{m.tau_est:.2f}",
                                        int(m.temperature), int(m.lost), int(m.reserve[0]), int(m.reserve[1])])
            loop_f.flush()
            mot_f.flush()

        if args.duration and time.time() - t0 >= args.duration:
            break

    for f in (sys_f, loop_f, mot_f):
        if f:
            f.close()
    gpu.close()
    if tap:
        tap.close()
    print(f"Logger stopped after {time.time() - t0:.0f} s.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
