#!/usr/bin/env python3
"""Web page for run_soak.sh: choose the phases, start and stop a soak, watch it run, and
read the results, in a browser.

    python3 soak_ui.py                  # then open http://localhost:8080
                                        # (or http://localhost:8080/pro: soak_ui_pro.html,
                                        # the same page laid out as a console)
    python3 soak_ui.py --port 8081
    python3 soak_ui.py --host 0.0.0.0   # reachable from other computers: anyone who can
                                        # reach the port can then start a soak here

Run it in the ros2-thermal container, next to run_soak.sh, analyze.py and soak_ui.html:

    docker exec -it ros2-thermal python3 soak_ui.py

A soak started from the page runs ./run_soak.sh in a session of its own, with its console
output in runs/<run>/run_soak.log, so it keeps going if this server stops; start the
server again and it finds the soak. For every run folder the page shows what
`python3 analyze.py runs/<run>` prints, and the temperature and board-power summaries of
HOW-TO.md section 7.3, worked out the same way. Uses only the Python standard library.
"""
import argparse
import bisect
import calendar
import csv
import functools
import io
import json
import math
import os
import re
import shlex
import signal
import socket
import subprocess
import sys
import tarfile
import threading
import time
import traceback
from collections import OrderedDict
from decimal import Decimal, InvalidOperation
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(HERE, "runs")
PAGE = os.path.join(HERE, "soak_ui.html")
PRO_PAGE = os.path.join(HERE, "soak_ui_pro.html")   # the same page laid out as a console, at /pro
PAGES = {"/": PAGE, "/index.html": PAGE, "/pro": PRO_PAGE, "/pro/": PRO_PAGE, "/soak_ui_pro.html": PRO_PAGE}
SOAK = os.path.join(HERE, "run_soak.sh")
META = "soak_ui.json"       # what this server recorded about a soak it started
CONSOLE = "run_soak.log"    # the soak's console output
SOC_TEMP = 95.0             # analyze.py's --soc-temp default
ANALYZE_RESERVE = 4.0       # analyze.py's --reserve-gb default
BUSY_PCT = 90               # analyze.py's: a core this busy runs at its full clock unless throttled
STARTING_SECS = 12          # run_soak.sh's "starting" step before the combined phase, as measured
MIN_MINUTES, MAX_MINUTES = Decimal("0.1"), Decimal(1440)    # the phase lengths the page takes: 6 s to 24 h
MIN_CPU_CORES = 2           # run_soak.sh --cpu-cores takes 2 up to every core
LOOPBACK = {"localhost", "127.0.0.1", "::1"}

PHASES = [  # name, run_soak.sh's variable for its length, what the phase does
    ("baseline", "T_BASELINE", "Idle: the reference for the other phases."),
    ("cpu", "T_CPU", "stress-ng on every core (compute_stress.sh --cpu-only)."),
    ("memory", "T_MEMORY", "stress-ng fills RAM down to the reserve (compute_stress.sh --mem-only)."),
    ("gpu", "T_GPU", "Matrix multiplies on the GPU (gpu_burn.py)."),
    ("sensors", "T_SENSORS", "Reads every sensor topic (sensor_load.py): the reference sensor rates."),
    ("combined", "T_COMBINED", "Everything at once: the GPU and sensor loads, then CPU and memory."),
    ("cooldown", "T_COOLDOWN", "Idle: how fast the computer cools down."),
]
PHASE_NAMES = [p[0] for p in PHASES]
# What those phases do with the page's "T2 All tests" switch off (run_soak.sh --no-sensors).
SENSOR_TEST_OFF = {
    "sensors": "Off: T2 All tests is off, so there is no sensor test.",
    "combined": "Everything but the sensor load: the GPU load, then CPU and memory.",
}
# The cpu phase on fewer than every core (run_soak.sh --cpu-cores); the page fills in the numbers.
CPU_CORES_ABOUT = "stress-ng on {cores} of the {total} cores (compute_stress.sh --cpu-only)."
# Scripts whose processes would spoil a soak, or be spoiled by one.
LOAD_SCRIPTS = {"run_soak.sh", "with_logger.sh", "compute_stress.sh", "gpu_burn.py", "sensor_load.py",
                "telemetry_logger.py"}
INTERPRETER = re.compile(r"python3?(\.\d+)?|bash|sh|dash")

# The temperature and board-power summaries of HOW-TO.md section 7.3. temperatures() and
# board_power() print the same; the page shows these as the commands that give them.
TEMP_SNIPPET = r'''python3 - runs/<run> <<'EOF'
import csv, sys, collections
rows = list(csv.DictReader(open(sys.argv[1] + "/system.csv")))
zones = [k for k in rows[0] if k.startswith("zone:")]
by = collections.defaultdict(list)
for r in rows:
    by[r["phase"]].append(r)
for phase, rs in by.items():
    if phase in ("none", "starting"):
        continue
    print(f"{phase} ({len(rs)} s)")
    for z in zones:
        v = [float(r[z]) for r in rs]
        rise = f"{max(v[-12:]) - max(v[-72:-60]):+5.1f}" if len(v) >= 72 else "    -"
        print(f"  {z[5:]:15s} start {v[0]:5.1f}  peak {max(v):5.1f}  rise in the last minute {rise}")
EOF'''
POWER_SNIPPET = r"""grep -oE "VIN [0-9]+mW" runs/<run>/tegrastats.log |
  awk '{v = $2 + 0; s += v; if (v > m) m = v} END {printf "board power: mean %.1f W, max %.1f W over %d samples\n", s / NR / 1000, m / 1000, NR}'"""

VIN = re.compile(r"VIN ([0-9]+)mW")                        # what that grep matches
RAIL = re.compile(r"\b([A-Z][A-Z0-9_]*) (\d+)mW/\d+mW")    # every power rail in a tegrastats line
TEGRA_TIME = re.compile(r"^(\d\d)-(\d\d)-(\d{4}) (\d\d):(\d\d):(\d\d)")

LOCK = threading.Lock()
ACTIVE = None       # the Soak being watched
LAST = None         # how the last watched soak ended
VERDICTS = {}       # run -> (system.csv signature, verdict), from analyze.py
LISTED = {}         # run folder -> (system.csv signature, phases), for the run list


class Refused(Exception):
    """A request that cannot be done right now (HTTP 409)."""


class BadLength(ValueError):
    """A phase length the page cannot use; `phase` says which phase."""

    def __init__(self, phase, message):
        super().__init__(message)
        self.phase = phase


# ----------------------------------------------------------------- small helpers
def num(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return math.nan


def rnd(x, digits=1):
    """A number for JSON: rounded, or None when it is missing."""
    return None if x is None or math.isnan(x) else round(x, digits)


def _stat(fn, values):
    values = [v for v in values if not math.isnan(v)]
    return fn(values) if values else math.nan


def vmax(values):
    return _stat(max, values)


def vmin(values):
    return _stat(min, values)


def vmean(values):
    return _stat(lambda v: sum(v) / len(v), values)


def read_text(path, default=""):
    try:
        with open(path, errors="replace") as f:
            return f.read()
    except OSError:
        return default


def read_csv(path):
    """Every complete row of a CSV file (a file being written may end in half a row)."""
    try:
        with open(path, newline="", errors="replace") as f:
            return [r for r in csv.DictReader(f) if None not in r.values() and r.get("t")]
    except OSError:
        return []


def edge_rows(path):
    """The first and the last complete row of a CSV file, without reading all of it."""
    try:
        with open(path, "rb") as f:
            head = f.readline().decode(errors="replace").strip().split(",")
            first = f.readline().decode(errors="replace").strip().split(",")
            f.seek(0, os.SEEK_END)
            f.seek(max(0, f.tell() - 32768))
            tail = f.read().decode(errors="replace").splitlines()
    except OSError:
        return None, None
    first = dict(zip(head, first)) if len(first) == len(head) else None
    last = None
    for line in reversed(tail):
        cells = line.split(",")
        if len(cells) == len(head) and cells[0] != head[0]:
            last = dict(zip(head, cells))
            break
    return first, last


def last_rows(path, count):
    """The last `count` complete rows of a CSV file, oldest first (fewer if it has fewer), without
    reading all of it."""
    try:
        with open(path, "rb") as f:
            head = f.readline().decode(errors="replace").strip().split(",")
            f.seek(0, os.SEEK_END)
            f.seek(max(0, f.tell() - 32768))
            tail = f.read().decode(errors="replace").splitlines()
    except OSError:
        return []
    rows = []
    for line in reversed(tail):
        cells = line.split(",")
        if len(cells) == len(head) and cells[0] != head[0]:
            rows.insert(0, dict(zip(head, cells)))
            if len(rows) == count:
                break
    return rows


def tail_lines(path, count, chunk=65536):
    try:
        with open(path, "rb") as f:
            f.seek(0, os.SEEK_END)
            size = f.tell()
            f.seek(max(0, size - chunk))
            data = f.read().decode(errors="replace")
    except OSError:
        return []
    lines = [line.split("\r")[-1] for line in data.replace("\r\n", "\n").split("\n")]
    if size > chunk:
        lines = lines[1:]               # probably cut in the middle
    if lines and lines[-1] == "":
        lines.pop()
    return lines[-count:]


def file_sig(path):
    try:
        st = os.stat(path)
        return st.st_mtime_ns, st.st_size
    except OSError:
        return None


def run_path(name):
    """The folder of run `name`: it has to be a folder right inside runs/."""
    if not name or "/" in name or "\\" in name or "\0" in name or name.startswith("."):
        raise FileNotFoundError(name)
    path = os.path.join(RUNS, name)
    if not os.path.isdir(path):
        raise FileNotFoundError(name)
    return path


def read_meta(path):
    try:
        with open(os.path.join(path, META)) as f:
            meta = json.load(f)
        return meta if isinstance(meta, dict) else None
    except (OSError, ValueError):
        return None


def write_meta(path, meta):
    tmp = os.path.join(path, META + ".tmp")
    with open(tmp, "w") as f:
        json.dump(meta, f, indent=1)
    os.replace(tmp, os.path.join(path, META))


def soak_defaults():
    """Phase lengths and option defaults, read from run_soak.sh so the page always matches it."""
    found = {}
    for key, value in re.findall(r"\b(T_[A-Z_]+|RESERVE_GB|GPU_MEM_GB|GPU_SIZE)=(\d+)\b", read_text(SOAK)):
        found.setdefault(key, int(value))
    fallback = dict(T_BASELINE=120, T_CPU=300, T_MEMORY=300, T_GPU=300, T_SENSORS=300, T_COMBINED=900,
                    T_COOLDOWN=180, T_SENSOR_REF=60, RESERVE_GB=4, GPU_MEM_GB=4, GPU_SIZE=4096)
    return {k: found.get(k, v) for k, v in fallback.items()}


# Phase lengths in minutes go to run_soak.sh as --<phase>-minutes, with at most 2 decimals, so
# they are kept here as whole hundredths of a minute and turned into seconds as run_soak.sh does.
def minutes_secs(hundredths):
    """What run_soak.sh makes of a length in minutes: whole seconds, halves rounded up."""
    return (hundredths * 6 + 5) // 10


def secs_hundredths(secs):
    """Seconds in hundredths of a minute, rounded: 120 is 200, 24 is 40."""
    return (secs * 100 + 30) // 60


def minutes_text(hundredths):
    """Hundredths of a minute written as --<phase>-minutes takes them: 2, 0.5, 1.25."""
    whole, cents = divmod(hundredths, 100)
    return f"{whole}.{cents:02d}".rstrip("0") if cents else str(whole)


def phase_minutes(name, raw):
    """The page's length for phase `name`, in minutes, as hundredths of a minute."""
    try:
        value = Decimal(str(raw).strip())
    except InvalidOperation:
        value = None
    if value is None or not value.is_finite():
        raise BadLength(name, f"Give the {name} phase a length in minutes, such as 5 or 0.5.")
    if not MIN_MINUTES <= value <= MAX_MINUTES:
        raise BadLength(name, f"The {name} phase can be {MIN_MINUTES} to {MAX_MINUTES} minutes long.")
    cents = value * 100
    if cents != cents.to_integral_value():
        raise BadLength(name, f"Give the {name} phase's length with at most 2 decimals.")
    return int(cents)


@functools.lru_cache(maxsize=None)
def have_ros():
    """Whether run_soak.sh will find ROS 2: the test it makes, run in bash as it is."""
    try:
        return subprocess.run(["bash", "-c", 'python3 -c "import rclpy"'], cwd=HERE, stdin=subprocess.DEVNULL,
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=60).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def cpu_total():
    """The cores run_soak.sh counts with nproc: the ones it may run on, as this server may."""
    try:
        return len(os.sched_getaffinity(0))
    except (AttributeError, OSError):
        return os.cpu_count() or 1


def mem_total_gib():
    m = re.search(r"^MemTotal:\s+(\d+) kB", read_text("/proc/meminfo"), re.M)
    return int(m.group(1)) / 2 ** 20 if m else None


def oom_kill_count():
    """How many processes the kernel has killed for lack of memory since boot, machine-wide."""
    m = re.search(r"^oom_kill (\d+)$", read_text("/proc/vmstat"), re.M)
    return int(m.group(1)) if m else None


# ------------------------------------------------------------------- processes
def proc_table():
    """{pid: (parent pid, argv)} for every live process this container can see."""
    table = {}
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        try:
            with open(f"/proc/{entry}/stat") as f:
                fields = f.read().rsplit(")", 1)[1].split()
            with open(f"/proc/{entry}/cmdline", "rb") as f:
                argv = [a.decode(errors="replace") for a in f.read().split(b"\0") if a]
        except (OSError, IndexError):
            continue
        if len(fields) >= 2 and fields[0] != "Z":
            table[int(entry)] = (int(fields[1]), argv)
    return table


def is_load(argv):
    if not argv:
        return False
    exe = os.path.basename(argv[0])
    if exe.startswith("stress-ng") or exe in LOAD_SCRIPTS:
        return True
    if INTERPRETER.fullmatch(exe):
        script = next((a for a in argv[1:] if not a.startswith("-")), "")
        return os.path.basename(script) in LOAD_SCRIPTS
    return False


def descendants(root, table):
    children = {}
    for pid, (ppid, _) in table.items():
        children.setdefault(ppid, []).append(pid)
    out, todo = [], [root]
    while todo:
        for child in children.get(todo.pop(), []):
            out.append(child)
            todo.append(child)
    return out


def other_loads(exclude=None):
    """Test loads running in this container, apart from the soak with pid `exclude`."""
    table = proc_table()
    skip = {exclude, *descendants(exclude, table)} if exclude else set()
    return [{"pid": pid, "cmd": " ".join(argv)[:200]} for pid, (_, argv) in sorted(table.items())
            if pid not in skip and pid != os.getpid() and is_load(argv)]


def signal_tree(root, sig):
    """Send `sig` to a process and everything it started (stress-ng runs in sessions of its own)."""
    for pid in [root] + descendants(root, proc_table()):
        try:
            os.kill(pid, sig)
        except OSError:
            pass


def soak_alive(pid, name):
    """True while `pid` is the run_soak.sh writing to runs/<name>."""
    try:
        with open(f"/proc/{pid}/stat") as f:
            if f.read().rsplit(")", 1)[1].split()[0] == "Z":
                return False
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            argv = f.read().decode(errors="replace").split("\0")
    except (OSError, IndexError):
        return False
    return any(a.endswith("run_soak.sh") for a in argv) and f"runs/{name}" in argv


def code_from_console(path):
    """run_soak.sh's exit code, worked out from the last things it printed."""
    text = "\n".join(tail_lines(os.path.join(path, CONSOLE), 80))
    if "Interrupted: stopping every load." in text:
        return 130
    m = re.search(r"^RESULT: (PASS|FAIL|INCOMPLETE)\b", text, re.M)
    return {"PASS": 0, "FAIL": 1, "INCOMPLETE": 3}[m.group(1)] if m else None


class Soak:
    """The soak this server watches: one it started, or one it found running when it started."""

    def __init__(self, name, pid, meta, proc=None):
        self.name, self.pid, self.meta, self.proc = name, pid, meta, proc
        self.path = os.path.join(RUNS, name)
        self.stop_requested = None      # time.monotonic() of the Stop
        self.escalated = 0              # 1: TERM sent to every process, 2: KILL
        self.oom_seen = oom_kill_count()

    def poll(self):
        """(finished, exit code); the code is None when it cannot be known."""
        if self.proc is not None:
            code = self.proc.poll()
            if code is None:
                return False, None
            return True, 128 - code if code < 0 else code
        if soak_alive(self.pid, self.name):
            return False, None
        return True, code_from_console(self.path)


# -------------------------------------------------------------- starting a soak
def run_name(label):
    return time.strftime("%Y%m%d_%H%M%S") + (f"_{label}" if label else "")


def plan_soak(q):
    """The run_soak.sh command for the page's choices (a dict); ValueError says what is wrong."""
    d = soak_defaults()
    if "scale" in q or "combined" in q:
        # what the page sent before the phase lengths were set in minutes
        raise ValueError("This page is older than soak_ui.py: reload it.")
    chosen = q.get("phases")
    if isinstance(chosen, str):
        chosen = chosen.replace(",", " ").split()
    if not isinstance(chosen, list) or not chosen:
        raise ValueError("Pick at least one phase.")
    for p in chosen:
        if p not in PHASE_NAMES:
            raise ValueError(f"Unknown phase: {p!r}.")
    phases = [p for p in PHASE_NAMES if p in chosen]       # run_soak.sh's order, each phase once
    uses = set(phases)
    # The "T2 All tests" switch: off leaves out the sensor test (run_soak.sh --no-sensors).
    sensor_test = q.get("sensor_test", True)
    if not isinstance(sensor_test, bool):
        raise ValueError("sensor_test has to be true or false.")
    if not sensor_test and "sensors" in uses:
        raise ValueError("The sensors phase is the sensor test: turn T2 All tests on to run it.")
    minutes = q.get("minutes") or {}
    if not isinstance(minutes, dict):
        raise ValueError("minutes has to be an object: a length in minutes for each phase.")

    def number(key, default, lo, hi, what, whole=True):
        raw = q.get(key)
        if raw is None or str(raw).strip() == "":
            return default
        try:
            value = float(str(raw).strip())
        except ValueError:
            value = math.nan
        if not math.isfinite(value):
            raise ValueError(f"{what} must be a number.")
        if whole and value != int(value):
            raise ValueError(f"{what} must be a whole number.")
        if not lo <= value <= hi:
            raise ValueError(f"{what} must be from {lo:g} to {hi:g}.")
        return int(value) if whole else value

    reserve = number("reserve_gb", d["RESERVE_GB"], 2, 64, "The memory reserve")   # compute_stress.sh: >= 2
    gpu_mem = number("gpu_mem_gb", d["GPU_MEM_GB"], 0, 64, "The GPU memory", whole=False)
    gpu_size = number("gpu_size", d["GPU_SIZE"], 256, 16384, "The matrix size")
    total = cpu_total()
    cpu_cores = number("cpu_cores", total, MIN_CPU_CORES, total, "The cpu phase's number of cores")
    label = str(q.get("label") or "").strip()
    if label and not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,39}", label):
        raise ValueError("The name can have letters, digits, '.', '_' and '-', up to 40 of them.")

    # Each phase that runs gets the page's length, if it sent one; the others keep run_soak.sh's.
    # run_soak.sh makes every phase at least 5 s long.
    hundredths, lengths = {}, {}
    for name, var, _ in PHASES:
        raw = minutes.get(name) if name in uses else None
        hundredths[name] = secs_hundredths(d[var]) if raw is None else phase_minutes(name, raw)
        lengths[name] = max(5, d[var] if raw is None else minutes_secs(hundredths[name]))
    # run_soak.sh gives a run with combined but not sensors a short sensors phase just before
    # combined: the reference for the sensor rates under load. It needs ROS 2, as the sensor load does.
    sensor_ref = (min(lengths["sensors"], d["T_SENSOR_REF"])
                  if sensor_test and "combined" in uses and "sensors" not in uses and have_ros() else 0)
    blocks = []
    for p in phases:
        if p == "combined":
            if sensor_ref:
                blocks.append(["sensors", sensor_ref])
            blocks.append(["starting", STARTING_SECS])
        blocks.append([p, lengths[p]])

    cmd = ["./run_soak.sh"]
    if phases != PHASE_NAMES and (sensor_test or phases != [p for p in PHASE_NAMES if p != "sensors"]):
        cmd += ["--phases", " ".join(phases)]     # (--no-sensors alone already leaves out sensors)
    for name, var, _ in PHASES:
        if name in uses and lengths[name] != max(5, d[var]):
            cmd += [f"--{name}-minutes", minutes_text(hundredths[name])]
    if not sensor_test and "combined" in uses:      # the only phase it changes that can still run
        cmd.append("--no-sensors")
    if "cpu" in uses and cpu_cores != total:
        cmd += ["--cpu-cores", str(cpu_cores)]
    if uses & {"memory", "combined"} and reserve != d["RESERVE_GB"]:
        cmd += ["--reserve-gb", str(reserve)]
    if uses & {"gpu", "combined"}:
        if gpu_mem != d["GPU_MEM_GB"]:
            cmd += ["--gpu-mem-gb", f"{gpu_mem:g}"]
        if gpu_size != d["GPU_SIZE"]:
            cmd += ["--gpu-size", str(gpu_size)]
    return {"phases": phases, "lengths": lengths, "blocks": blocks, "sensor_ref": sensor_ref,
            "total_secs": 3 + sum(secs for _, secs in blocks),
            "minutes": {name: minutes_text(h) for name, h in hundredths.items()}, "sensor_test": sensor_test,
            "cpu_cores": cpu_cores if "cpu" in uses else None, "cpu_total": total,
            "reserve_gb": reserve if uses & {"memory", "combined"} else d["RESERVE_GB"],
            "label": label, "command": cmd}


def preview(q):
    try:
        plan = plan_soak(q)
    except ValueError as e:
        return {"ok": False, "error": str(e), "phase": getattr(e, "phase", None)}
    plan["command_text"] = shlex.join(plan["command"] + ["--out", f"runs/{run_name(plan['label'])}"])
    plan["ok"] = True
    return plan


def start_soak(q):
    global ACTIVE
    plan = plan_soak(q)
    with LOCK:
        if ACTIVE is not None:
            raise Refused(f"A soak is already running in runs/{ACTIVE.name}.")
        busy = other_loads()
        if busy:
            raise Refused("Another test is running in this container, so a soak now would measure both. "
                          "Stop it first: " + "; ".join(f"pid {b['pid']} {b['cmd']}" for b in busy[:3]))
        name = run_name(plan["label"])
        path = os.path.join(RUNS, name)
        try:
            os.makedirs(path)
        except FileExistsError:
            raise Refused(f"runs/{name} already exists: wait a second, or give the run a name.") from None
        cmd = plan["command"] + ["--out", f"runs/{name}"]
        with open(os.path.join(path, CONSOLE), "ab") as log:
            proc = subprocess.Popen(cmd, cwd=HERE, stdin=subprocess.DEVNULL, stdout=log,
                                    stderr=subprocess.STDOUT, start_new_session=True)
        meta = {
            "run": name, "pid": proc.pid, "command": shlex.join(cmd), "phases": plan["phases"],
            "blocks": plan["blocks"], "reserve_gb": plan["reserve_gb"], "sensor_test": plan["sensor_test"],
            "cpu_cores": plan["cpu_cores"],
            "started": round(time.time(), 1), "finished": None, "exit_code": None, "stopped": False,
            "oom_kill_count_start": oom_kill_count(), "oom_kill_count_end": None, "oom_kills": [],
        }
        write_meta(path, meta)
        ACTIVE = Soak(name, proc.pid, meta, proc)
    print(f"soak_ui: started runs/{name} (pid {proc.pid}): {meta['command']}", flush=True)
    return {"run": name, "command": meta["command"]}


def stop_soak():
    with LOCK:
        s = ACTIVE
        if s is None:
            raise Refused("No soak is running.")
        if s.stop_requested is None:
            s.stop_requested = time.monotonic()
            s.meta["stopped"] = True
            write_meta(s.path, s.meta)
            try:
                os.kill(s.pid, signal.SIGINT)   # what Ctrl+C sends: run_soak.sh then stops every load
            except ProcessLookupError:
                pass
    print(f"soak_ui: stopping runs/{s.name}", flush=True)
    return {"run": s.name}


def watch():
    """Once a second: notice the soak ending, count OOM kills, and force a stop that hangs."""
    global ACTIVE, LAST
    while True:
        time.sleep(1)
        ended = None
        with LOCK:
            s = ACTIVE
            if s is None:
                continue
            try:
                count = oom_kill_count()
                if count is not None and s.oom_seen is not None and count > s.oom_seen:
                    phase = read_text(os.path.join(s.path, "phase.txt")).strip() or "none"
                    s.meta.setdefault("oom_kills", []).append(
                        {"t": round(time.time(), 1), "count": count - s.oom_seen, "phase": phase})
                    write_meta(s.path, s.meta)
                if count is not None:
                    s.oom_seen = count
                done, code = s.poll()
                if done:
                    s.meta.update(finished=round(time.time(), 1), exit_code=code, oom_kill_count_end=count)
                    write_meta(s.path, s.meta)
                    LAST = {"run": s.name, "exit_code": code, "stopped": bool(s.meta.get("stopped")),
                            "finished": s.meta["finished"]}
                    ACTIVE = None
                    ended = (s.name, code)
                elif s.stop_requested is not None:
                    waited = time.monotonic() - s.stop_requested
                    if waited > 60 and s.escalated < 2:
                        signal_tree(s.pid, signal.SIGKILL)
                        s.escalated = 2
                    elif waited > 30 and s.escalated < 1:
                        signal_tree(s.pid, signal.SIGTERM)
                        s.escalated = 1
            except Exception:
                traceback.print_exc()
        if ended:
            print(f"soak_ui: runs/{ended[0]} ended, exit code {ended[1]}", flush=True)


def adopt_running_soak():
    """At startup: watch a soak an earlier server started, and close the records of soaks
    that ended while no server was watching."""
    global ACTIVE
    try:
        names = sorted(os.listdir(RUNS), reverse=True)
    except OSError:
        return
    for name in names:
        path = os.path.join(RUNS, name)
        meta = read_meta(path)
        if not meta or meta.get("finished") is not None:
            continue
        pid = meta.get("pid")
        if ACTIVE is None and isinstance(pid, int) and soak_alive(pid, name):
            ACTIVE = Soak(name, pid, meta)
            print(f"soak_ui: watching the soak already running in runs/{name} (pid {pid})", flush=True)
        else:
            log = os.path.join(path, CONSOLE)
            meta["finished"] = round(os.path.getmtime(log) if os.path.exists(log) else time.time(), 1)
            meta["exit_code"] = code_from_console(path)
            write_meta(path, meta)


# ---------------------------------------------------------------- status & runs
def busy_clock(prev, row):
    """(the lowest clock of a busy core, % of its maximum; how many cores were busy), by analyze.py's
    rule: a row's core:cpuN load covers the second before it and its freq:cpuN clock is read at the
    row, so a core at least BUSY_PCT busy in prev and in row had work when prev's clock was read.
    Idle cores slow down to save power, so their clocks say nothing about throttling.
    (None, 0) when no core was busy in both rows; (None, None) without two rows, or for a logger
    from before 2026-11-30, which recorded only the average clock."""
    cores = [k[5:] for k in (row or {}) if k.startswith("freq:") and f"core:{k[5:]}" in row]
    if not prev or not cores:
        return None, None
    busy = [c for c in cores if num(prev.get(f"core:{c}")) >= BUSY_PCT and num(row.get(f"core:{c}")) >= BUSY_PCT]
    clocks = [v for v in (num(prev.get(f"freq:{c}")) for c in busy) if not math.isnan(v)]
    return (min(clocks) if clocks else None), len(busy)


def latest_values(row, path, prev=None):
    """The newest reading for the live view; prev, the row before it, gives the busy cores' clock."""
    if not row:
        return None
    busy, n_busy = busy_clock(prev, row)
    board = None
    tail = tail_lines(os.path.join(path, "tegrastats.log"), 1)
    if tail:
        rails = {k: int(v) / 1000 for k, v in RAIL.findall(tail[-1])}
        board = rails.get("VIN", rails.get("VDD_IN"))
    return {
        "t": num(row.get("t")), "phase": row.get("phase"),
        "cpu_pct": rnd(num(row.get("cpu_pct")), 0), "cpu_min_core_pct": rnd(num(row.get("cpu_min_core_pct")), 0),
        "gpu_pct": rnd(num(row.get("gpu_util_pct")), 0), "temp_c": rnd(num(row.get("temp_max_c"))),
        "mem_free_gib": rnd(num(row.get("mem_avail_mib")) / 1024), "cpu_freq_pct": rnd(num(row.get("cpu_freq_pct")), 0),
        "cpu_busy_clock_pct": rnd(busy, 0), "cpu_busy_cores": n_busy,
        "power_w": rnd(board, 0) if board is not None else None,
        "zones": {k[5:]: rnd(num(v)) for k, v in row.items() if k.startswith("zone:")},
    }


def live(s):
    path = s.path
    rows = last_rows(os.path.join(path, "system.csv"), 2)
    prev, last = ([None] * 2 + rows)[-2:]
    return {
        "run": s.name, "pid": s.pid, "command": s.meta.get("command", ""), "blocks": s.meta.get("blocks", []),
        "started": s.meta.get("started"), "reserve_gb": s.meta.get("reserve_gb"),
        "phase": read_text(os.path.join(path, "phase.txt")).strip() or "none",
        "phases": [[num(r["t"]), r["phase"]] for r in read_csv(os.path.join(path, "phases.csv"))],
        "stopping": s.stop_requested is not None, "latest": latest_values(last, path, prev),
        "console": tail_lines(os.path.join(path, CONSOLE), 200),
        "oom_kills": sum(e.get("count", 0) for e in s.meta.get("oom_kills", [])),
    }


def status():
    with LOCK:
        s, last = ACTIVE, LAST
        active = live(s) if s else None
    return {"time": time.time(), "active": active, "last": last,
            "busy": other_loads(exclude=s.pid if s else None), "oom_kill_count": oom_kill_count()}


def info():
    d = soak_defaults()
    return {
        "host": socket.gethostname(), "cpus": os.cpu_count(), "mem_total_gib": mem_total_gib(),
        "phases": [{"name": n, "secs": d[var], "minutes": minutes_text(secs_hundredths(d[var])), "about": about,
                    "about_off": SENSOR_TEST_OFF.get(n), "about_cores": CPU_CORES_ABOUT if n == "cpu" else None}
                   for n, var, about in PHASES],
        "minutes_range": [float(MIN_MINUTES), float(MAX_MINUTES)],
        "cpu_cores_range": [MIN_CPU_CORES, cpu_total()],
        "defaults": {"reserve_gb": d["RESERVE_GB"], "gpu_mem_gb": d["GPU_MEM_GB"], "gpu_size": d["GPU_SIZE"],
                     "cpu_cores": cpu_total()},
        "soc_temp": SOC_TEMP,
    }


def run_phases(path, files):
    """The phases a run folder holds, in order."""
    seen = []
    if "phases.csv" in files:
        for r in read_csv(os.path.join(path, "phases.csv")):
            if r["phase"] != "starting" and r["phase"] not in seen:
                seen.append(r["phase"])
        return seen
    system = os.path.join(path, "system.csv")
    sig = file_sig(system)
    cached = LISTED.get(path)
    if cached and cached[0] == sig:
        return cached[1]
    for r in read_csv(system):
        p = r.get("phase") or "none"
        if p not in ("none", "starting") and p not in seen:
            seen.append(p)
    LISTED[path] = (sig, seen)
    return seen


def verdict_of(name, path, meta):
    if meta.get("finished") is not None:
        code = meta.get("exit_code")
        if code == 130:
            return "STOPPED"
        if code in (0, 1, 3):
            return {0: "PASS", 1: "FAIL", 3: "INCOMPLETE"}[code]
    cached = VERDICTS.get(name)
    if cached and cached[0] == file_sig(os.path.join(path, "system.csv")):
        return cached[1]
    return None


def list_runs():
    with LOCK:
        active = ACTIVE.name if ACTIVE else None
    try:
        names = os.listdir(RUNS)
    except OSError:
        return []
    out = []
    for name in names:
        path = os.path.join(RUNS, name)
        if name.startswith(".") or not os.path.isdir(path):
            continue
        try:
            files = os.listdir(path)
        except OSError:
            continue
        first, last = edge_rows(os.path.join(path, "system.csv"))
        start = num(first["t"]) if first else math.nan
        end = num(last["t"]) if last else math.nan
        meta = read_meta(path) or {}
        if math.isnan(start):
            start = meta.get("started") or os.path.getmtime(path)
        out.append({
            "name": name, "start": round(start), "secs": rnd(end - start, 0),
            "kind": "soak" if "phases.csv" in files or meta else "single",
            "phases": run_phases(path, files), "verdict": verdict_of(name, path, meta),
            "active": name == active, "has_system": "system.csv" in files,
        })
    out.sort(key=lambda r: r["start"], reverse=True)
    return out


# --------------------------------------------------------------------- results
def parse_analyze(text):
    """analyze.py's tables and checks, from the text it prints."""
    lines = text.splitlines()
    tables, checks, result, note = [], [], None, None
    i = 0
    while i < len(lines):
        line = lines[i]
        if (i + 2 < len(lines) and line.strip() and not line[0].isspace()
                and re.fullmatch(r"-+( {2}-+)*", lines[i + 2].rstrip())):
            starts = [m.start() for m in re.finditer(r"-+", lines[i + 2])]

            def cells(row):
                return [row[a:b].strip() for a, b in zip(starts, starts[1:] + [None])]

            rows, j = [], i + 3
            while j < len(lines) and lines[j].strip():
                rows.append(cells(lines[j]))
                j += 1
            tables.append({"title": line.strip(), "header": cells(lines[i + 1]), "rows": rows})
            i = j
            continue
        m = re.match(r"\s+\[(PASS|FAIL|MISSING|WARN|SKIP)\] (.*)$", line)
        if m:
            name, _, detail = m.group(2).partition(": ")
            checks.append({"level": m.group(1), "name": name, "detail": detail})
        elif line.startswith("RESULT: "):
            result = line[len("RESULT: "):].strip()
        elif result is not None and line.strip():
            note = line.strip()
        i += 1
    return {"tables": tables, "checks": checks, "result": result, "note": note}


def segments(rows):
    """[[start, end, phase]] for each stretch of system.csv rows with the same phase."""
    out = []
    for r in rows:
        t, p = num(r["t"]), r.get("phase") or "none"
        if out and out[-1][2] == p:
            out[-1][1] = t + 1
        else:
            if out:
                out[-1][1] = t
            out.append([t, t + 1, p])
    return [[round(a, 1), round(b, 1), p] for a, b, p in out]


def phase_at(segs, starts, t):
    i = bisect.bisect_right(starts, t) - 1
    if i < 0:
        return None
    _, end, p = segs[i]
    return p if t < end + 1 else None


def logger_gaps(rows, limit=3.0):
    """Stretches longer than `limit` seconds with no system.csv row: the logger could not run."""
    gaps = []
    for a, b in zip(rows, rows[1:]):
        ta, tb = num(a["t"]), num(b["t"])
        if tb - ta > limit:
            gaps.append({"t": round(ta, 1), "secs": round(tb - ta, 1), "phase": b.get("phase") or "none"})
    return gaps


def temperatures(name, rows):
    """HOW-TO.md 7.3's temperature summary: for each phase and zone the first reading, the peak,
    and how much the peak rose over the last minute (the hottest of the last 12 readings minus
    the hottest of 12 readings a minute before)."""
    command = TEMP_SNIPPET.replace("runs/<run>", shlex.quote(f"runs/{name}"))
    if not rows:
        return {"command": command, "text": "no system.csv in this run", "phases": []}
    zones = [k for k in rows[0] if k.startswith("zone:")]
    by = OrderedDict()
    for r in rows:
        by.setdefault(r["phase"], []).append(r)
    lines, phases = [], []
    for phase, rs in by.items():
        if phase in ("none", "starting"):
            continue
        lines.append(f"{phase} ({len(rs)} s)")
        found = []
        for z in zones:
            v = [x for x in (num(r[z]) for r in rs) if not math.isnan(x)]
            if not v:
                continue
            rise = max(v[-12:]) - max(v[-72:-60]) if len(v) >= 72 else None
            shown = f"{rise:+5.1f}" if rise is not None else "    -"
            lines.append(f"  {z[5:]:15s} start {v[0]:5.1f}  peak {max(v):5.1f}  rise in the last minute {shown}")
            found.append({"zone": z[5:], "start": round(v[0], 1), "peak": round(max(v), 1), "rise": rnd(rise)})
        phases.append({"phase": phase, "secs": len(rs), "zones": found})
    return {"command": command, "text": "\n".join(lines), "phases": phases}


def tegra_samples(text, rows):
    """[time, {rail: watts}] for each tegrastats line, on system.csv's clock (time None if unknown)."""
    samples = []
    for line in text.splitlines():
        m = TEGRA_TIME.match(line)
        t = (calendar.timegm((int(m[3]), int(m[1]), int(m[2]), int(m[4]), int(m[5]), int(m[6]), 0, 0, 0))
             if m else None)
        samples.append([t, {k: int(v) / 1000 for k, v in RAIL.findall(line)}])
    first = next((s[0] for s in samples if s[0] is not None), None)
    if first is not None and rows:
        # tegrastats prints the local time of wherever it ran; both logs start together
        offset = round((num(rows[0]["t"]) - first) / 900) * 900
        for s in samples:
            if s[0] is not None:
                s[0] += offset
    return samples


def board_rail(rails):
    return "VIN" if "VIN" in rails else "VDD_IN" if "VDD_IN" in rails else None


def board_power(name, path, rows):
    """HOW-TO.md 7.3's board-power line (the VIN rail from tegrastats.log), and the same by phase."""
    command = POWER_SNIPPET.replace("runs/<run>", shlex.quote(f"runs/{name}"))
    log = os.path.join(path, "tegrastats.log")
    if not os.path.exists(log):
        return {"command": command, "text": "no tegrastats.log in this run", "rail": None, "rails": [], "phases": []}
    text = read_text(log)
    vin = [int(v) for v in VIN.findall(text)]
    line = (f"board power: mean {sum(vin) / len(vin) / 1000:.1f} W, max {max(vin) / 1000:.1f} W "
            f"over {len(vin)} samples" if vin else "no VIN readings in tegrastats.log")
    samples = tegra_samples(text, rows)
    rails = []
    for _, r in samples:
        rails += [k for k in r if k not in rails]
    board = board_rail(rails)
    if board:
        rails.remove(board)
        rails.insert(0, board)
    segs = segments(rows)
    starts = [s[0] for s in segs]
    per = OrderedDict((s[2], {k: [] for k in rails}) for s in segs)
    for t, r in samples:
        p = phase_at(segs, starts, t) if t is not None else None
        if p is not None:
            for k, w in r.items():
                per[p][k].append(w)
    hide = {"none", "starting"} if len(per) > 1 else set()
    phases = []
    for p, vals in per.items():
        if p in hide:
            continue
        b = vals.get(board, []) if board else []
        phases.append({"phase": p, "samples": len(b), "board_mean": rnd(vmean(b)), "board_max": rnd(vmax(b)),
                       "rails": {k: rnd(vmean(vals[k])) for k in rails}})
    return {"command": command, "text": line, "rail": board, "rails": rails, "phases": phases}


def run_files(path):
    out = []
    for f in sorted(os.listdir(path)):
        full = os.path.join(path, f)
        if os.path.isfile(full) and not f.endswith(".tmp"):
            out.append({"name": f, "bytes": os.path.getsize(full)})
    return out


def report(name):
    path = run_path(name)
    meta = read_meta(path)
    cmd = ["python3", "analyze.py", f"runs/{name}"]
    reserve = num((meta or {}).get("reserve_gb"))
    if math.isnan(reserve):
        reserve = ANALYZE_RESERVE
    elif reserve != ANALYZE_RESERVE:
        cmd += ["--reserve-gb", f"{reserve:g}"]       # what run_soak.sh passed to analyze.py
    sig = file_sig(os.path.join(path, "system.csv"))
    try:
        p = subprocess.run(cmd, cwd=HERE, capture_output=True, text=True, timeout=120)
        text, code = (p.stdout + p.stderr).rstrip("\n"), p.returncode
    except subprocess.TimeoutExpired:
        text, code = "analyze.py did not finish within 120 s.", None
    parsed = parse_analyze(text)
    verdict = {0: "PASS", 1: "FAIL", 3: "INCOMPLETE"}.get(code) if parsed["result"] else None
    if verdict and sig:
        VERDICTS[name] = (sig, verdict)
    rows = read_csv(os.path.join(path, "system.csv"))
    with LOCK:
        active = ACTIVE is not None and ACTIVE.name == name
    return {
        "run": name, "active": active, "meta": meta,
        "analyze": dict(parsed, command=shlex.join(cmd), text=text, exit_code=code, verdict=verdict),
        "temperatures": temperatures(name, rows), "power": board_power(name, path, rows),
        "gaps": logger_gaps(rows), "files": run_files(path),
        "start": num(rows[0]["t"]) if rows else None, "end": num(rows[-1]["t"]) if rows else None,
        "phases": run_phases(path, os.listdir(path)), "soc_temp": SOC_TEMP, "reserve_gb": reserve,
    }


def timeline(name, points=720):
    """system.csv (and the board rail from tegrastats.log) cut down to about `points` points: the
    hottest reading, the lowest free RAM and the average of the rest over each stretch."""
    path = run_path(name)
    rows = read_csv(os.path.join(path, "system.csv"))
    out = {"run": name, "t": [], "temp": [], "cpu": [], "gpu": [], "mem": [], "power": [], "zones": {},
           "segments": segments(rows), "step": 1,
           "gaps": [[g["t"], round(g["t"] + g["secs"], 1)] for g in logger_gaps(rows)]}
    if not rows:
        return out
    zones = [k for k in rows[0] if k.startswith("zone:")]
    for z in zones:
        out["zones"][z[5:]] = []
    samples = tegra_samples(read_text(os.path.join(path, "tegrastats.log")), rows)
    board = board_rail({k for _, r in samples for k in r})
    watts = sorted((t, r[board]) for t, r in samples if t is not None and board in r) if board else []
    wt = [t for t, _ in watts]

    def power_at(t):
        i = bisect.bisect_left(wt, t)
        near = [j for j in (i - 1, i) if 0 <= j < len(wt)]
        if not near:
            return math.nan
        j = min(near, key=lambda j: abs(wt[j] - t))
        return watts[j][1] if abs(wt[j] - t) <= 1.5 else math.nan

    t_first = num(rows[0]["t"])
    step = max(1, math.ceil((num(rows[-1]["t"]) - t_first + 1) / points))
    out["step"] = step
    buckets = OrderedDict()
    for r in rows:
        buckets.setdefault(int((num(r["t"]) - t_first) // step), []).append(r)
    last_t = None
    for chunk in buckets.values():
        t = num(chunk[0]["t"])
        if last_t is not None and t - last_t > max(3.0, step) + 0.5:
            out["t"].append(round(last_t + 1, 1))     # the logger stalled: break the lines here
            for k in ("temp", "cpu", "gpu", "mem", "power"):
                out[k].append(None)
            for z in out["zones"].values():
                z.append(None)
        last_t = num(chunk[-1]["t"])
        out["t"].append(round(t, 1))
        out["temp"].append(rnd(vmax(num(r["temp_max_c"]) for r in chunk)))
        out["cpu"].append(rnd(vmean(num(r["cpu_pct"]) for r in chunk)))
        out["gpu"].append(rnd(vmean(num(r["gpu_util_pct"]) for r in chunk)))
        out["mem"].append(rnd(vmin(num(r["mem_avail_mib"]) for r in chunk) / 1024, 2))
        out["power"].append(rnd(vmean(power_at(num(r["t"])) for r in chunk)) if watts else None)
        for z in zones:
            out["zones"][z[5:]].append(rnd(vmax(num(r[z]) for r in chunk)))
    return out


# ------------------------------------------------------------------------- HTTP
CSP = ("default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data:; "
       "connect-src 'self'; base-uri 'none'; form-action 'none'; frame-ancestors 'none'")


def tidy(obj):
    """JSON has no NaN: send None instead."""
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, dict):
        return {k: tidy(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [tidy(v) for v in obj]
    return obj


def safe_filename(text):
    return re.sub(r"[^A-Za-z0-9._-]", "_", text)


class Handler(BaseHTTPRequestHandler):
    server_version = "soak_ui"

    def log_message(self, fmt, *args):
        pass        # the page asks for the status every 2 s; errors are printed by the handlers

    def common_headers(self):
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")

    def send(self, code, body, ctype, headers=()):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.common_headers()
        for k, v in headers:
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def send_json(self, obj, code=200):
        self.send(code, json.dumps(tidy(obj), allow_nan=False).encode(), "application/json")

    def host_ok(self):
        """Served on localhost only, answer only to localhost names (no DNS-rebinding tricks)."""
        if self.server.open_to_all:
            return True
        host = (self.headers.get("Host") or "").strip().lower()
        host = host[1:host.index("]")] if host.startswith("[") and "]" in host else host.split(":")[0]
        return host in LOOPBACK

    def do_GET(self):
        if not self.host_ok():
            return self.send_json({"error": "This server answers to localhost only (see --host)."}, 403)
        url = urlparse(self.path)
        q = {k: v[-1] for k, v in parse_qs(url.query).items()}
        try:
            if url.path in PAGES:
                body = read_text(PAGES[url.path], None)
                if body is None:
                    return self.send_json({"error": f"{os.path.basename(PAGES[url.path])} is missing"}, 500)
                return self.send(200, body.encode(), "text/html; charset=utf-8",
                                 [("Content-Security-Policy", CSP), ("X-Frame-Options", "DENY")])
            routes = {"/api/info": info, "/api/status": status, "/api/runs": lambda: {"runs": list_runs()},
                      "/api/report": lambda: report(q.get("run", "")),
                      "/api/timeline": lambda: timeline(q.get("run", ""))}
            if url.path in routes:
                return self.send_json(routes[url.path]())
            if url.path == "/api/file":
                return self.send_run_file(q)
            if url.path == "/api/archive":
                return self.send_archive(q)
            return self.send_json({"error": "not found"}, 404)
        except FileNotFoundError:
            return self.send_json({"error": "No such run or file."}, 404)
        except ValueError as e:
            return self.send_json({"error": str(e)}, 400)
        except Exception as e:
            traceback.print_exc()
            return self.send_json({"error": f"{type(e).__name__}: {e}"}, 500)

    def do_POST(self):
        if not self.host_ok():
            return self.send_json({"error": "This server answers to localhost only (see --host)."}, 403)
        # A JSON body cannot be sent cross-site without the browser asking first (CORS), and
        # this server never says yes; the Origin check covers the rest.
        if self.headers.get("Content-Type", "").split(";")[0].strip().lower() != "application/json":
            return self.send_json({"error": "Expected application/json."}, 415)
        origin = self.headers.get("Origin")
        if origin is not None and urlparse(origin).netloc != self.headers.get("Host"):
            return self.send_json({"error": "Cross-site request refused."}, 403)
        try:
            length = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(min(length, 65536)) or b"{}") if length else {}
            if not isinstance(body, dict):
                raise ValueError("Expected a JSON object.")
            path = urlparse(self.path).path
            if path == "/api/plan":
                return self.send_json(preview(body))
            if path == "/api/start":
                return self.send_json(start_soak(body))
            if path == "/api/stop":
                return self.send_json(stop_soak())
            return self.send_json({"error": "not found"}, 404)
        except Refused as e:
            return self.send_json({"error": str(e)}, 409)
        except ValueError as e:
            return self.send_json({"error": str(e)}, 400)
        except Exception as e:
            traceback.print_exc()
            return self.send_json({"error": f"{type(e).__name__}: {e}"}, 500)

    def send_run_file(self, q):
        run = q.get("run", "")
        path = run_path(run)
        name = q.get("name", "")
        if not name or "/" in name or "\\" in name or "\0" in name or name.startswith("."):
            raise FileNotFoundError(name)
        full = os.path.join(path, name)
        if not os.path.isfile(full):
            raise FileNotFoundError(name)
        download = bool(q.get("download"))
        ext = os.path.splitext(name)[1].lower()
        ctype = {".csv": "text/csv", ".json": "application/json"}.get(ext, "text/plain") if download else "text/plain"
        size = os.path.getsize(full)        # a file still being written is sent as it is now
        self.send_response(200)
        self.send_header("Content-Type", f"{ctype}; charset=utf-8")
        self.send_header("Content-Length", str(size))
        self.send_header("Content-Disposition",
                         f'attachment; filename="{safe_filename(run + "_" + name)}"' if download else "inline")
        self.common_headers()
        self.end_headers()
        with open(full, "rb") as f:
            left = size
            while left > 0:
                block = f.read(min(65536, left))
                if not block:
                    break
                self.wfile.write(block)
                left -= len(block)

    def send_archive(self, q):
        run = q.get("run", "")
        path = run_path(run)
        buf = io.BytesIO()
        with tarfile.open(fileobj=buf, mode="w:gz") as tar:
            tar.add(path, arcname=run)
        self.send(200, buf.getvalue(), "application/gzip",
                  [("Content-Disposition", f'attachment; filename="{safe_filename(run)}.tar.gz"')])


class Server(ThreadingHTTPServer):
    daemon_threads = True
    open_to_all = False

    def handle_error(self, request, client_address):
        if isinstance(sys.exc_info()[1], (ConnectionError, TimeoutError)):
            return      # the browser went away mid-answer
        super().handle_error(request, client_address)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1",
                    help="address to listen on (default 127.0.0.1: this computer only; 0.0.0.0: everyone)")
    ap.add_argument("--port", type=int, default=8080, help="port (default 8080)")
    args = ap.parse_args()

    for f in (SOAK, os.path.join(HERE, "analyze.py"), PAGE):
        if not os.path.exists(f):
            sys.exit(f"{os.path.basename(f)} is missing: it has to be next to {os.path.basename(__file__)}")
    os.makedirs(RUNS, exist_ok=True)
    adopt_running_soak()
    threading.Thread(target=watch, daemon=True).start()
    try:
        httpd = Server((args.host, args.port), Handler)
    except OSError as e:
        sys.exit(f"Cannot listen on {args.host}:{args.port}: {e.strerror}. Is something else using "
                 f"the port? Pick another with --port.")
    httpd.open_to_all = args.host not in LOOPBACK
    where = socket.gethostname() if httpd.open_to_all else "localhost"
    print(f"soak_ui: open http://{where}:{args.port}/ or http://{where}:{args.port}/pro  "
          f"(Ctrl+C stops this page, not a soak)", flush=True)
    if httpd.open_to_all:
        print(f"soak_ui: listening on {args.host}: anyone who can reach port {args.port} can start a soak.",
              flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
        with LOCK:
            s = ACTIVE
        if s:
            print(f"\nsoak_ui: the soak in runs/{s.name} keeps running (pid {s.pid}). Start soak_ui.py "
                  f"again to watch it, or stop it with: kill -INT {s.pid}", flush=True)


if __name__ == "__main__":
    main()
