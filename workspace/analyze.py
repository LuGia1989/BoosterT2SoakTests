#!/usr/bin/env python3
"""Summarize a Booster T2 stress-test run folder and print the checks.

    python3 analyze.py runs/20261110_140000

Reads system.csv, loop.csv, motors.csv, sensors.csv, gpu_burn.csv, phases.csv,
status.csv, cpu_cores.txt, sensor_test.txt and soak_ui.json (whichever exist).
Uses only the Python standard library.

With the console page's "T2 All tests" switch off (run_soak.sh --no-sensors), the
robot is not expected, so robot telemetry is not checked.

Result and exit code:
  PASS        0   every check passed
  FAIL        1   the robot or its computer misbehaved under load
  INCOMPLETE  3   nothing failed, but part of the test did not run or did not
                  reach its load, so the run proves less than it should
"""
import argparse
import csv
import json
import math
import os
import re
import sys
from collections import OrderedDict, defaultdict

try:
    import t2_config as C
    EFFORT = dict(zip(C.JOINT_NAMES, C.EFFORT_LIMIT))
except Exception:
    EFFORT = {}

IDLE_PHASES = ("baseline", "cooldown", "starting", "none")


def load(folder, name):
    path = os.path.join(folder, name)
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def cpu_cores(folder):
    """(cores the cpu phase loaded, cores in all), from the "4 of 14" run_soak.sh writes to
    cpu_cores.txt; (None, None) for a run without it, which loaded every core."""
    try:
        with open(os.path.join(folder, "cpu_cores.txt")) as f:
            text = f.read()
    except OSError:
        return None, None
    m = re.fullmatch(r"\s*(\d+) of (\d+)\s*", text)
    return (int(m.group(1)), int(m.group(2))) if m and 0 < int(m.group(1)) <= int(m.group(2)) else (None, None)


def sensor_test_off(folder):
    """Whether the console page's "T2 All tests" switch was off for the run. The page keeps the
    switch in soak_ui.json for every run it starts; run_soak.sh --no-sensors, the same from the
    command line, writes "off" to sensor_test.txt."""
    try:
        with open(os.path.join(folder, "sensor_test.txt")) as f:
            if f.read().strip() == "off":
                return True
    except OSError:
        pass
    try:
        with open(os.path.join(folder, "soak_ui.json")) as f:
            return json.load(f).get("sensor_test") is False
    except (OSError, ValueError, AttributeError):
        return False


def num(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return math.nan


def clean(values):
    return [v for v in values if not math.isnan(v)]


def mean(values):
    values = clean(values)
    return sum(values) / len(values) if values else math.nan


def vmax(values):
    values = clean(values)
    return max(values) if values else math.nan


def vmin(values):
    values = clean(values)
    return min(values) if values else math.nan


def by_phase(rows):
    out = OrderedDict()
    for row in rows:
        out.setdefault(row.get("phase", "none"), []).append(row)
    return out


def steady(rows):
    """Drop the first seconds of a phase, while the load is still ramping up."""
    return rows[5:] if len(rows) > 30 else rows[2:] if len(rows) > 10 else rows


BUSY_PCT = 90   # a core this busy asks for its full clock (the schedutil governor asks for 1.25 x the load)


def core_clock_columns(rows):
    """The cores with both a load (core:cpuN) and a clock (freq:cpuN) column. The logger has
    recorded each core's clock since 2026-11-30; older runs have only the average (cpu_freq_pct)."""
    first = rows[0] if rows else {}
    return [k[5:] for k in first if k.startswith("freq:") and f"core:{k[5:]}" in first]


def busy_clocks(rows, cores):
    """For each row but the last, the lowest clock (% of maximum) of a core that was busy, NaN if none.

    A row's core:cpuN load covers the second before the row, and its freq:cpuN clock is read at the
    row. A core counts as busy when it was at least BUSY_PCT busy in the row and in the next one, so it
    had work when its clock was read. Idle cores slow down to save power, and on Thor every two cores
    share one clock, so only the clocks of busy cores show throttling."""
    return [vmin(num(r[f"freq:{c}"]) for c in cores
                 if num(r[f"core:{c}"]) >= BUSY_PCT and num(nxt[f"core:{c}"]) >= BUSY_PCT)
            for r, nxt in zip(rows, rows[1:])]


def clock_min(rows):
    """A phase's lowest CPU clock, % of maximum, after its first seconds (steady): that of a busy
    core when each core's clock was logged, otherwise the lowest average over every core."""
    rows = steady(rows)
    cores = core_clock_columns(rows)
    if cores:
        return vmin(busy_clocks(rows, cores))
    return vmin(num(r["cpu_freq_pct"]) for r in rows)


def fmt(value, spec=".0f", unit=""):
    return "-" if isinstance(value, float) and math.isnan(value) else f"{value:{spec}}{unit}"


def table(headers, rows):
    widths = [max(len(str(h)), *(len(str(r[i])) for r in rows)) if rows else len(str(h))
              for i, h in enumerate(headers)]
    print("  ".join(str(h).ljust(w) for h, w in zip(headers, widths)))
    print("  ".join("-" * w for w in widths))
    for r in rows:
        print("  ".join(str(c).ljust(w) for c, w in zip(r, widths)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder")
    ap.add_argument("--motor-temp", type=float, default=70.0, help="motor temperature limit, deg C")
    ap.add_argument("--soc-temp", type=float, default=95.0, help="computer temperature limit, deg C")
    ap.add_argument("--max-gap-ms", type=float, default=20.0, help="longest allowed gap between /low_state messages")
    ap.add_argument("--rate-floor", type=float, default=0.95,
                    help="loaded /low_state rate must stay above this share of baseline")
    ap.add_argument("--sensor-floor", type=float, default=0.90,
                    help="loaded sensor rate must stay above this share of the sensors phase")
    ap.add_argument("--sensor-gap-ms", type=float, default=500.0,
                    help="longest allowed gap between messages on a sensor topic, "
                         "or 3 message intervals if that is longer")
    ap.add_argument("--reserve-gb", type=float, default=4.0, help="memory reserve used in the run")
    args = ap.parse_args()

    system = load(args.folder, "system.csv")
    loop = load(args.folder, "loop.csv")
    motors = load(args.folder, "motors.csv")
    sensors = load(args.folder, "sensors.csv")
    burn = load(args.folder, "gpu_burn.csv")
    planned = [r["phase"] for r in load(args.folder, "phases.csv")]
    status = load(args.folder, "status.csv")
    if not system:
        sys.exit(f"no system.csv in {args.folder}")

    checks = []  # (level, name, detail)

    def check(name, ok, detail, level="FAIL"):
        """ok: True = PASS, None = SKIP, False = `level` (FAIL, MISSING or WARN)."""
        checks.append(("PASS" if ok else "SKIP" if ok is None else level, name, detail))

    # ---------------------------------------------------------- the computer
    sys_ph = by_phase(system)
    # Rows logged with no phase label are hidden unless they are all there is.
    hide = {"none", "starting"} if len(sys_ph) > 1 else set()
    print(f"Run folder: {args.folder}\n")
    print("COMPUTER")
    rows = []
    for phase, rs in sys_ph.items():
        if phase in hide:
            continue
        rows.append([
            phase, len(rs),
            fmt(mean(num(r["cpu_pct"]) for r in rs), ".0f", "%"),
            fmt(mean(num(r["cpu_min_core_pct"]) for r in rs), ".0f", "%"),
            fmt(vmax(num(r["mem_used_mib"]) for r in rs) / 1024, ".1f"),
            fmt(vmin(num(r["mem_avail_mib"]) for r in rs) / 1024, ".1f"),
            fmt(mean(num(r["gpu_util_pct"]) for r in rs), ".0f", "%"),
            fmt(vmax(num(r["temp_max_c"]) for r in rs), ".0f"),
            fmt(clock_min(rs), ".0f", "%"),
        ])
    table(["phase", "secs", "CPU avg", "idlest core", "RAM used GiB (peak)", "RAM free GiB (min)",
           "GPU avg", "temp max C", "CPU freq min"], rows)

    # Did every planned phase run, and did every load start and finish cleanly?
    for phase in planned:
        if phase not in sys_ph and phase != "starting":
            check(f"Phase '{phase}' ran", False, "no data was logged for it", "MISSING")
    for row in status:
        what = f"{row.get('load', '?')} in phase '{row.get('phase', '?')}'"
        if row.get("result") == "off":         # left out on purpose: run_soak.sh --no-sensors
            check(f"Load ran: {what}", None, row.get("detail", "left out"))
        elif row.get("result") == "skipped":
            check(f"Load ran: {what}", False, row.get("detail", "skipped"), "MISSING")
        elif row.get("result") != "ok":
            check(f"Load ran: {what}", False, f"exit code {row.get('detail', '?')}", "FAIL")

    # Did each load actually load the machine? If not, the run proves nothing about it.
    for phase in ("cpu", "combined"):
        if phase in sys_ph:
            v = mean(num(r["cpu_pct"]) for r in steady(sys_ph[phase]))
            n, total = cpu_cores(args.folder) if phase == "cpu" else (None, None)
            if n and n < total:     # run_soak.sh --cpu-cores: n busy cores make n/total of the CPU
                target = 95 * n / total
                check(f"CPU loaded in the cpu phase ({n} of {total} cores)", v >= target,
                      f"average {v:.0f}% (target {target:.0f}%, 95% of {n} cores)", "MISSING")
            else:
                check(f"CPU fully loaded in the {phase} phase", v >= 95, f"average {v:.0f}% (target 95%)", "MISSING")
    if "cpu" in sys_ph:
        n, total = cpu_cores(args.folder)
        per_core = bool(core_clock_columns(system))
        if not per_core and n and n < total:
            # Only the average clock of every core was logged, and idle cores slow down to save power.
            check("CPU not throttled in the cpu phase", None,
                  f"not checked: {n} of {total} cores were loaded, and this run logged only the average "
                  "clock of all the cores, which the idle ones pull down")
        else:
            f = clock_min(sys_ph["cpu"])
            check("CPU not throttled in the cpu phase", None if math.isnan(f) else f >= 90,
                  f"lowest clock{' of a busy core' if per_core else ''} {fmt(f, '.0f', '%')} of maximum", "WARN")
    for phase in ("memory", "combined"):
        if phase in sys_ph:
            v = vmin(num(r["mem_avail_mib"]) for r in sys_ph[phase]) / 1024
            check(f"Memory filled in the {phase} phase", v <= 1.5 * args.reserve_gb,
                  f"free RAM fell to {v:.1f} GiB (reserve {args.reserve_gb:.0f} GiB)", "MISSING")
            check(f"Memory reserve kept in the {phase} phase", v >= 0.5 * args.reserve_gb,
                  f"free RAM fell to {v:.1f} GiB, the reserve is {args.reserve_gb:.0f} GiB", level="WARN")
    for phase in ("gpu", "combined"):
        if phase in sys_ph:
            v = mean(num(r["gpu_util_pct"]) for r in steady(sys_ph[phase]))
            ran = any(r["phase"] == phase for r in burn)
            if not ran:
                check(f"GPU loaded in the {phase} phase", False, "gpu_burn.py logged nothing for it", "MISSING")
            elif math.isnan(v):
                check(f"GPU loaded in the {phase} phase", False,
                      "gpu_burn.py ran, but no GPU utilization reading was available", "WARN")
            else:
                check(f"GPU loaded in the {phase} phase", v >= 90, f"average {v:.0f}% (target 90%)", "MISSING")
    t_all = vmax(num(r["temp_max_c"]) for r in system)
    check("Computer temperature", None if math.isnan(t_all) else t_all < args.soc_temp,
          f"peak {fmt(t_all, '.0f')} C (limit {args.soc_temp:.0f} C)")
    swap = clean(num(r["swap_used_mib"]) for r in system)
    if swap:
        growth = max(swap) - swap[0]
        check("No swapping", growth < 256, f"swap grew by {growth:.0f} MiB", "WARN")

    # --------------------------------------------------------- control loop
    # With "T2 All tests" off the robot is not expected: its telemetry is not checked, and the
    # control loop is checked only if /low_state came all the same.
    t2_off = sensor_test_off(args.folder)
    all_hz = mean(num(r["low_state_hz"]) for r in loop)
    if t2_off:
        check("Robot telemetry recorded", None, "not checked: T2 All tests was off")
    elif not loop:
        check("Robot telemetry recorded", False,
              "no loop.csv: the logger ran without ROS 2, so nothing is known about the robot", "MISSING")
    else:
        check("Robot telemetry recorded", all_hz > 0, f"/low_state averaged {fmt(all_hz, '.1f')} Hz over the run")
    if loop and (all_hz > 0 or not t2_off):
        print("\nCONTROL LOOP (/low_state)")
        loop_ph = by_phase(loop)
        shown = [(p, rs) for p, rs in loop_ph.items() if p not in hide]
        table(["phase", "Hz avg", "Hz min (1 s)", "longest gap ms", "motor bus Hz min", "motor temp max C"],
              [[p, fmt(mean(num(r["low_state_hz"]) for r in rs), ".1f"),
                fmt(vmin(num(r["low_state_hz"]) for r in rs), ".1f"),
                fmt(vmax(num(r["max_gap_ms"]) for r in rs), ".1f"),
                fmt(vmin(num(r["motor_bus_hz_min"]) for r in rs), ".0f"),
                fmt(vmax(num(r["motor_temp_max_c"]) for r in rs), ".0f")] for p, rs in shown])

        base = loop_ph.get("baseline")
        loaded = [(p, rs) for p, rs in loop_ph.items() if p not in IDLE_PHASES]
        if base and loaded:
            base_hz = mean(num(r["low_state_hz"]) for r in base)
            worst_p, worst = min(((p, mean(num(r["low_state_hz"]) for r in rs)) for p, rs in loaded),
                                 key=lambda x: x[1])
            check("Control loop rate held under load", base_hz > 0 and worst >= args.rate_floor * base_hz,
                  f"lowest phase average {worst:.1f} Hz in '{worst_p}' vs {base_hz:.1f} Hz at baseline")
            base_bus = vmin(num(r["motor_bus_hz_min"]) for r in base)
            bus_p, bus = min(((p, vmin(num(r["motor_bus_hz_min"]) for r in rs)) for p, rs in loaded),
                             key=lambda x: x[1] if not math.isnan(x[1]) else math.inf)
            if math.isnan(base_bus) or base_bus <= 0 or math.isnan(bus):
                check("Motor bus rate held under load", None, "bus frequency not reported")
            else:
                check("Motor bus rate held under load", bus >= 0.9 * base_bus,
                      f"lowest {bus:.0f} Hz in '{bus_p}' vs {base_bus:.0f} Hz at baseline")
        else:
            check("Control loop rate held under load", None, "needs a baseline phase and a loaded phase")
        gap_p, gap = max(((p, vmax(num(r["max_gap_ms"]) for r in rs)) for p, rs in shown),
                         key=lambda x: x[1] if not math.isnan(x[1]) else -1)
        check("No long gaps in /low_state", None if math.isnan(gap) else gap <= args.max_gap_ms,
              f"longest {fmt(gap, '.1f')} ms in '{gap_p}' (limit {args.max_gap_ms:.0f} ms)")

    # --------------------------------------------------------------- motors
    if motors:
        per = defaultdict(list)
        for r in motors:
            per[(int(r["index"]), r["joint"])].append(r)
        print("\nMOTORS")
        rows = []
        hottest = (-1e9, "")
        lost_total = 0
        errors = []
        for (idx, joint), rs in sorted(per.items()):
            temps = [num(r["temp_c"]) for r in rs]
            tau = vmax(abs(num(r["tau_est"])) for r in rs)
            limit = EFFORT.get(joint)
            lost = clean(num(r["lost"]) for r in rs)
            lost_delta = int(lost[-1] - lost[0]) if lost else 0
            lost_total += max(0, lost_delta)
            flags = sorted({int(num(r["error_flag"])) for r in rs if not math.isnan(num(r["error_flag"]))} - {0})
            if flags:
                errors.append(f"{joint} {flags}")
            q = clean(num(r["q"]) for r in rs)
            if vmax(temps) > hottest[0]:
                hottest = (vmax(temps), joint)
            rows.append([idx, joint, fmt(temps[0], ".0f"), fmt(vmax(temps), ".0f"),
                         fmt(vmax(temps) - temps[0], "+.0f"),
                         fmt(tau, ".1f"), fmt(100 * tau / limit, ".0f", "%") if limit else "-",
                         fmt(max(q) - min(q), ".2f") if q else "-", lost_delta,
                         ",".join(map(str, flags)) or "0"])
        table(["#", "joint", "start C", "max C", "rise", "peak N*m", "of limit", "travel rad", "lost", "error flags"], rows)
        check("Motor temperatures", hottest[0] < args.motor_temp,
              f"hottest {hottest[1]} at {hottest[0]:.0f} C (limit {args.motor_temp:.0f} C)")
        check("No motor error flags", not errors, "; ".join(errors) or "all zero")
        check("No lost motor packets", lost_total == 0, f"{lost_total} lost during the run", "WARN")
        # Had the temperatures levelled off by the end of the last loaded phase?
        loaded_names = [p for p in by_phase(motors) if p not in IDLE_PHASES]
        if loaded_names:
            last = [r for r in motors if r["phase"] == loaded_names[-1]]
            times = sorted({num(r["t"]) for r in last})
            if len(times) >= 20:
                cut_a, cut_b = times[int(len(times) * 0.8)], times[int(len(times) * 0.9)]
                late_a = vmax(num(r["temp_c"]) for r in last if cut_a <= num(r["t"]) < cut_b)
                late_b = vmax(num(r["temp_c"]) for r in last if num(r["t"]) >= cut_b)
                check(f"Motor temperatures levelled off by the end of '{loaded_names[-1]}'", late_b <= late_a + 1,
                      f"hottest motor {late_a:.0f} C in the second-to-last tenth of that phase, {late_b:.0f} C in the last",
                      "WARN")

    # -------------------------------------------------------------- sensors
    if sensors:
        print("\nSENSORS")
        per = defaultdict(lambda: defaultdict(list))
        for r in sensors:
            per[r["topic"]][r["phase"]].append(r)
        phases = [p for p in by_phase(sensors) if p not in hide]
        ref_phase = "sensors" if "sensors" in phases else (phases[0] if phases else None)

        def rate(topic, phase):
            """Mean rate of a topic in a phase; a topic with no rows there delivered nothing."""
            rows_ = per[topic].get(phase, [])
            return mean(num(r["hz"]) for r in rows_) if rows_ else 0.0

        def gap(topic, phase):
            """Longest gap between a topic's messages in a phase, in ms. sensor_load.py logs a gap when
            the next message arrives, so a silence that lasts to the end of the phase is added here."""
            rows_ = per[topic].get(phase, [])
            longest = vmax(num(r["max_gap_ms"]) for r in rows_)
            heard = [num(r["t"]) for r in rows_ if num(r["hz"]) > 0]
            if heard:
                longest = vmax([longest, 1000 * (num(rows_[-1]["t"]) - heard[-1])])
            return longest

        def gap_limit(topic):
            """--sensor-gap-ms, or 3 message intervals for a topic that publishes slower than that."""
            hz = max([rate(topic, p) for p in phases], default=0.0)
            return max(args.sensor_gap_ms, 3000 / hz) if hz > 0 else math.nan

        rows, slow, dead, gaps = [], [], [], []
        for topic in sorted(per):
            ref = rate(topic, ref_phase)
            limit = gap_limit(topic)
            topic_gaps = {p: gap(topic, p) for p in phases}
            rows.append([topic] + [fmt(rate(topic, p), ".1f") for p in phases]
                        + [fmt(vmax(topic_gaps.values()), ".0f"), fmt(limit, ".0f"),
                           fmt(vmax(num(r["latency_max_ms"]) for rs in per[topic].values() for r in rs), ".0f")])
            if all(rate(topic, p) == 0 for p in phases):
                dead.append(topic)
            for p in phases:
                if p != ref_phase and ref > 0 and rate(topic, p) < args.sensor_floor * ref:
                    slow.append(f"{topic} {rate(topic, p):.1f} Hz in '{p}' vs {ref:.1f} Hz")
            gaps += [(g / limit, topic, p, g, limit) for p, g in topic_gaps.items()
                     if not math.isnan(g) and not math.isnan(limit)]
        table(["topic"] + [f"Hz {p}" for p in phases] + ["longest gap ms", "gap limit ms", "latency max ms"], rows)
        if len(phases) >= 2:
            check("Sensor rates held under load", not slow,
                  "; ".join(slow) or f"all within {args.sensor_floor:.0%} of the '{ref_phase}' phase")
        elif phases == ["sensors"]:
            check("Sensor rates held under load", None,
                  "the sensor load ran only in the 'sensors' phase, so there is no loaded phase to compare with it")
        else:
            ran = f"only in '{phases[0]}'" if phases else "only while the loads were starting"
            check("Sensor rates held under load", None,
                  f"the sensor load ran {ran}, and there is no 'sensors' phase (the sensor load on its own) "
                  "to compare with: run that phase too")
        too_long = [f"{topic} {g:.0f} ms in '{p}' (limit {lim:.0f} ms)" for share, topic, p, g, lim in gaps if share > 1]
        if too_long:
            check("No long gaps in sensor topics", False, "; ".join(too_long))
        elif gaps:
            _, topic, p, g, lim = max(gaps)
            check("No long gaps in sensor topics", True, f"longest {g:.0f} ms, {topic} in '{p}' (limit {lim:.0f} ms)")
        else:
            check("No long gaps in sensor topics", None, "no gaps recorded")
        check("Every sensor topic delivered data", not dead, ", ".join(dead) or "all topics active")

    # ------------------------------------------------------------------ GPU
    if burn:
        solo = [r for r in burn if r["phase"] == "gpu"]
        loaded = [r for r in burn if r["phase"] == "combined"]
        where = ""
        if solo or not loaded:
            # gpu_burn.py's own share of its best window so far
            rel = clean(num(r.get("relative_to_peak")) for r in (solo or burn))
        else:
            # No gpu phase: judge the combined phase against its own best window. gpu_burn.py's share
            # also counts the seconds it ran alone before the CPU and memory loads started, and
            # sharing the memory with them costs it 8-12% at once (measured 2026-11-30), which is not
            # thermal throttling.
            rates = clean(num(r.get("iters_per_s")) for r in steady(loaded))
            top = max(rates, default=0.0)
            rel = [v / top for v in rates] if top > 0 else []
            where = " in the combined phase"
        if len(rel) >= 3:
            tail = mean(rel[-3:])
            check("GPU throughput held (no thermal throttling)", tail >= 0.85,
                  f"last windows at {tail:.0%} of the best window{where}")

    # -------------------------------------------------------------- verdict
    print("\nCHECKS")
    for level, name, detail in checks:
        print(f"  [{level}] {name}: {detail}")
    count = {lvl: sum(1 for c in checks if c[0] == lvl) for lvl in ("FAIL", "MISSING", "WARN", "SKIP")}
    result = "FAIL" if count["FAIL"] else "INCOMPLETE" if count["MISSING"] else "PASS"
    print(f"\nRESULT: {result}  ({count['FAIL']} failed, {count['MISSING']} missing, "
          f"{count['WARN']} warnings, {count['SKIP']} skipped)")
    if result == "INCOMPLETE":
        print("Nothing failed, but the MISSING items mean part of the test did not happen. "
              "Do not treat this run as a pass.")
    return {"PASS": 0, "FAIL": 1, "INCOMPLETE": 3}[result]


if __name__ == "__main__":
    sys.exit(main())
