#!/usr/bin/env python3
"""GPU load for the Booster T2 stress test (needs a CUDA build of PyTorch).

Holds --mem-gb of GPU memory and runs half-precision matrix products and
convolutions back to back, which keeps the GPU at full utilization. It prints
iterations per second every 5 s, also as a share of the best window so far; a
falling share at constant load means the module is thermally throttling. Each
phase in <out>/phase.txt (run_soak.sh writes it) has its own best window: other
loads start and stop with the phases, and sharing the RAM with them changes the
rate at once, which is not throttling. Results go to <out>/gpu_burn.csv.

It keeps up to about half a second of work queued on the GPU, so the GPU stays
busy while every CPU core is loaded and the thread feeding it waits for a turn.

    python3 gpu_burn.py --duration 60  --size 2048 --mem-gb 1     # gentle first run
    python3 gpu_burn.py --duration 300 --size 4096 --mem-gb 4

On Jetson modules the GPU shares system RAM, so --mem-gb comes out of the same
pool that compute_stress.sh fills. Start this first, then the memory load.
"""
import argparse
import collections
import csv
import os
import signal
import sys
import time


def read_phase(out_dir):
    try:
        with open(os.path.join(out_dir, "phase.txt")) as f:
            return f.read().strip() or "none"
    except OSError:
        return "none"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--duration", type=float, default=300.0)
    ap.add_argument("--size", type=int, default=4096, help="matrix dimension (default 4096)")
    ap.add_argument("--mem-gb", type=float, default=2.0, help="extra GPU memory to hold, GiB")
    ap.add_argument("--out", default=".", help="directory for gpu_burn.csv")
    ap.add_argument("--allow-cpu", action="store_true", help="run on the CPU if CUDA is missing (testing only)")
    args = ap.parse_args()
    if not 256 <= args.size <= 16384:
        sys.exit("--size must be between 256 and 16384")

    try:
        import torch
    except ImportError:
        sys.exit("PyTorch is not installed. Use NVIDIA's PyTorch build for your JetPack release,\n"
                 "or run this script inside a CUDA-enabled PyTorch container with the NVIDIA runtime.")
    if torch.cuda.is_available():
        dev = torch.device("cuda")
        dtype = torch.float16
        print(f"GPU: {torch.cuda.get_device_name(0)}")
    elif args.allow_cpu:
        dev = torch.device("cpu")
        dtype = torch.float32
        print("CUDA not available: running on the CPU (testing only).")
    else:
        sys.exit("torch.cuda.is_available() is False: this PyTorch build cannot see the GPU.")

    stop = {"flag": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(flag=True))

    ballast = []
    chunk = 256 * 1024 * 1024
    want = int(args.mem_gb * 1024 ** 3)
    # On Jetson modules GPU memory is system RAM: never take the last 4 GiB.
    try:
        with open("/proc/meminfo") as f:
            avail = next(int(line.split()[1]) * 1024 for line in f if line.startswith("MemAvailable:"))
        room = avail - 4 * 1024 ** 3
        if want > room:
            want = max(0, room)
            print(f"Only {avail / 1024 ** 3:.1f} GiB of RAM is free: holding {want / 1024 ** 3:.1f} GiB instead of "
                  f"{args.mem_gb:.1f} to leave 4 GiB.")
    except (OSError, StopIteration, ValueError):
        pass
    try:
        while sum(b.numel() for b in ballast) + chunk <= want:
            ballast.append(torch.full((chunk,), 1, dtype=torch.uint8, device=dev))
    except RuntimeError as exc:   # out of memory: keep what we got
        print(f"Stopped allocating at {sum(b.numel() for b in ballast) / 1024 ** 3:.1f} GiB ({str(exc)[:60]}...)")
    held = sum(b.numel() for b in ballast) / 1024 ** 3

    n = args.size
    a = torch.randn(n, n, device=dev, dtype=dtype)
    b = torch.randn(n, n, device=dev, dtype=dtype) / n ** 0.5
    side = max(64, n // 16)
    conv = torch.nn.Conv2d(32, 32, 3, padding=1).to(dev, dtype)
    x = torch.randn(8, 32, side, side, device=dev, dtype=dtype)
    print(f"Holding {held:.1f} GiB. Matrix {n}x{n}, conv input 8x32x{side}x{side}. Running {args.duration:.0f} s.",
          flush=True)

    os.makedirs(args.out, exist_ok=True)
    f = open(os.path.join(args.out, "gpu_burn.csv"), "a", newline="")
    writer = csv.writer(f)
    if f.tell() == 0:
        writer.writerow(["t", "phase", "iters_per_s", "relative_to_peak", "held_gib"])

    def sync():
        if dev.type == "cuda":
            torch.cuda.synchronize()

    # The GPU runs the work queued for it while this thread queues more. Waiting for all of it to
    # finish would leave the GPU idle whenever this thread then waits for a CPU core, which happens
    # all the time when every core is loaded (the combined phase). So the work goes out in batches of
    # about BATCH_S seconds, and the thread waits only for the batch before the one now running.
    BATCH_S = 0.25
    t0 = last = time.monotonic()
    queued = since = done = done_last = 0
    batch = 4                           # iterations per batch: sized from the rate after each window
    pending = collections.deque()       # (CUDA event after a batch, iterations queued by then)
    peak_rate = 0.0
    phase = read_phase(args.out)
    next_look = t0 + 0.5
    with torch.no_grad():
        while not stop["flag"] and time.monotonic() - t0 < args.duration:
            a = torch.tanh(a @ b)          # tanh keeps the values bounded
            x = torch.tanh(conv(x))
            queued += 1
            since += 1
            if since < batch:
                continue
            since = 0
            if dev.type == "cuda":
                ev = torch.cuda.Event(blocking=True)    # wait asleep, leaving the core to other work
                ev.record()
                pending.append((ev, queued))
                if len(pending) < 2:
                    continue
                ev, done = pending.popleft()
                ev.synchronize()
            else:
                done = queued
            now = time.monotonic()
            new_phase = phase
            if now >= next_look:
                new_phase, next_look = read_phase(args.out), now + 0.5
            # A window ends every 5 s, or early when the phase changes, so it never mixes two
            # (a piece under 1 s is dropped). It counts the iterations the GPU has finished.
            if now - last >= 5.0 or (new_phase != phase and now - last >= 1.0):
                rate = (done - done_last) / (now - last)
                peak_rate = max(peak_rate, rate)
                rel = rate / peak_rate if peak_rate > 0 else 0.0
                where = f" in {phase}" if phase != "none" else ""
                print(f"[{now - t0:6.0f}s] {rate:8.1f} it/s   {rel:5.0%} of peak{where}", flush=True)
                writer.writerow([round(time.time(), 1), phase, f"{rate:.2f}", f"{rel:.3f}", f"{held:.1f}"])
                f.flush()
                batch = max(4, min(512, int(rate * BATCH_S)))
                last, done_last = now, done
            if new_phase != phase:
                phase, peak_rate = new_phase, 0.0
                last, done_last = now, done
                print(f"[{now - t0:6.0f}s] phase {phase}: % of peak starts over", flush=True)
    sync()
    f.close()
    if not bool(torch.isfinite(a).all()):
        print("WARNING: the result contains non-finite values; that can indicate a GPU or memory fault.")
        return 1
    print("GPU load finished.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
