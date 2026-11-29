"""Summarise F405 ISR timing from the `req/diag` windows of maneuver runs.

usage: uv run --no-project python -B scripts/isr_windows.py [--json] REPORT...

REPORT is the JSON a run prints with `oxifoc-host-cli --json maneuver run`
(`scripts/isr_bench.sh` saves it as OUT.json). Its `diag.windows` are the
controller's one-second ISR windows polled during the run (docs/performance.md,
"Always-on counters"): samples, cycle sum and maximum, overruns, the motion
subset (active control with a nonzero speed estimate), entry intervals,
telemetry and Hall counts.

Windows shorter than the nominal ISR count, or with short entry intervals (a
debugger halt), are dropped. The rest are classified:

  idle      stopped, no telemetry stream, before the first motion window
  stream    stopped, telemetry streaming, before the first motion window
  phase N   a run of full motion windows at one Hall edge rate; its first
            and last window (they can hold a speed change) are dropped, and
            so are runs with fewer than --min-windows left

Stopped figures use all ISRs, motion phases the motion subset. For each class
the report gives the mean of the per-window averages, their spread (max -
min), the largest window maximum and the window count.
"""
import argparse
import json
import statistics

def reports(windows):
    """`diag.windows` -> per-second reports (dicts of tuples, as classified below)."""
    out = []
    for w in windows:
        isr, motion, iv = w["isr"], w["motion"], w["intervals"]
        n = isr["samples"]
        if not n:
            continue
        r = {"isr": (n, isr["sum_cycles"] // n, isr["max_cycles"], w["overruns"]),
             "isri": (iv["short"],), "hall": (w["hall"]["edges"],)}
        if motion["samples"]:
            r["motion"] = (motion["samples"], motion["sum_cycles"] // motion["samples"], motion["max_cycles"])
        if any(w["telemetry"].values()):
            r["telem"] = (w["telemetry"]["pushed"],)
        out.append(r)
    return out


def nominal_n(reps):
    return statistics.median_high(r["isr"][0] for r in reps) if reps else 0


def full(r, n):
    """Window not shortened by a probe halt or reset."""
    return r["isr"][0] >= n - 2 and r.get("isri", (0,))[0] == 0


def classify(reps, min_windows=3, tolerance=0.15):
    """-> {class: [reports]} as described in the module docstring."""
    n = nominal_n(reps)
    out, phase, seen_motion = {}, [], False

    def close():
        if len(phase) >= min_windows + 2:
            out[f"phase {sum(k.startswith('phase') for k in out) + 1}"] = phase[1:-1]

    for r in reps:
        if not full(r, n):
            continue
        if "motion" in r and r["motion"][0] >= n - 2:
            edges = r["hall"][0]
            if phase:
                ref = statistics.mean(p["hall"][0] for p in phase)
                if abs(edges - ref) > tolerance * max(ref, 1):
                    close()
                    phase = []
            phase.append(r)
            seen_motion = True
            continue
        if phase:
            close()
            phase = []
        if seen_motion or "motion" in r or r["hall"][0]:
            continue
        out.setdefault("stream" if "telem" in r else "idle", []).append(r)
    if phase:
        close()
    return out


def stats(windows, field):
    avgs = [w[field][1] for w in windows]
    return dict(windows=len(windows), avg=round(statistics.mean(avgs), 1), spread=max(avgs) - min(avgs),
                max=max(w[field][2] for w in windows),
                hall_edges=round(statistics.mean(w["hall"][0] for w in windows)))


def summarize(windows, min_windows=3):
    reps = reports(windows)
    n = nominal_n(reps)
    classes = classify(reps, min_windows)
    return dict(
        windows=len(reps), nominal_n=n,
        dropped=sum(not full(r, n) for r in reps),
        over=sum(r["isr"][3] for r in reps),
        classes={k: stats(v, "isr" if k in ("idle", "stream") else "motion") for k, v in classes.items()},
    )


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("report", nargs="+", help="maneuver run JSON (OUT.json)")
    p.add_argument("--min-windows", type=int, default=3, help="shortest motion run kept as a phase")
    p.add_argument("--json", action="store_true")
    a = p.parse_args()
    results = {}
    for path in a.report:
        with open(path) as f:
            windows = json.load(f).get("diag", {}).get("windows", [])
        results[path] = summarize(windows, a.min_windows)
    if a.json:
        print(json.dumps(results, indent=2))
        return
    for path, s in results.items():
        print(f"{path}: {s['windows']} windows (n={s['nominal_n']}), {s['dropped']} short dropped, over={s['over']}")
        for k, c in s["classes"].items():
            print(f"  {k:8} avg {c['avg']:7.1f} spread {c['spread']:3} max {c['max']:5}"
                  f"  ({c['windows']} windows, hall {c['hall_edges']}/s)")


if __name__ == "__main__":
    main()
