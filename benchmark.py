#!/usr/bin/env python3
"""Benchmark suite for the single-threaded ``impulse`` library.

Scenarios
---------
scaling   how the step cost grows with the total body count (dynamic:static
          = 1:4) and how many bodies fit a 120 fps frame (8.33 ms);
stress    200 dynamic bodies against 10 000 statics at three cell sizes;
hotel     10 dynamic / 30 static spread barriers (a "hotel-like" small scene);
crowd     dense trigger-only crowd -- event-path scaling -- with events/step;
wall      one mover through a growing static field (static broadphase cost).

Usage
-----
    python3 benchmark.py                    # every scenario, tables on stdout
    python3 benchmark.py --scenario crowd   # a subset (comma-separated)
    python3 benchmark.py --plot             # also write bench.png
    python3 benchmark.py --profile 1600     # cProfile the trigger crowd

Every scene retains a strong reference to each body it adds: ``Space`` stores
bodies weakly, so a body that is not retained is collected before it is ever
measured -- the original benchmarks did exactly that and timed empty spaces.
"""

import argparse
import math
import random
import statistics
import time

from impulse import Box, Circle, Space


# --- Configuration -----------------------------------------------------------
FPS = 120.0
FRAME_MS = 1000.0 / FPS          # 8.333 ms
RATIO = 4.0                      # static bodies per dynamic body (1:4)
SEED = 1234
COUNTS = (50, 100, 150, 200, 250, 300, 400, 500, 650, 800,
          1000, 1300, 1600, 2000, 2500, 3000, 3500, 4000, 4500)
REPEATS = 3                      # scaling repeats per body count
TIME_BUDGET = 0.4                # seconds of stepping per repeat
MAX_STEPS = 200
WARMUP = 50                      # steps before the fixed-round measurements
ROUNDS = 5                       # fixed-round measurement rounds
STEPS = 100                      # steps per fixed-round measurement
PLOT_PATH = "bench.png"
SCENARIOS = ("scaling", "stress", "hotel", "crowd", "wall")


# --- Scene construction ------------------------------------------------------
def split_counts(total, ratio):
    """Split a total body count into (dynamic, static) at ``1:ratio``."""
    n_dynamic = max(1, int(round(total / (ratio + 1.0))))
    return n_dynamic, max(0, total - n_dynamic)


def build_scaling_scene(n_dynamic, n_static, seed):
    """A grid of static bodies plus moving dynamic circles.

    Only circles are dynamic here, to keep the scene focused on the moving
    bodies and their collisions. The returned lists retain every body:
    ``Space`` holds weak references only.
    """
    rng = random.Random(seed)
    space = Space(gravity=0.0, drag=1.0)

    spacing = 40.0
    side = max(1, int(math.ceil(math.sqrt(n_static)))) if n_static else 1
    field = side * spacing

    statics = []
    for i in range(n_static):
        x = (i % side) * spacing
        y = (i // side) * spacing
        if i % 2:
            statics.append(Box(x, y, 20.0, 20.0, mass=None))
        else:
            statics.append(Circle(x, y, 10.0, mass=None))
    space.add(*statics)

    movers = []
    for _ in range(n_dynamic):
        circle = Circle(rng.uniform(0.0, field), rng.uniform(0.0, field),
                        10.0, mass=1)
        circle.velx = rng.uniform(-2.0, 2.0)
        circle.vely = rng.uniform(-2.0, 2.0)
        movers.append(circle)
    space.add(*movers)

    assert len(space.static_bodies) == len(statics), (len(space.static_bodies), len(statics))
    assert len(space.bodies) == len(movers), (len(space.bodies), len(movers))
    return space, statics, movers


def build_stress_scene(n_dynamic, n_static, cell_size, style, seed=1):
    """Walled arena: ``n_dynamic`` movers among ``n_static`` statics.

    ``style`` "grid" packs the statics on a tight 16 px pitch (maximum
    broadphase density); "spread" scatters random barrier boxes over a
    1000 px field ("hotel-like").
    """
    rnd = random.Random(seed)
    space = Space(drag=1.0, cell_size=cell_size)
    statics = []

    if style == "grid":
        grid = max(1, int(n_static ** 0.5))
        pitch = 16
        for i in range(n_static):
            statics.append(Box((i % grid) * pitch, (i // grid) * pitch,
                               14, 14, mass=None, type="wall"))
        extent = grid * pitch
    else:
        extent = 1000
        for _ in range(n_static):
            w = rnd.uniform(8, 160)
            h = rnd.uniform(8, 160)
            statics.append(Box(rnd.uniform(0, extent), rnd.uniform(0, extent),
                               w, h, mass=None, type="barrier"))

    # Arena walls, so movers cannot drift out of the measured region.
    statics.extend([
        Box(-40, -40, extent + 80, 40, mass=None, type="wall"),
        Box(-40, extent, extent + 80, 40, mass=None, type="wall"),
        Box(-40, -40, 40, extent + 80, mass=None, type="wall"),
        Box(extent, -40, 40, extent + 80, mass=None, type="wall"),
    ])
    space.add(*statics)

    movers = []
    for _ in range(n_dynamic):
        radius = rnd.uniform(3, 8) if style != "grid" else 4
        body = Circle(rnd.uniform(40, extent - 40), rnd.uniform(40, extent - 40),
                      radius, mass=1, type="ball")
        body.velx = rnd.uniform(-3, 3)
        body.vely = rnd.uniform(-3, 3)
        movers.append(body)
    space.add(*movers)

    assert len(space.static_bodies) == len(statics), (len(space.static_bodies), len(statics))
    assert len(space.bodies) == n_dynamic, (len(space.bodies), n_dynamic)
    return space, statics, movers


def build_crowd(count, trigger=15, side=400.0):
    """Dense trigger-only crowd in a fixed area, for event-path scaling."""
    space = Space(drag=1.0, cell_size=64)
    per = int(count ** 0.5)
    pitch = side / per
    movers = []
    for i in range(count):
        body = Circle(10 + (i % per) * pitch, 10 + (i // per) * pitch, 4,
                      mass=1, type="npc", trigger=trigger)
        movers.append(body)
    space.add(*movers)
    assert len(space.bodies) == count
    return space, movers


# --- Measurement -------------------------------------------------------------
def time_budgeted(space):
    """Warm up, then ms/step within ``TIME_BUDGET`` (capped by ``MAX_STEPS``)."""
    space.step()
    steps = 0
    start = time.perf_counter()
    deadline = start + TIME_BUDGET
    while steps < MAX_STEPS and time.perf_counter() < deadline:
        space.step()
        steps += 1
    elapsed = time.perf_counter() - start
    return (elapsed / steps * 1000.0) if steps else float("nan")


def measure_rounds(space, warmup=WARMUP, rounds=ROUNDS, steps=STEPS):
    """Fixed rounds of ``steps`` steps; returns per-step milliseconds."""
    for _ in range(warmup):
        space.step()
    times = []
    for _ in range(rounds):
        start = time.perf_counter()
        for _ in range(steps):
            space.step()
        times.append((time.perf_counter() - start) / steps * 1000.0)
    return times


def report(name, times):
    """Print one result line; returns the median in ms."""
    median = statistics.median(times)
    best = min(times)
    print(f"{name:44s} median {median:7.3f} ms  best {best:7.3f} ms  "
          f"({median / FRAME_MS * 100:5.1f}% of frame)")
    return median


def capacity_at(records, frame_ms):
    """Largest body total whose step time still fits ``frame_ms``.

    Returns ``(total, kind)`` where kind is ``"~"`` (log-log interpolated
    inside the measured range), ``">="`` (the largest measured count already
    fits) or ``(None, "none")`` (even the smallest measured count is too slow).
    """
    pts = sorted((r["total"], r["step_ms"]) for r in records if r["step_ms"] > 0)
    if not pts:
        return None, "none"
    if frame_ms >= pts[-1][1]:
        return pts[-1][0], ">="
    if frame_ms < pts[0][1]:
        return None, "none"
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        if y1 >= frame_ms:
            if y0 <= 0 or y1 == y0 or x0 <= 0:
                return x1, "~"
            k = (math.log(y1) - math.log(y0)) / (math.log(x1) - math.log(x0))
            x = x1 * math.exp((math.log(frame_ms) - math.log(y1)) / k)
            return int(round(x)), "~"
    return pts[-1][0], ">="


# --- Scenarios ----------------------------------------------------------------
def scenario_scaling():
    """Step cost vs total body count; returns records for plotting."""
    print(f"scaling (dynamic:static = 1:{RATIO:g}, median of {REPEATS} repeats)")
    header = (f"{'total':>6s} {'n_dyn':>6s} {'n_static':>8s} "
              f"{'step_ms':>9s} {'min':>9s} {'max':>9s} {'fps':>9s}")
    print(header)
    print("-" * len(header))
    records = []
    refs = []  # keep every body alive across the timing loop
    for total in COUNTS:
        n_dynamic, n_static = split_counts(total, RATIO)
        per_step = []
        for _ in range(REPEATS):
            space, statics, movers = build_scaling_scene(n_dynamic, n_static, SEED)
            refs.append((statics, movers))
            per_step.append(time_budgeted(space))
        step_ms = statistics.median(per_step)
        record = {"total": total, "n_dynamic": n_dynamic, "n_static": n_static,
                  "step_ms": step_ms, "step_min": min(per_step),
                  "step_max": max(per_step),
                  "fps": (1000.0 / step_ms) if step_ms > 0 else float("inf")}
        records.append(record)
        print(f"{record['total']:6d} {record['n_dynamic']:6d} {record['n_static']:8d} "
              f"{record['step_ms']:9.3f} {record['step_min']:9.3f} "
              f"{record['step_max']:9.3f} {record['fps']:9.1f}")

    total, kind = capacity_at(records, FRAME_MS)
    print()
    if total is None:
        print(f"{FPS:g} fps ({FRAME_MS:.3f} ms): below the smallest measured count")
    elif kind == ">=":
        print(f"{FPS:g} fps ({FRAME_MS:.3f} ms): >= {total} bodies "
              f"(largest measured count already fits)")
    else:
        print(f"{FPS:g} fps ({FRAME_MS:.3f} ms): ~{total} bodies (interpolated)")
    return records


def scenario_stress():
    print(f"\nstress (200 dyn vs 10 000 static, median of {ROUNDS} rounds x {STEPS} steps)")
    for cell in (32, 64, 128):
        space, statics, movers = build_stress_scene(200, 10000, cell, "grid")
        report(f"cell={cell}", measure_rounds(space))
        assert len(space.bodies) == 200, "movers were collected"


def scenario_hotel():
    print("\nhotel-like (10 dyn / 30 static spread, cell=128)")
    space, statics, movers = build_stress_scene(10, 30, 128, "spread")
    report("hotel scene", measure_rounds(space))
    assert len(space.bodies) == 10, "movers were collected"


def scenario_crowd():
    """Trigger-crowd event path; returns [(count, median ms)] for plotting."""
    print("\nevent-heavy trigger crowd (fixed 400x400, trigger=15)")
    points = []
    for count in (400, 900, 1600):
        space, movers = build_crowd(count)
        times = measure_rounds(space, warmup=5, rounds=3, steps=10)
        median = report(f"crowd {count}", times)
        print(f"{'':44s} {len(space.events)} events/step")
        points.append((count, median))
    return points


def scenario_wall():
    """Single mover vs growing static field: isolates static-broadphase cost."""
    print("\nstatic-wall cost (one mover through a growing static field)")
    for n_static in (1000, 2000, 4000, 8000):
        space, statics, movers = build_stress_scene(1, n_static, 64, "grid")
        report(f"wall {n_static} static", measure_rounds(space))
        assert len(space.bodies) == 1, "mover was collected"


# --- Plotting ----------------------------------------------------------------
def plot(scaling_records, crowd_points):
    """Write bench.png: scaling curve + capacity (top), crowd (bottom, if run)."""
    try:
        import matplotlib
    except ImportError:
        print("\nmatplotlib is not available; skipping the chart "
              "(pip install matplotlib).")
        return

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FuncFormatter, LogLocator, NullFormatter

    def plain(value, _pos=None):
        # Show ordinary numbers instead of 10^0, 10^1, ... on the log axes.
        return f"{value:g}"

    def dense_log_axis(axis):
        # Label 1/2/5 x 10^n as major ticks so even a narrow range shows
        # several values (the default locator may label a single power of ten).
        axis.set_major_locator(LogLocator(base=10.0, subs=(1.0, 2.0, 5.0), numticks=100))
        axis.set_major_formatter(FuncFormatter(plain))
        axis.set_minor_locator(LogLocator(base=10.0, subs=tuple(range(1, 10)), numticks=100))
        axis.set_minor_formatter(NullFormatter())

    nrows = 2 if crowd_points else 1
    fig, axes = plt.subplots(nrows, 1, figsize=(9, 5.5 * nrows))
    if nrows == 1:
        axes = [axes]
    ax = axes[0]

    rows = sorted(scaling_records, key=lambda r: r["total"])
    x = [r["total"] for r in rows]
    y = [r["step_ms"] for r in rows]
    lower = [max(0.0, r["step_ms"] - r["step_min"]) for r in rows]
    upper = [max(0.0, r["step_max"] - r["step_ms"]) for r in rows]

    ax.errorbar(x, y, yerr=[lower, upper], marker="o", capsize=3,
                linewidth=1.5, color="tab:blue", label="impulse (median)")
    ax.axhline(FRAME_MS, color="crimson", linestyle="--", linewidth=1.4,
               label=f"{FPS:g} fps ({FRAME_MS:.2f} ms)")
    total, kind = capacity_at(scaling_records, FRAME_MS)
    if total is not None:
        ax.plot([total], [FRAME_MS], marker="X", markersize=9,
                color="crimson", markeredgecolor="black", markeredgewidth=0.5,
                zorder=5)
        ax.annotate(f"~{total} bodies @ {FPS:g} fps", xy=(total, FRAME_MS),
                    xytext=(8, 14), textcoords="offset points",
                    fontsize=9, color="crimson")
    ax.set_xlabel("total bodies (dynamic + static)")
    ax.set_ylabel("step time (ms, median)")
    ax.set_title(f"impulse baseline step cost (dynamic:static = 1:{RATIO:g})")
    ax.set_xscale("log")
    ax.set_yscale("log")
    dense_log_axis(ax.xaxis)
    dense_log_axis(ax.yaxis)
    ax.grid(True, which="both", alpha=0.3)
    ax.legend()
    ax.set_xlim(min(x) * 0.8, max(x) * 1.25)

    if crowd_points:
        ax = axes[1]
        cx = [count for count, _ in crowd_points]
        cy = [ms for _, ms in crowd_points]
        ax.plot(cx, cy, marker="o", linewidth=1.5, color="tab:green",
                label="trigger crowd (median)")
        ax.set_xlabel("crowd bodies (all zoned, trigger=15)")
        ax.set_ylabel("step time (ms, median)")
        ax.set_title("event-path cost: dense trigger crowd (400x400)")
        ax.set_xscale("log")
        ax.set_yscale("log")
        dense_log_axis(ax.xaxis)
        dense_log_axis(ax.yaxis)
        ax.grid(True, which="both", alpha=0.3)
        ax.legend()

    fig.tight_layout()
    fig.savefig(PLOT_PATH, dpi=120)
    print(f"\nwrote plot: {PLOT_PATH}")


# --- Profiling ----------------------------------------------------------------
def profile_crowd(count):
    """cProfile the trigger-crowd event path (N bodies, default 1600)."""
    import cProfile
    import io
    import pstats

    print(f"profiling trigger crowd: {count} bodies, trigger=15")
    space, movers = build_crowd(count)
    # Warm up: the crowd is stationary, so the first step fires "begin" for
    # every overlap; events/step is only meaningful at steady state.
    for _ in range(20):
        space.step()
    print(f"events/step: {len(space.events)}")

    pr = cProfile.Profile()
    pr.enable()
    for _ in range(200):
        space.step()
    pr.disable()

    for sort in ("cumulative", "tottime"):
        stream = io.StringIO()
        pstats.Stats(pr, stream=stream).sort_stats(sort).print_stats(25)
        print(stream.getvalue())


# --- Entry point ---------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(
        description="Impulse benchmark suite (prints to stdout by default).")
    parser.add_argument("--scenario", metavar="NAMES",
                        help="comma-separated subset of: " + ", ".join(SCENARIOS))
    parser.add_argument("--plot", action="store_true",
                        help="also write bench.png (needs matplotlib)")
    parser.add_argument("--profile", metavar="N", type=int, nargs="?",
                        const=1600, default=None,
                        help="cProfile the trigger crowd instead (default 1600)")
    args = parser.parse_args()

    if args.profile is not None:
        profile_crowd(args.profile)
        return 0

    if args.scenario:
        names = [name.strip() for name in args.scenario.split(",") if name.strip()]
        unknown = [name for name in names if name not in SCENARIOS]
        if unknown:
            parser.error(f"unknown scenario(s): {', '.join(unknown)} "
                         f"(choose from {', '.join(SCENARIOS)})")
    else:
        names = list(SCENARIOS)
    if args.plot and "scaling" not in names:
        names.insert(0, "scaling")  # the chart needs the scaling curve

    scaling_records = None
    crowd_points = []
    for name in names:
        if name == "scaling":
            scaling_records = scenario_scaling()
        elif name == "crowd":
            crowd_points = scenario_crowd()
        elif name == "stress":
            scenario_stress()
        elif name == "hotel":
            scenario_hotel()
        elif name == "wall":
            scenario_wall()

    if args.plot:
        plot(scaling_records, crowd_points)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
