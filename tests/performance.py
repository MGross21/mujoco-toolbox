"""Time the toolbox against the same work written by hand with MuJoCo.

    uv run python tests/performance.py [LABEL]

Results are stored under LABEL, replacing earlier ones; the charts and table show every label.
"""

import csv
import sys
import time
from collections.abc import Callable
from pathlib import Path
from statistics import median

import matplotlib as mpl
import matplotlib.pyplot as plt
import mujoco
import numpy as np

import mujoco_toolbox as mjtb

NUM_TESTS = 7
FPS = 30
DATA_DIR = Path(__file__).resolve().parent / "data"
MODELS = Path(__file__).resolve().parent / "models"
RESULTS = DATA_DIR / "performance_scenarios.csv"
HISTORY = DATA_DIR / "performance_data.csv"

HISTORY_SCENARIO = "Humanoid, 60 s, no video"
# name: (model, seconds, capture rate, resolution)
SCENARIOS: dict[str, tuple[str, float, float, tuple[int, int] | None]] = {
    HISTORY_SCENARIO: ("humanoid.xml", 60, 1000, None),
    "Box and leg, 10 s, no video": ("box_and_leg.xml", 10, 100, None),
    "Humanoid, 10 s, 640x480": ("humanoid.xml", 10, 100, (640, 480)),
    "Humanoid, 10 s, 1920x1080": ("humanoid.xml", 10, 100, (1920, 1080)),
    "Box and leg, 10 s, 640x480": ("box_and_leg.xml", 10, 100, (640, 480)),
    "Box and leg, 10 s, 1920x1080": ("box_and_leg.xml", 10, 100, (1920, 1080)),
}

SURFACE, INK, MUTED, GRID = "#ffffff", "#191919", "#666666", "#e7e7e7"
SERIES = ("#257de0", "#f47230", "#00b894")


def with_mujoco(model: str, duration: float, rate: float, resolution: tuple[int, int] | None) -> None:
    m = mujoco.MjModel.from_xml_path(str(MODELS / model))
    d = mujoco.MjData(m)
    dt = m.opt.timestep
    capture_every, render_every = max(1, round(1 / (rate * dt))), max(1, round(1 / (FPS * dt)))
    captured: dict[str, list[np.ndarray]] = {k: [] for k in ("time", *mjtb.DEFAULT_CAPTURE)}
    frames = []
    renderer = None
    if resolution:
        width, height = resolution
        m.vis.global_.offwidth = max(width, m.vis.global_.offwidth)
        m.vis.global_.offheight = max(height, m.vis.global_.offheight)
        renderer = mujoco.Renderer(m, height, width)
    for step in range(round(duration / dt)):
        mujoco.mj_step(m, d)
        if step % capture_every == 0:
            for key, values in captured.items():
                values.append(np.array(getattr(d, key)))
        if renderer and step % render_every == 0:
            renderer.update_scene(d)
            frames.append(renderer.render())
    if renderer:
        renderer.close()


def with_toolbox(model: str, duration: float, rate: float, resolution: tuple[int, int] | None) -> None:
    mjtb.Simulation(MODELS / model).run(
        duration, capture_rate=rate, render=resolution is not None, resolution=resolution, fps=FPS
    )


def seconds(work: Callable[[], None]) -> float:
    start = time.perf_counter()
    work()
    return time.perf_counter() - start


def measure(label: str) -> dict[tuple[str, str], float]:
    results = {}
    for name, scenario in SCENARIOS.items():
        pairs = [
            (seconds(lambda s=scenario: with_mujoco(*s)), seconds(lambda s=scenario: with_toolbox(*s)))
            for _ in range(NUM_TESTS)
        ]
        for library, times in zip(("MuJoCo", label), zip(*pairs, strict=True), strict=True):
            results[library, name] = median(times)
    return results


def load_results() -> dict[tuple[str, str], float]:
    if not RESULTS.is_file():
        return {}
    with RESULTS.open(newline="") as file:
        return {(row["Library"], row["Scenario"]): float(row["Seconds"]) for row in csv.DictReader(file)}


def save_results(results: dict[tuple[str, str], float]) -> None:
    with RESULTS.open("w", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(["Library", "Scenario", "Seconds"])
        writer.writerows([*key, f"{value:.4f}"] for key, value in results.items())


def append_history(results: dict[tuple[str, str], float], label: str) -> None:
    with HISTORY.open("a", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        for library, version in (("MuJoCo", mujoco.__version__), (label, mjtb.__version__)):
            name = "MuJoCo" if library == "MuJoCo" else "MuJoCo Toolbox"
            writer.writerow([name, *version.split("-")[0].split("."), results[library, HISTORY_SCENARIO]])


def print_table(results: dict[tuple[str, str], float]) -> None:
    libraries = list(dict.fromkeys(library for library, _ in results))
    print("| Scenario |", " | ".join(libraries), "|")
    print("| --- |", " | ".join("---:" for _ in libraries), "|")
    for name in SCENARIOS:
        print(f"| {name} |", " | ".join(f"{results[library, name]:.2f} s" for library in libraries), "|")


def style(ax: plt.Axes, title: str) -> None:
    ax.set_title(title, loc="left", color=INK, fontsize=13, fontweight="bold", pad=34)
    ax.spines[:].set_visible(False)
    ax.tick_params(length=0, colors=MUTED)
    ax.set_axisbelow(True)


def draw_comparison(results: dict[tuple[str, str], float]) -> None:
    libraries = list(dict.fromkeys(library for library, _ in results))
    fig, ax = plt.subplots(figsize=(9, 1.5 + 0.32 * len(SCENARIOS) * (len(libraries) + 1)), layout="constrained")
    height = 0.8 / len(libraries)
    for i, (library, color) in enumerate(zip(libraries, SERIES, strict=False)):
        values = [results[library, name] for name in SCENARIOS]
        rows = np.arange(len(SCENARIOS)) + (i - (len(libraries) - 1) / 2) * height
        bars = ax.barh(rows, values, height, color=color, edgecolor=SURFACE, linewidth=2, label=library)
        ax.bar_label(bars, fmt="%.2f s", padding=3, color=MUTED, fontsize=9)
    style(ax, "Time to simulate, capture and render (lower is better)")
    ax.set_yticks(range(len(SCENARIOS)), SCENARIOS, color=INK)
    ax.invert_yaxis()
    ax.grid(axis="x", color=GRID)
    ax.set_xlabel("Seconds", color=MUTED)
    ax.legend(loc="lower left", bbox_to_anchor=(0, 1), ncols=len(libraries), frameon=False, labelcolor=INK)
    fig.savefig(DATA_DIR / "performance_comparison.png", dpi=150)


def draw_history() -> None:
    with HISTORY.open(newline="") as file:
        rows = list(csv.DictReader(file))
    ratios = {}
    for raw, toolbox in zip(rows[::2], rows[1::2], strict=True):
        version = f"{toolbox['MAJOR']}.{toolbox['MINOR']}.{toolbox['PATCH']}"
        ratios[version] = float(toolbox["Average Performance (seconds)"]) / float(raw["Average Performance (seconds)"])
    fig, ax = plt.subplots(figsize=(9, 4), layout="constrained")
    ax.plot(list(ratios), list(ratios.values()), color=SERIES[0], linewidth=2, marker="o", markersize=8)
    for i, ratio in enumerate(ratios.values()):
        ax.annotate(f"{ratio:.2f}x", (i, ratio), (0, 9), textcoords="offset points", ha="center", color=MUTED)
    ax.axhline(1, color=MUTED, linewidth=1)
    ax.annotate("MuJoCo", (0, 1), (0, 5), textcoords="offset points", color=MUTED)
    style(ax, "Toolbox time relative to MuJoCo, humanoid without video (lower is better)")
    ax.set_ylim(0, max(ratios.values()) * 1.15)
    ax.grid(axis="y", color=GRID)
    ax.set_xlabel("Toolbox version", color=MUTED)
    fig.savefig(DATA_DIR / "performance_over_time.png", dpi=150)


if __name__ == "__main__":
    release = f"MuJoCo Toolbox v{mjtb.__version__}"
    label = sys.argv[1] if len(sys.argv) > 1 else release
    mpl.rcParams.update({"figure.facecolor": SURFACE, "axes.facecolor": SURFACE})
    measured = measure(label)
    if label == release:
        append_history(measured, label)
    combined = load_results() | measured
    save_results(combined)
    print_table(combined)
    draw_comparison(combined)
    draw_history()
