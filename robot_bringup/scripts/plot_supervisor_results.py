#!/usr/bin/env python3

import csv
import math
import re
import statistics
from pathlib import Path

import matplotlib.pyplot as plt


# ============================================================
# PATHS
# ============================================================

# Repository root, derived from this script's own location:
#   <repo>/robot_bringup/scripts/plot_supervisor_results.py
REPO_ROOT = Path(__file__).resolve().parents[2]

SUMMARY = REPO_ROOT / "results/final/trial_summary.csv"

OUT = REPO_ROOT / "results/final/charts"

OUT.mkdir(parents=True, exist_ok=True)


# ============================================================
# HELPERS
# ============================================================

def number(value):
    """Convert CSV value to a finite float."""
    try:
        x = float(value)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def trial_number(trial_id):
    """Extract trial number from A_01, B_02, etc."""
    match = re.search(r"(\d+)$", str(trial_id))
    if not match:
        return 999
    return int(match.group(1))


# ============================================================
# LOAD SUMMARY
# ============================================================

with SUMMARY.open(newline="") as f:
    rows = list(csv.DictReader(f))


reference = sorted(
    [r for r in rows if r["condition"] == "reference"],
    key=lambda r: trial_number(r["trial_id"]),
)

intervention = sorted(
    [r for r in rows if r["condition"] == "intervention"],
    key=lambda r: trial_number(r["trial_id"]),
)


A = [
    (
        trial_number(r["trial_id"]),
        number(r["mission_completion_time_s"]),
    )
    for r in reference
]

B = [
    (
        trial_number(r["trial_id"]),
        number(r["mission_completion_time_s"]),
    )
    for r in intervention
]

A = [(n, v) for n, v in A if v is not None]
B = [(n, v) for n, v in B if v is not None]


if len(A) != 20 or len(B) != 20:
    raise RuntimeError(
        f"Expected 20 Reference and 20 Intervention trials. "
        f"Found A={len(A)}, B={len(B)}"
    )


A_trials = [n for n, _ in A]
B_trials = [n for n, _ in B]

A_values = [v for _, v in A]
B_values = [v for _, v in B]


# ============================================================
# STATISTICS
# ============================================================

A_mean = statistics.mean(A_values)
B_mean = statistics.mean(B_values)

A_sd = statistics.stdev(A_values)
B_sd = statistics.stdev(B_values)

overhead_s = B_mean - A_mean
overhead_pct = (overhead_s / A_mean) * 100


print()
print("===== MISSION COMPLETION RESULTS =====")
print(
    f"Reference (A):    {A_mean:.2f} ± {A_sd:.2f} s "
    f"(n={len(A_values)})"
)
print(
    f"Intervention (B): {B_mean:.2f} ± {B_sd:.2f} s "
    f"(n={len(B_values)})"
)
print(f"Difference:       +{overhead_s:.2f} s")
print(f"Overhead:         +{overhead_pct:.1f}%")
print()


# ============================================================
# COMMON FIGURE SETTINGS
# ============================================================

plt.rcParams.update({
    "font.size": 12,
    "axes.titlesize": 15,
    "axes.labelsize": 13,
    "legend.fontsize": 11,
    "xtick.labelsize": 10,
    "ytick.labelsize": 10,
})


# ============================================================
# FIGURE 1
# BAR CHART: MEAN MISSION COMPLETION TIME
# ============================================================

fig, ax = plt.subplots(figsize=(8, 6))

labels = ["Reference (A)", "Manual Intervention (B)"]
means = [A_mean, B_mean]
errors = [A_sd, B_sd]

bars = ax.bar(
    labels,
    means,
    yerr=errors,
    capsize=8,
    width=0.55,
)

ax.set_ylabel("Mission Completion Time (s)")
ax.set_title("Mission Completion Time by Experimental Condition")
ax.grid(axis="y", linestyle="--", alpha=0.4)
ax.set_axisbelow(True)

# Start at zero so bar lengths are not visually exaggerated.
ax.set_ylim(0, max(means) * 1.22)

for bar, mean, sd in zip(bars, means, errors):
    ax.text(
        bar.get_x() + bar.get_width() / 2,
        mean + sd + 8,
        f"{mean:.2f} ± {sd:.2f} s",
        ha="center",
        va="bottom",
        fontsize=11,
        fontweight="bold",
    )

ax.text(
    0.5,
    max(means) * 1.13,
    f"Intervention overhead: +{overhead_s:.2f} s ({overhead_pct:.1f}%)",
    ha="center",
    fontsize=11,
)

fig.tight_layout()

png1 = OUT / "01_mission_completion_bar.png"
svg1 = OUT / "01_mission_completion_bar.svg"

fig.savefig(png1, dpi=300, bbox_inches="tight")
fig.savefig(svg1, bbox_inches="tight")
plt.close(fig)


# ============================================================
# FIGURE 2
# DIRECT A vs B COMPARISON ACROSS ALL 20 TRIALS
# ============================================================

fig, ax = plt.subplots(figsize=(11, 6))

ax.plot(
    A_trials,
    A_values,
    marker="o",
    linewidth=2,
    markersize=6,
    label=f"Reference (A), mean = {A_mean:.2f} s",
)

ax.plot(
    B_trials,
    B_values,
    marker="s",
    linewidth=2,
    markersize=6,
    label=f"Manual Intervention (B), mean = {B_mean:.2f} s",
)

# Mean reference lines
ax.axhline(
    A_mean,
    linestyle="--",
    linewidth=1.2,
    alpha=0.6,
)

ax.axhline(
    B_mean,
    linestyle="--",
    linewidth=1.2,
    alpha=0.6,
)

ax.set_xlabel("Trial Number")
ax.set_ylabel("Mission Completion Time (s)")
ax.set_title(
    "Direct Comparison of Mission Completion Time Across 20 Trials"
)

ax.set_xticks(range(1, 21))
ax.grid(True, linestyle="--", alpha=0.35)
ax.set_axisbelow(True)
ax.legend()

fig.tight_layout()

png2 = OUT / "02_mission_completion_trials.png"
svg2 = OUT / "02_mission_completion_trials.svg"

fig.savefig(png2, dpi=300, bbox_inches="tight")
fig.savefig(svg2, bbox_inches="tight")
plt.close(fig)


# ============================================================
# DONE
# ============================================================

print("===== CHARTS GENERATED =====")
print(png1)
print(svg1)
print(png2)
print(svg2)
