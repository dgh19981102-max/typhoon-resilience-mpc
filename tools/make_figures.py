"""Publication-style figures from exported MATLAB/Octave time series.

Usage:  python tools/make_figures.py   (run from repository root)
Input:  results/timeseries/*.csv  (written by tools/export_timeseries.m)
Output: docs/figures/*.png
"""
import os
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TS = os.path.join(ROOT, "results", "timeseries")
OUT = os.path.join(ROOT, "docs", "figures")
os.makedirs(OUT, exist_ok=True)

TEAL, BLUE, GREY = "#1f6f7a", "#5b8fc7", "#9a9a9a"
COLORS = [GREY, BLUE, TEAL]
STYLES = ["--", "-.", "-"]
NAMES = ["S1 Conventional crews", "S2 Multi-resource + heuristic", "S3 Multi-resource + MPC"]

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 9,
    "axes.facecolor": "#fbfaf6", "figure.facecolor": "white",
    "axes.edgecolor": "#c9c9c9", "axes.grid": True, "grid.color": "#e3e1dc",
    "grid.linestyle": "--", "axes.titlesize": 9.5, "axes.labelsize": 9,
    "axes.spines.top": False, "axes.spines.right": False, "axes.axisbelow": True,
})

def ts(s, j):
    return np.loadtxt(os.path.join(TS, f"ts_s{s}_{j}.csv"), delimiter=",")

def ens(d, col):
    return np.sum(100 - d[:, col]) * 0.5

# ---------------- Figure 1: resilience overview ----------------
fig, ax = plt.subplots(1, 3, figsize=(12, 3.6))
for j in range(3):
    d = ts(2, j + 1)
    ax[0].plot(d[:, 0], d[:, 1], STYLES[j], color=COLORS[j], lw=2 if j == 2 else 1.5, label=NAMES[j])
    ax[1].plot(d[:, 0], d[:, 2], STYLES[j], color=COLORS[j], lw=2 if j == 2 else 1.5)
ax[0].set(title="Severe typhoon · total load supplied (%)", xlabel="Time t (h)", ylim=(70, 101.5), xlim=(0, 36))
ax[1].set(title="Severe typhoon · critical (level-1) load (%)", xlabel="Time t (h)", ylim=(70, 101.5), xlim=(0, 36))
ax[0].legend(loc="lower right", fontsize=7.5, frameon=False)

metrics = np.loadtxt(os.path.join(ROOT, "results", "metrics.csv"), delimiter=",", skiprows=1)
w = 0.26
for j in range(3):
    vals = [metrics[(metrics[:, 0] == s) & (metrics[:, 1] == j + 1), 3][0] / 1000 for s in (1, 2)]
    ax[2].bar(np.arange(2) + (j - 1) * w, vals, w, color=COLORS[j], label=NAMES[j].split(" ")[0])
    for x, v in zip(np.arange(2) + (j - 1) * w, vals):
        ax[2].text(x, v + 0.8, f"{v:.1f}", ha="center", fontsize=7)
ax[2].set_xticks([0, 1], ["Moderate (9 faults)", "Severe (17 faults)"])
ax[2].set(title="Weighted energy not supplied (×10³)")
ax[2].legend(fontsize=7.5, frameon=False)
fig.suptitle("Typhoon Restoration: Conventional Crews vs. Multi-Resource MPC (IEEE 69-bus)", fontsize=11)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig_overview.png"), dpi=180)
plt.close(fig)

# ---------------- Figure 2: operations (Gantt + hazard) ----------------
G = np.loadtxt(os.path.join(TS, "gantt_s2.csv"), delimiter=",")
names = [l.strip() for l in open(os.path.join(TS, "rnames_s2.txt"))]
names = [n.replace("CREW", "Crew").replace("ROBOT", "Robot").replace("UAV", "UAV") for n in names]
cmap = {1: "#8fb8de", 2: TEAL, 3: "#e8a33d", 4: "#c8c8c8", 5: "#b39ddb"}
fig, ax = plt.subplots(1, 2, figsize=(12, 3.6), gridspec_kw={"width_ratios": [2, 1]})
for row in G:
    rid, t, code = int(row[0]), row[1], int(row[2])
    if code in cmap:
        ax[0].barh(rid, 0.5, left=t, height=0.62, color=cmap[code], lw=0)
ax[0].set_yticks(range(1, len(names) + 1), names)
ax[0].set(xlim=(0, 36), xlabel="Time t (h)", title="S3 · resource schedule under the severe typhoon")
ax[0].legend(handles=[Patch(color=cmap[k], label=l) for k, l in
                      [(1, "travel"), (2, "work / inspect"), (3, "wind hold"), (4, "crew rest"), (5, "UAV return")]],
             ncol=5, fontsize=7.5, frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.18))
W = np.loadtxt(os.path.join(TS, "wind.csv"), delimiter=",")
ax[1].plot(W[:, 0], W[:, 2], color=TEAL, lw=2, label="mean wind at lines")
for lim, lab, xl in [(10.7, "robot", 17.5), (12, "UAV", 22.5), (13.8, "crew", 27.5)]:
    ax[1].axhline(lim, color="#b0b0b0", lw=0.8, ls=":")
    ax[1].text(xl, lim + 0.3, lab, ha="center", fontsize=7, color="#707070")
d = ts(2, 3); d1 = ts(2, 1)
a2 = ax[1].twinx()
a2.step(d1[:, 0], d1[:, 4], where="post", color=GREY, ls="--", lw=1.3, label="open faults · S1")
a2.step(d[:, 0], d[:, 4], where="post", color="#c0504d", lw=1.5, label="open faults · S3")
a2.set_ylabel("Open faults"); a2.grid(False); a2.spines["top"].set_visible(False)
ax[1].set(xlim=(0, 36), xlabel="Time t (h)", ylabel="Wind speed (m/s)", title="Hazard window & fault backlog")
h1, l1 = ax[1].get_legend_handles_labels(); h2, l2 = a2.get_legend_handles_labels()
ax[1].legend(h1 + h2, l1 + l2, fontsize=7, frameon=False, loc="upper right", bbox_to_anchor=(1, 0.88))
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig_operations.png"), dpi=180)
plt.close(fig)

# ---------------- Figure 3: storage ----------------
fig, ax = plt.subplots(1, 2, figsize=(12, 3.2))
for j, lab in [(0, "S2 heuristic"), (2, "S3 MPC")]:
    d = ts(2, j + 1)
    ax[0 if j == 0 else 1].plot(d[:, 0], d[:, 5], color=TEAL, lw=1.8, label="MESS-1")
    ax[0 if j == 0 else 1].plot(d[:, 0], d[:, 6], color=BLUE, lw=1.8, label="MESS-2")
    for k in range(7, d.shape[1]):
        ax[0 if j == 0 else 1].plot(d[:, 0], d[:, k], color=GREY, lw=1, ls="--", label="fixed ESS" if k == 7 else None)
ax[0].set(title="S2 · rule-based mobile storage (SOC %)", xlabel="Time t (h)", xlim=(0, 36), ylim=(0, 100))
ax[1].set(title="S3 · time-space-network MPC (SOC %)", xlabel="Time t (h)", xlim=(0, 36), ylim=(0, 100))
ax[1].legend(fontsize=7.5, frameon=False, loc="lower right")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig_storage.png"), dpi=180)
plt.close(fig)
print("figures written to", OUT)
