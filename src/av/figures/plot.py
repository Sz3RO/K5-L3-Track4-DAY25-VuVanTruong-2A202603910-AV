"""Bonus figures for the AV report, drawn only from results/*.csv (run from src/av/: python figures/plot.py).

1. delay_cte.png  experiment A: CTE rms vs actuator delay, one line per steering law, one panel per speed.
                  A hollow marker = the run did not complete (off_road); its CTE rms covers only the part driven.
2. eval_delay.png experiment B: median CTE rms and completed runs vs delay on the eval seeds, with and
                  without the safety filter.
"""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE.parent / "results"


def read(name):
    with open(RES / name, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def label(r):
    if r["kind"] == "mpc" and r["comp_delay"] not in ("", "0"):
        return "MPC + bù trễ"
    return {"pure_pursuit": "Pure pursuit", "stanley": "Stanley", "mpc": "MPC (không bù trễ)"}[r["kind"]]


def fig_delay():
    rows = read("delay_sweep.csv")
    speeds = sorted({float(r["v_set"]) for r in rows})
    labels = ["Pure pursuit", "Stanley", "MPC (không bù trễ)", "MPC + bù trễ"]
    colors = dict(zip(labels, ["#2e548a", "#c83538", "#2f8f5b", "#e0a020"]))
    fig, axes = plt.subplots(1, len(speeds), figsize=(13, 4), sharey=True)
    for ax, v in zip(axes, speeds):
        for lab in labels:
            pts = sorted((float(r["delay"]), float(r["cte_rms"]), r["completed"] == "1")
                         for r in rows if float(r["v_set"]) == v and label(r) == lab)
            if not pts:
                continue
            x, y, ok = map(np.array, zip(*pts))
            ax.plot(x, y, "-", color=colors[lab], label=lab, lw=1.6)
            ax.scatter(x[ok], y[ok], color=colors[lab], s=28, zorder=3)
            ax.scatter(x[~ok], y[~ok], facecolors="white", edgecolors=colors[lab], s=46, zorder=3, lw=1.6)
        ax.set_title(f"v_set = {v:.0f} m/s, đường trống")
        ax.set_xlabel("Trễ actuator τ (s)")
        ax.set_xticks([0.0, 0.1, 0.2, 0.3])
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("CTE rms (m)")
    axes[0].legend(fontsize=8, loc="upper left")
    fig.suptitle("TN A · CTE rms theo trễ actuator (chấm rỗng = không hoàn thành, off_road)")
    fig.tight_layout()
    fig.savefig(HERE / "delay_cte.png", dpi=110)


def fig_eval():
    rows = read("eval.csv")
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.8))
    for safe, col, lab in (("0", "#c83538", "Controller"), ("1", "#2f8f5b", "Controller + safety filter")):
        ds = sorted({float(r["delay"]) for r in rows if r["safety"] == safe})
        if not ds:
            continue
        med = [np.median([float(r["cte_rms"]) for r in rows if r["safety"] == safe and float(r["delay"]) == d]) for d in ds]
        done = [sum(r["completed"] == "1" for r in rows if r["safety"] == safe and float(r["delay"]) == d) for d in ds]
        a1.plot(ds, med, "o-", color=col, label=lab)
        a2.plot(ds, done, "o-", color=col, label=lab)
    a1.axhline(0.30, color="grey", ls="--", lw=1, label="ngưỡng 0,30 m (trễ 0)")
    a1.set_ylabel("CTE rms trung vị (m)")
    a2.set_ylabel("Số seed hoàn thành / 4")
    a2.set_ylim(-0.2, 4.2)
    for a in (a1, a2):
        a.set_xlabel("Trễ actuator τ (s)")
        a.set_xticks([0.0, 0.1, 0.2, 0.3])
        a.grid(alpha=0.3)
        a.legend(fontsize=8)
    fig.suptitle("TN B · tham số chọn ở trễ 0,1 s, báo trên 4 seed eval")
    fig.tight_layout()
    fig.savefig(HERE / "eval_delay.png", dpi=110)


if __name__ == "__main__":
    fig_delay()
    fig_eval()
    print("đã ghi", HERE / "delay_cte.png", "và", HERE / "eval_delay.png")
