#!/usr/bin/env python3
"""Render the figures in assets/ from the real simulation data.

Nothing here is hand-drawn: every curve comes from a file produced by
matlab/svpwm_inverter_sim.m, matlab/foc_current_controller.m or
fpga_verilog/tb_svpwm_top.v (CSV dump of the simulated gate pins).

    python3 scripts/generate_assets.py [--outdir assets]

Figures
    simulink_foc_architecture.png   FOC cascade block diagram
    matlab_svpwm_waveforms.png      duty cycles, sector, currents, spectrum
    svpwm_hexagon.png               space-vector hexagon, V0..V7
    fpga_deadtime_logic_analyzer.png simulated gate drive, dead time
    foc_step_response.png           speed and iq step-load response
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Circle
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
DATA = ROOT / "assets" / "data"

# MATLAB default colour order
C = ["#0072BD", "#D95319", "#EDB120", "#7E2F8E", "#77AC30", "#4DBEEE", "#A2142F"]

plt.rcParams.update({
    "figure.facecolor": "white",
    "axes.facecolor": "white",
    "axes.edgecolor": "#333333",
    "axes.grid": True,
    "grid.color": "#d9d9d9",
    "grid.linewidth": 0.6,
    "font.family": "DejaVu Sans",
    "font.size": 9,
    "axes.titlesize": 10,
    "axes.titleweight": "bold",
    "axes.labelsize": 9,
    "savefig.dpi": 160,
    "savefig.bbox": "tight",
})


def read_csv(name: str) -> dict[str, np.ndarray]:
    path = DATA / name
    if not path.exists():
        raise SystemExit(f"missing {path}: run `make matlab` and `make sim` first")
    with path.open() as fh:
        rows = list(csv.reader(fh))
    head, body = rows[0], rows[1:]
    cols = {h: np.array([float(r[i]) for r in body]) for i, h in enumerate(head)}
    return cols


def read_summary(name: str) -> dict[str, str]:
    out: dict[str, str] = {}
    for line in (DATA / name).read_text().splitlines():
        if not line.strip():
            continue
        key, _, val = line.partition(" ")
        out[key] = val.strip()
    return out


# ---------------------------------------------------------------------------
# 1. FOC cascade block diagram
# ---------------------------------------------------------------------------
def fig_architecture(out: Path) -> Path:
    """FOC cascade drawn as a two-row schematic: forward path on top,
    measurement and Park/Clarke feedback on the return path."""
    fig, ax = plt.subplots(figsize=(14.0, 6.6))
    ax.set_xlim(0, 158)
    ax.set_ylim(8, 64)
    ax.axis("off")

    def block(x, y, w, h, text, fc="#eef4fb", ec=C[0], fs=8.0):
        ax.add_patch(FancyBboxPatch((x, y), w, h,
                                    boxstyle="round,pad=0.25,rounding_size=1.0",
                                    linewidth=1.2, edgecolor=ec, facecolor=fc, zorder=3))
        ax.text(x + w / 2, y + h / 2, text, ha="center", va="center",
                fontsize=fs, zorder=6)

    def arrow(x1, y1, x2, y2, color="#333333", ls="-", lw=1.2):
        ax.add_patch(FancyArrowPatch((x1, y1), (x2, y2), arrowstyle="-|>",
                                     mutation_scale=11, linewidth=lw, color=color,
                                     linestyle=ls, shrinkA=0, shrinkB=0, zorder=2))

    def label(x, y, text, color="#555555", fs=7.2):
        ax.text(x, y, text, ha="center", va="center", fontsize=fs, color=color, zorder=7)

    # forward path, top row
    block(2,   44, 18, 14, "speed ref\n$\\omega^*$ = 3000 rpm", fc="#f4f4f4", ec="#666666")
    block(24,  44, 18, 14, "speed PI\n$K_p=J\\omega_c$\n$K_i=K_p\\omega_c/3$",
          fc="#fdf1e7", ec=C[1])
    block(46,  44, 18, 14, "$i_q{}^{*}$ limit $\\pm8$ A\n$i_d{}^{*}=0$\nMTPA ($L_d=L_q$)",
          fc="#fdf1e7", ec=C[1])
    block(68,  44, 18, 14, "d/q current PI\n500 Hz\n+ decoupling\n+ $V_{max}$", fc="#eef4fb", ec=C[0], fs=7.6)
    block(90,  44, 18, 14, "inverse Park\n$\\theta_e$", fc="#eaf5ea", ec=C[4])
    block(112, 44, 18, 14, "SVPWM\n$T_1,T_2,T_0$\n10 kHz", fc="#eaf5ea", ec=C[4])
    block(134, 44, 18, 14, "2-level\nIGBT bridge\n$t_d$ = 2 $\\mu$s", fc="#f3ecf6", ec=C[3], fs=7.6)

    # measurement row
    block(134, 12, 18, 12, "PMSM\n$L_d$, $L_q$, $\\psi_f$", fc="#f3ecf6", ec=C[3], fs=7.8)
    block(68,  12, 18, 12, "Clarke / Park\n$\\theta_e$", fc="#efe9f6", ec=C[3], fs=7.8)

    for x in (20, 42, 64, 86, 108, 130):          # forward connections
        arrow(x, 51, x + 4, 51)

    label(23, 41.0, "$i_q^*$")
    label(45, 41.0, "$i_d^*$ = 0")

    arrow(143, 44, 143, 24)                        # bridge -> machine
    arrow(134, 18, 86, 18)                         # machine -> Clarke/Park
    arrow(86, 18, 70, 18, ls="-")                  # (same line, drawn once)
    arrow(77, 24, 77, 44)                          # measurement -> current loop

    # rotor angle feeds the inverse Park and both transforms
    arrow(139, 24, 101, 44, color=C[6], ls="--")

    label(110, 20.6, "$i_{abc}$", C[6])
    label(120, 33.0, "$\\theta_e$", C[6])

    ax.text(79, 10.5, "outer loop 6 Hz  |  inner loop 500 Hz  |  carrier 10 kHz  |  "
                     "control step 100 $\\mu$s  |  $V_{dc}$ = 400 V",
            ha="center", fontsize=7.6, color="#555555")
    ax.set_title("Field-oriented control cascade — matlab/foc_current_controller.m "
                 "(same structure as generate_simulink_model.m)",
                 fontsize=11, pad=10)

    p = out / "simulink_foc_architecture.png"
    fig.savefig(p)
    plt.close(fig)
    return p


# ---------------------------------------------------------------------------
# 2. MATLAB-style scope figure: duties, sector, currents, spectrum
# ---------------------------------------------------------------------------
def fig_waveforms(out: Path) -> Path:
    w = read_csv("svpwm_waveforms.csv")
    s = read_csv("svpwm_spectrum.csv")
    sm = read_summary("svpwm_summary.txt")

    fig, axs = plt.subplots(2, 2, figsize=(11.0, 6.4))

    # (a) saddle-shaped duties
    ax = axs[0, 0]
    ax.plot(w["t_ms"], w["duty_a"], color=C[0], lw=1.4, label="d_a")
    ax.plot(w["t_ms"], w["duty_b"], color=C[1], lw=1.4, label="d_b")
    ax.plot(w["t_ms"], w["duty_c"], color=C[2], lw=1.4, label="d_c")
    ax.set_xlim(0, 40)
    ax.set_ylim(0, 1)
    ax.set_xlabel("time [ms]")
    ax.set_ylabel("duty cycle")
    ax.set_title("(a) SVPWM leg duties — saddle/third-harmonic shape")
    ax.legend(loc="upper right", ncol=3, fontsize=8, framealpha=0.9)

    # (b) sector
    ax = axs[0, 1]
    ax.step(w["t_ms"], w["sector"], where="post", color=C[3], lw=1.6)
    ax.set_xlim(0, 40)
    ax.set_ylim(0.5, 6.5)
    ax.set_yticks([1, 2, 3, 4, 5, 6])
    ax.set_xlabel("time [ms]")
    ax.set_ylabel("sector")
    ax.set_title("(b) sector identification — 1 to 6 over one 50 Hz cycle")

    # (c) currents
    ax = axs[1, 0]
    ax.plot(w["t_ms"], w["ia"], color=C[0], lw=1.3, label="i_a")
    ax.plot(w["t_ms"], w["ib"], color=C[1], lw=1.3, label="i_b")
    ax.plot(w["t_ms"], w["ic"], color=C[2], lw=1.3, label="i_c")
    ax.set_xlim(0, 40)
    ax.set_xlabel("time [ms]")
    ax.set_ylabel("load current [A]")
    ax.set_title("(c) balanced load currents after the LC filter")
    ax.legend(loc="upper right", ncol=3, fontsize=8, framealpha=0.9)

    # (d) spectrum
    ax = axs[1, 1]
    f = s["freq_hz"] / 1e3
    ax.semilogy(f, np.maximum(s["current_a"], 1e-9), color=C[0], lw=1.0)
    thd = float(sm.get("THD_load_current_pct", "nan"))
    ax.set_xlim(0, 20)
    ax.set_xlabel("frequency [kHz]")
    ax.set_ylabel("current [A, rms]")
    ax.set_title(f"(d) line spectrum — THD {thd:.2f} % to h400 (20 kHz)")
    ax.grid(True, which="both", alpha=0.35)

    fig.suptitle("SVPWM inverter, 400 V DC bus, m = 0.9, 10 kHz carrier — "
                 "matlab/svpwm_inverter_sim.m", fontsize=11, y=1.00)
    fig.tight_layout()
    p = out / "matlab_svpwm_waveforms.png"
    fig.savefig(p)
    plt.close(fig)
    return p


# ---------------------------------------------------------------------------
# 3. Space-vector hexagon
# ---------------------------------------------------------------------------
def fig_hexagon(out: Path) -> Path:
    fig, ax = plt.subplots(figsize=(6.6, 6.0))
    ax.set_aspect("equal")
    ax.grid(False)

    # V_k = 2/3*Vdc*exp(j(k-1)*60deg) for the six active switching states
    states = {
        "V1 (100)": 0, "V2 (110)": 60, "V3 (010)": 120,
        "V4 (011)": 180, "V5 (001)": 240, "V6 (101)": 300,
    }
    for name, ang in states.items():
        a = math.radians(ang)
        x, y = math.cos(a), math.sin(a)
        ax.annotate("", xy=(x, y), xytext=(0, 0),
                    arrowprops=dict(arrowstyle="-|>", color=C[0], lw=1.4, alpha=0.75))
        short, state = name.split(" ")
        ax.text(1.14 * x, 1.14 * y, short + "\n" + state, ha="center", va="center",
                fontsize=8.0, color=C[0], fontweight="bold")

    for k in range(6):
        a = math.radians(60 * k + 30)
        ax.text(0.55 * math.cos(a), 0.55 * math.sin(a), f"S{k+1}", ha="center",
                va="center", fontsize=9, color="#888888")

    ax.add_patch(Circle((0, 0), math.sqrt(3) / 2, fill=False, ls="--", lw=1.0,
                        edgecolor=C[1]))
    ax.annotate("linear limit\ncircle $m=1$", xy=(-0.52, 0.70), xytext=(-1.33, 0.86),
                fontsize=7.2, color=C[1], ha="left", va="center",
                arrowprops=dict(arrowstyle="-|>", color=C[1], lw=0.8))

    hexa = [(math.cos(math.radians(60 * k)), math.sin(math.radians(60 * k)))
            for k in range(7)]
    ax.plot([p[0] for p in hexa], [p[1] for p in hexa], color="#333333", lw=1.2)

    # reference vector at 20 deg with its T1/T2 decomposition
    th = math.radians(20)
    m = 0.90
    r = m * math.sqrt(3) / 2            # in units of 2/3 Vdc
    ref = np.array([r * math.cos(th), r * math.sin(th)])
    ax.annotate("", xy=ref, xytext=(0, 0),
                arrowprops=dict(arrowstyle="-|>", color=C[6], lw=2.2))
    ax.annotate("$\\vec{V}_{ref}$", xy=tuple(ref), xytext=(ref[0] - 0.42, ref[1] + 0.20),
                color=C[6], fontsize=11, fontweight="bold",
                arrowprops=dict(arrowstyle="-", color=C[6], lw=0.8))

    t1 = m * math.sin(math.radians(60) - th)
    t2 = m * math.sin(th)
    ax.annotate("", xy=(t1 * math.cos(0), t1 * math.sin(0)), xytext=(0, 0),
                arrowprops=dict(arrowstyle="-|>", color=C[4], lw=1.6))
    ax.text(t1 / 2, -0.06, "$T_1$", color=C[4], fontsize=9, fontweight="bold")
    a2 = math.radians(60)
    ax.annotate("", xy=(t2 * math.cos(a2), t2 * math.sin(a2)), xytext=(0, 0),
                arrowprops=dict(arrowstyle="-|>", color=C[5], lw=1.6))
    ax.text(t2 * math.cos(a2) + 0.05, t2 * math.sin(a2) + 0.03, "$T_2$",
            color=C[5], fontsize=9, fontweight="bold")

    ax.plot(0, 0, "o", color="#333333", ms=4)
    ax.annotate("V0 (000) / V7 (111)", xy=(0.02, 0.0), xytext=(0.06, -0.13),
                fontsize=7.2, ha="left",
                arrowprops=dict(arrowstyle="-", color="#666666", lw=0.7))

    ax.set_xlim(-1.35, 1.35)
    ax.set_ylim(-1.30, 1.35)
    ax.set_xlabel("$\\alpha$ ($\\times \\frac{2}{3}V_{dc}$)")
    ax.set_ylabel("$\\beta$ ($\\times \\frac{2}{3}V_{dc}$)")
    ax.set_title("Space-vector hexagon, eight switching states\n"
                 "$\\vec{V}=T_1\\vec{V}_k+T_2\\vec{V}_{k+1}+T_0(\\vec{V}_0,\\vec{V}_7)$",
                 fontsize=10)
    p = out / "svpwm_hexagon.png"
    fig.savefig(p)
    plt.close(fig)
    return p


# ---------------------------------------------------------------------------
# 4. Logic-analyser style gate-drive plot from the Verilog run
# ---------------------------------------------------------------------------
def fig_logic_analyzer(out: Path) -> Path:
    g = read_csv("fpga_gates.csv")
    t_us = g["t_ns"] / 1000.0

    names = [("gate_ch", "CH"), ("gate_cl", "CL"),
             ("gate_bh", "BH"), ("gate_bl", "BL"),
             ("gate_ah", "AH"), ("gate_al", "AL")]
    colours = [C[0], C[0], C[1], C[1], C[3], C[3]]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11.0, 6.2),
                                   gridspec_kw={"height_ratios": [1.0, 1.15]})

    def digital(ax, win):
        for i, ((col, label), colour) in enumerate(zip(names, colours)):
            y = len(names) - 1 - i
            v = g[col] * 0.75
            ax.fill_between(t_us, y, y + v, step="post", color=colour, alpha=0.85, lw=0)
            ax.step(t_us, y + v, where="post", color=colour, lw=0.8)
            ax.text(win[0] - (win[1] - win[0]) * 0.012, y + 0.38, label,
                    ha="right", va="center", fontsize=8.5, fontweight="bold")
        ax.set_xlim(*win)
        ax.set_ylim(-0.4, len(names) + 0.2)
        ax.set_yticks([])
        ax.grid(axis="y", visible=False)
        ax.grid(axis="x", alpha=0.4)

    digital(ax1, (0, t_us[-1]))
    ax1.set_title("(a) simulated gate drive, 200 $\\mu$s = two 10 kHz carrier periods")
    ax1.set_xlabel("time [$\\mu$s]")

    # zoom around the first AH falling edge that is followed by AL rising
    ah = g["gate_ah"]
    al = g["gate_al"]
    fall = np.where((ah[:-1] > 0) & (ah[1:] == 0))[0]
    rise = np.where((al[:-1] == 0) & (al[1:] > 0))[0]
    centre, dt_us = None, float("nan")
    for f in fall:
        nxt = rise[rise > f]
        if len(nxt):
            centre = t_us[f]
            dt_us = t_us[nxt[0]] - t_us[f]
            break
    if centre is None:
        centre = t_us[len(t_us) // 2]

    win = (max(0.0, centre - 12.0), centre + 18.0)
    digital(ax2, win)
    ax2.set_title("(b) zoom on a leg-A commutation — dead time measured from the trace")
    ax2.set_xlabel("time [$\\mu$s]")

    if not math.isnan(dt_us):
        ax2.axvspan(centre, centre + dt_us, color="#ffcccc", alpha=0.55, zorder=0)
        ax2.annotate("", xy=(centre, 5.55), xytext=(centre + dt_us, 5.55),
                     arrowprops=dict(arrowstyle="<->", color="#aa0000", lw=1.2))
        ax2.text(centre + dt_us / 2, 5.75,
                 f"t_d = {dt_us*1000:.0f} ns ({dt_us*1000/20:.0f} clk)",
                 ha="center", fontsize=8, color="#aa0000", fontweight="bold")

    fig.suptitle("FPGA gate drive — fpga_verilog/tb_svpwm_top.v, 50 MHz, dead time 100 clocks",
                 fontsize=11)
    fig.tight_layout()
    p = out / "fpga_deadtime_logic_analyzer.png"
    fig.savefig(p)
    plt.close(fig)
    return p


# ---------------------------------------------------------------------------
# 5. FOC step-load response
# ---------------------------------------------------------------------------
def fig_foc(out: Path) -> Path:
    f = read_csv("foc_step_response.csv")
    s = read_summary("foc_summary.txt")

    fig, axs = plt.subplots(2, 1, figsize=(9.5, 6.0), sharex=True,
                            gridspec_kw={"height_ratios": [2, 1.3]})

    ax = axs[0]
    ax.plot(f["t_ms"], f["speed_rpm"], color=C[0], lw=1.6, label="speed")
    ax.plot(f["t_ms"], f["speed_ref_rpm"], color="#777777", lw=1.0, ls="--",
            label="reference")
    ax.set_ylabel("speed [rpm]")
    ax.set_title("PMSM speed under a 0.5 N\u00b7m load step \u2014 PI current control, $i_d$ = 0")
    ax.legend(loc="lower left", fontsize=8)
    dip = s.get("speed_dip_rpm", "")
    rec = s.get("recovery_ms", "")
    ax.text(0.995, 0.06,
            f"dip {dip} rpm   recovery {rec} ms",
            transform=ax.transAxes, ha="right", fontsize=8,
            bbox=dict(boxstyle="round,pad=0.35", fc="#fdf1e7", ec=C[1]))

    ax = axs[1]
    ax.plot(f["t_ms"], f["iq"], color=C[1], lw=1.5, label="$i_q$")
    ax.plot(f["t_ms"], f["iq_ref"], color=C[2], lw=1.0, ls="--", label="$i_q^*$")
    ax.plot(f["t_ms"], f["id"], color=C[0], lw=1.2, label="$i_d$ = 0")
    ax.set_xlabel("time [ms]")
    ax.set_ylabel("current [A]")
    ax.legend(loc="upper left", ncol=3, fontsize=8)
    ax.set_title("currents: $i_q$ tracks the torque demand, $i_d$ stays on the MTPA locus")

    fig.tight_layout()
    p = out / "foc_step_response.png"
    fig.savefig(p)
    plt.close(fig)
    return p


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--outdir", default=str(ROOT / "assets"))
    args = ap.parse_args()
    out = Path(args.outdir)
    out.mkdir(parents=True, exist_ok=True)

    for fn in (fig_architecture, fig_waveforms, fig_hexagon,
               fig_logic_analyzer, fig_foc):
        p = fn(out)
        print(f"wrote {p.relative_to(ROOT)} ({p.stat().st_size/1024:.0f} kB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
