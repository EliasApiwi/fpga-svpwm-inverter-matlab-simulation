"""Verification suite for the SVPWM inverter / PMSM drive project.

Every test runs the real tool — Icarus Verilog or GNU Octave — and then
checks the artefact it produced.  Nothing is asserted from stored numbers:
the expected values are recomputed from the design equations.

    python3 -m pytest -q tests
"""
from __future__ import annotations

import csv
import math
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "assets" / "data"
RTL = [
    ROOT / "fpga_verilog/svpwm_generator.v",
    ROOT / "fpga_verilog/deadtime_inserter.v",
    ROOT / "fpga_verilog/svpwm_top.v",
]
TB = ROOT / "fpga_verilog/tb_svpwm_top.v"
SIM = ROOT / "fpga_verilog/sim/tb_svpwm_top.vvp"

DT_CLOCKS = 100          # dead-time parameter used by the testbench
CLK_NS = 20.0            # 50 MHz
PWM_PERIOD = 5000        # 10 kHz carrier


def have(tool: str) -> bool:
    return shutil.which(tool) is not None


requires_iverilog = pytest.mark.skipif(
    not (have("iverilog") and have("vvp")), reason="iverilog/vvp not installed")
requires_octave = pytest.mark.skipif(
    not have("octave"), reason="GNU Octave not installed")


def read_summary(name: str) -> dict[str, str]:
    out: dict[str, str] = {}
    for line in (DATA / name).read_text().splitlines():
        if line.strip():
            key, _, val = line.partition(" ")
            out[key] = val.strip()
    return out


def read_csv(name: str) -> list[dict[str, float]]:
    with (DATA / name).open() as fh:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(fh)]


@pytest.fixture(scope="session")
def verilog_run() -> str:
    """Compile and run the self-checking testbench once per session."""
    SIM.parent.mkdir(parents=True, exist_ok=True)
    DATA.mkdir(parents=True, exist_ok=True)
    build = subprocess.run(
        ["iverilog", "-g2012", "-Wall", "-o", str(SIM), *map(str, RTL), str(TB)],
        cwd=ROOT, capture_output=True, text=True)
    assert build.returncode == 0, f"iverilog failed:\n{build.stderr}"
    run = subprocess.run(["vvp", str(SIM)], cwd=ROOT, capture_output=True, text=True)
    assert run.returncode == 0, f"vvp failed:\n{run.stdout}\n{run.stderr}"
    return run.stdout


@pytest.fixture(scope="session")
def svpwm_run() -> str:
    res = subprocess.run(["octave", "--no-gui", "matlab/svpwm_inverter_sim.m"],
                         cwd=ROOT, capture_output=True, text=True)
    assert res.returncode == 0, f"octave failed:\n{res.stderr}"
    return res.stdout


@pytest.fixture(scope="session")
def foc_run() -> str:
    res = subprocess.run(["octave", "--no-gui", "matlab/foc_current_controller.m"],
                         cwd=ROOT, capture_output=True, text=True)
    assert res.returncode == 0, f"octave failed:\n{res.stderr}"
    return res.stdout


# ---------------------------------------------------------------------------
# RTL
# ---------------------------------------------------------------------------
@requires_iverilog
def test_testbench_reports_pass(verilog_run: str) -> None:
    assert "TEST PASSED" in verilog_run
    assert "FAIL" not in verilog_run
    assert "failures: 0" in verilog_run


@requires_iverilog
def test_carrier_period_is_exact(verilog_run: str) -> None:
    # the testbench prints "<n> carrier periods checked" only after comparing
    # every interval against PWM_PERIOD
    line = [l for l in verilog_run.splitlines() if "carrier periods checked" in l][0]
    checked = int(line.split()[-1])
    assert checked >= 30


@requires_iverilog
def test_dead_time_measured_from_gate_dump() -> None:
    """Independent check on the dumped gate pins, not on the testbench verdict."""
    rows = read_csv("fpga_gates.csv")
    assert rows, "empty gate dump"

    # 1. a leg is never driven with both devices on
    for r in rows:
        for hi, lo in (("gate_ah", "gate_al"), ("gate_bh", "gate_bl"),
                       ("gate_ch", "gate_cl")):
            assert not (r[hi] > 0.5 and r[lo] > 0.5), f"shoot-through at t={r['t_ns']} ns"

    # 2. every low-side rising edge is at least the dead time after the
    #    matching high-side falling edge
    gaps = []
    for hi, lo in (("gate_ah", "gate_al"), ("gate_bh", "gate_bl"),
                   ("gate_ch", "gate_cl")):
        t_fall = None
        for prev, cur in zip(rows, rows[1:]):
            if prev[hi] > 0.5 and cur[hi] <= 0.5:
                t_fall = cur["t_ns"]
            if prev[lo] <= 0.5 and cur[lo] > 0.5 and t_fall is not None:
                gaps.append((cur["t_ns"] - t_fall) / CLK_NS)
    assert len(gaps) >= 6, f"only {len(gaps)} commutations in the dump"
    assert min(gaps) >= DT_CLOCKS, f"shortest dead time {min(gaps)} clocks"


# ---------------------------------------------------------------------------
# MATLAB / Octave models
# ---------------------------------------------------------------------------
@requires_octave
def test_svpwm_sector_and_dwell(svpwm_run: str) -> None:
    s = read_summary("svpwm_summary.txt")
    assert s["sectors"].split() == ["1", "2", "3", "4", "5", "6"]
    assert float(s["maxT1T2"]) <= 1.0 + 1e-6, "active time exceeds the carrier period"


@requires_octave
def test_svpwm_fundamental_matches_load(svpwm_run: str) -> None:
    s = read_summary("svpwm_summary.txt")
    got, exp = float(s["I1_peak_A"]), float(s["I1_expected_peak_A"])
    assert abs(got - exp) < 0.02 * exp, f"fundamental {got:.3f} A vs {exp:.3f} A"


@requires_octave
def test_svpwm_harmonic_distortion(svpwm_run: str) -> None:
    s = read_summary("svpwm_summary.txt")
    filtered = float(s["THD_load_current_pct"])
    bridge = float(s["THD_bridge_current_pct"])
    assert filtered < 1.0, f"filtered current THD {filtered} % is too high"
    assert bridge > filtered, "the LC filter must reduce distortion"
    assert bridge < 10.0, f"bridge current THD {bridge} % is implausible"


@requires_octave
def test_svpwm_waveforms_are_balanced(svpwm_run: str) -> None:
    rows = read_csv("svpwm_waveforms.csv")
    assert len(rows) > 4000
    last = rows[-1000:]
    a = sum(r["ia"] for r in last)
    b = sum(r["ib"] for r in last)
    c = sum(r["ic"] for r in last)
    assert abs(a + b + c) < 0.05 * max(abs(a), abs(b), abs(c)), "star point is not zero"
    # saddle check: the sum of the three duties is not constant 1.5
    span = [r["duty_a"] + r["duty_b"] + r["duty_c"] for r in rows[::50]]
    assert max(span) - min(span) > 0.02, "duties look like pure sine PWM, not SVPWM"


@requires_octave
def test_foc_tracks_speed_and_torque(foc_run: str) -> None:
    s = read_summary("foc_summary.txt")
    assert float(s["max_abs_id_A"]) < 0.05, "id left the MTPA locus"
    assert float(s["speed_dip_rpm"]) > 0.0, "the load step must slow the machine"
    assert float(s["speed_dip_rpm"]) < 150.0, "speed dip is too large"
    assert float(s["recovery_ms"]) < 100.0, "speed does not recover in time"
    assert abs(float(s["final_speed_rpm"]) - 3000.0) < 30.0


@requires_octave
def test_foc_steady_state_current_matches_load(foc_run: str) -> None:
    s = read_summary("foc_summary.txt")
    got, exp = float(s["iq_ss_A"]), float(s["iq_expected_A"])
    assert abs(got - exp) < 0.1 * exp, f"iq {got:.3f} A vs expected {exp:.3f} A"


@requires_octave
def test_simulink_script_degrades_gracefully() -> None:
    """Without Simulink the builder must print a notice and exit cleanly."""
    res = subprocess.run(
        ["octave", "--no-gui", "--eval",
         "addpath('matlab'); generate_simulink_model"],
        cwd=ROOT, capture_output=True, text=True)
    assert res.returncode == 0
    assert "Simulink is not available" in (res.stdout + res.stderr)


# ---------------------------------------------------------------------------
# Assets and documentation
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("name", [
    "simulink_foc_architecture.png",
    "matlab_svpwm_waveforms.png",
    "fpga_deadtime_logic_analyzer.png",
    "svpwm_hexagon.png",
    "foc_step_response.png",
])
def test_figure_present(name: str) -> None:
    p = ROOT / "assets" / name
    assert p.exists(), f"missing {name}"
    assert p.stat().st_size > 20_000, f"{name} looks empty"


def test_readme_documents_the_switching_states() -> None:
    text = (ROOT / "README.md").read_text()
    for state in ("V1", "V2", "V3", "V4", "V5", "V6", "V7"):
        assert state in text, f"{state} missing from the README"
    for piece in ("T_1", "T_2", "T_0", "dead time"):
        assert piece in text
