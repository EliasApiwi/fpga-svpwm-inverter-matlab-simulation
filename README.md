[![CI](https://github.com/iliasskjaja/fpga-svpwm-inverter-matlab-simulation/actions/workflows/ci.yml/badge.svg)](https://github.com/iliasskjaja/fpga-svpwm-inverter-matlab-simulation/actions/workflows/ci.yml)

# Space-Vector PWM inverter and PMSM drive — MATLAB/Octave models + Verilog RTL

A complete, executable design package for a three-phase two-level inverter
driven by space-vector PWM (SVPWM), with a field-oriented control (FOC) model
of a surface permanent-magnet synchronous machine and a synthesizable FPGA
implementation of the modulator, the dead-time generator and the gate-drive
trip logic.

Everything in this repository runs: the `.m` files execute under MATLAB or GNU
Octave, the Verilog runs in Icarus Verilog, and every figure in `assets/` is
drawn from data those two tools produced.

![FOC cascade](assets/simulink_foc_architecture.png)

| Item | Value |
|---|---|
| DC bus `V_dc` | 400 V |
| Fundamental output | 50 Hz, modulation index `m = 0.9` |
| Switching (carrier) frequency | 10 kHz |
| FPGA clock | 50 MHz (20 ns) |
| Carrier period | 5000 clocks = 100 µs |
| Dead time | 100 clocks = 2.0 µs |
| Output filter | `L_f = 5 mH`, `C_f = 10 µF` → 712 Hz resonance |
| Bench load | 20 Ω + 20 mH per phase |

## What is verified, and how

| Check | Command | Result in this build |
|---|---|---|
| RTL behaviour, 110 assertions | `make sim` | `TEST PASSED`, 0 failures |
| Carrier period | in the testbench | 39 consecutive periods, each exactly 5000 clocks |
| Dead time on every edge | in the testbench | 120 commutations, 100 clocks measured on each |
| Duty and dwell vs floating point | in the testbench | 12 angles over all six sectors, ≤ 0.3 % of `Ts` |
| Sector sequence | `make matlab` | `1 2 3 4 5 6` over one 50 Hz cycle |
| Fundamental current | `make matlab` | 6.881 A rms vs 6.840 A analytic (0.6 %) |
| Current THD | `make matlab` | 0.23 % after the filter, 2.70 % at the bridge |
| FOC load-step response | `make matlab` | 51.4 rpm dip, 50.2 ms recovery, `|i_d| ≤ 0.001 A` |
| Resource utilisation | `make synth` | 731 LUT, 217 FF, 96 CARRY4 on 7-series (Yosys) |

`make test` runs the whole suite (16 pytest cases) and re-derives every number
above from a fresh simulation.

**Not verified:** nothing was synthesised with Vivado/Quartus, so no
place-and-route, no static timing analysis and no measured `f_max`; the
`generate_simulink_model.m` script has only been syntax-checked under Octave
(no Simulink here); no code ran on hardware.

## Repository layout

```
matlab/
  svpwm_inverter_sim.m      open-loop inverter: SVPWM, bridge, LC filter, FFT/THD
  foc_current_controller.m  speed + d/q current PI cascade, load-torque step
  generate_simulink_model.m builds svpwm_foc_drive.slx (MATLAB only)
  svpwm_duty.m              sector, dwell times and leg duties (the reference math)
  clarke_abc.m park_dq.m    transform helpers
fpga_verilog/
  svpwm_generator.v         Q15 SVPWM core: sector, sine ROM, dwell, comparators
  deadtime_inserter.v       three complementary legs, dead time, latched trip
  svpwm_top.v               generator + dead time + enable/trip gating
  tb_svpwm_top.v            self-checking testbench, dumps gate drive to CSV
scripts/generate_assets.py  renders every PNG from the simulation data
tests/test_project.py       pytest suite that re-runs the simulators
assets/                     figures and the CSV data they are built from
docs/                       Yosys synthesis reports
```

## 1. Space-vector modulation

The eight switching states of a two-level bridge are

| State | A B C | Vector (× ⅔`V_dc`) | Role |
|---|---|---|---|
| V0 | 0 0 0 | 0 | zero vector |
| V1 | 1 0 0 | `e^{j0}` | active |
| V2 | 1 1 0 | `e^{j60°}` | active |
| V3 | 0 1 0 | `e^{j120°}` | active |
| V4 | 0 1 1 | `e^{j180°}` | active |
| V5 | 0 0 1 | `e^{j240°}` | active |
| V6 | 1 0 1 | `e^{j300°}` | active |
| V7 | 1 1 1 | 0 | zero vector |

![hexagon](assets/svpwm_hexagon.png)

Inside sector *k* the reference is built from the two adjacent vectors and the
zero vectors:

```
T_1 = m · sin(π/3 − θ')      θ' = angle from the sector start, 0 ≤ θ' < π/3
T_2 = m · sin(θ')
T_0 = 1 − T_1 − T_2          (split equally between V0 and V7)

m = √3 · |V_ref| / V_dc       linear range 0 ≤ m ≤ 1.1547  (2/√3)
```

`T_1`, `T_2`, `T_0` are normalised to the carrier period `Ts`. The zero-vector
time is split into two halves and placed at the carrier centre, which gives the
seven-segment switching pattern (`V0 → V_k → V_{k+1} → V7 → V_{k+1} → V_k → V0`)
and therefore minimum current ripple.

Adding `T_0/2` to the active intervals in which each leg is high gives the leg
duty cycles — this is exactly the table implemented in `svpwm_duty.m` and in
`svpwm_generator.v`:

| Sector | `d_a` | `d_b` | `d_c` |
|---|---|---|---|
| 1 | `T_1+T_2+T_0/2` | `T_2+T_0/2` | `T_0/2` |
| 2 | `T_1+T_0/2` | `T_1+T_2+T_0/2` | `T_0/2` |
| 3 | `T_0/2` | `T_1+T_2+T_0/2` | `T_2+T_0/2` |
| 4 | `T_0/2` | `T_1+T_0/2` | `T_1+T_2+T_0/2` |
| 5 | `T_2+T_0/2` | `T_0/2` | `T_1+T_2+T_0/2` |
| 6 | `T_1+T_2+T_0/2` | `T_0/2` | `T_1+T_0/2` |

Because `T_0/2` is common to all three legs, the modulation is equivalent to
injecting the min/max zero-sequence `−(v_max+v_min)/2`; the resulting duties
are the characteristic saddle (third-harmonic) shape:

![waveforms](assets/matlab_svpwm_waveforms.png)

**Overmodulation.** When `T_1+T_2 > Ts` the reference is outside the hexagon.
The MATLAB model scales the active times back onto the hexagon edge
(overmodulation mode 1); the RTL clamps `T_0` to zero and saturates the duties
at 100 % (mode 2). The two agree only inside the linear range, which is where
the testbench compares them.

## 2. Fixed-point implementation

| Signal | Format | Full scale |
|---|---|---|
| `theta` | 16 bit unsigned | 65536 = 2π (1 LSB = 0.0055°) |
| `mod_idx` | Q15 | 0x7FFF = 1.0 |
| `duty_a/b/c` | Q15 | 0x7FFF = 100 % |
| `dwell_t1/t2/t0` | Q15 | 0x7FFF = one carrier period |

Sector decode is a four-level comparator chain on `theta` (boundaries 10923,
21845, 32768, 43691, 54613). The in-sector angle is normalised to Q15 by
multiplying the remainder by 3, because one sector spans 10923 ≈ 2¹⁵/3 counts.

Sine is a 257-entry ROM of `sin(60° · i/256)` in Q15. Index rounding bounds the
angle error to half a step (0.117°), so `|Δsin| ≤ 2.1 × 10⁻³` and the duty
cycle differs from the double-precision model by at most 0.2 % of `Ts`.

Datapath latency from `theta` to `pwm_hi` is three clocks:

| Stage | Operation |
|---|---|
| 1 | sector, in-sector angle, sine address |
| 2 | `T_1`, `T_2`, `T_0`, leg duties |
| 3 | carrier comparators → raw high-side gates |

The carrier is a 13-bit counter `0 … 4999` folded into a triangle, so the
period is exactly `PWM_PERIOD` clocks with no rounding drift. The compare
threshold is `(1 − d) · 2500`, giving a centre-aligned pulse whose duty is `d`.

## 3. Dead time and gate-drive protection

Each leg has a four-state machine

```
IDLE ──req──▶ WAIT_HI ──DT──▶ HI_ON ──!req──▶ WAIT_LO ──DT──▶ IDLE
```

with the low-side device on in `IDLE` (freewheel). Breaking before making means
the two devices of a leg are never on together; the testbench checks this on
every clock of a 4 ms run and measures the dead time from the dumped gate pins.

![logic analyser](assets/fpga_deadtime_logic_analyzer.png)

`oc_fault` (desaturation comparator, over-current or gate-driver fault) sets an
asynchronous latch that forces all six gates low. The latch only clears on
`rst`; the testbench verifies that the gates go low within one clock, stay low
after the fault is released, and come back only after a reset.

`dt_violation` pulses when the modulator requests a commutation shorter than the
configured dead time. It is advisory: the state machine simply waits.

At 2.0 µs dead time the volt-second error per commutation is
`t_d/Ts = 2 %` of the carrier period. Real hardware compensates this by adding
`t_d` to the duty of the leg whose current direction is known; that
compensation is not implemented here and the resulting duty distortion is
visible in the THD figure's low-order harmonics.

## 4. Field-oriented control model

`foc_current_controller.m` is a discrete cascade at 10 kHz:

- outer speed PI, 12.7 Hz bandwidth, `K_p = J·ω_c`, zero at `ω_c/3`;
- inner d/q current PIs at 500 Hz, `K_p = L·ω_c`, `K_i = R·ω_c`;
- decoupling and back-EMF feed-forward, circular voltage limit with
  back-calculation anti-windup.

`i_d* = 0` is the maximum-torque-per-ampere locus **for a surface-mount machine
(`L_d = L_q`)**. For an interior PM machine MTPA requires negative `i_d` and the
reference formula changes; the model says so in its header instead of hiding it.

![FOC step response](assets/foc_step_response.png)

A 0.5 N·m load step at 80 ms produces a 51.4 rpm dip (1.7 %) and recovery to
±1 % in 50.2 ms. The steady-state q-axis current lands at 2.237 A against the
analytic `(T_L + B·ω)/K_t = 2.194 A` (2 %) — the difference is the speed-loop
integrator settling and the tolerance of the simplified friction model.

`generate_simulink_model.m` builds the same cascade as a `.slx` with `new_system`
/ `add_block` / `add_line`, including the MATLAB Function blocks for the
decoupling, inverse Park, SVPWM and machine equations. It requires MATLAB with
Simulink; under Octave it prints a notice and returns.

## 5. Resource utilisation

Yosys 0.52, `synth_xilinx -family xc7`, flattened `svpwm_top`:

| Resource | Count |
|---|---|
| LUT2 / LUT3 / LUT4 / LUT5 / LUT6 | 247 / 110 / 38 / 114 / 222 (731 total) |
| MUXF7 / MUXF8 | 89 / 7 |
| CARRY4 | 96 |
| DSP48E1 | 5 |
| FDRE / FDSE | 209 / 8 (217 total) |
| BUFG | 1 |

That is about 3.5 % of the LUTs, 0.5 % of the flip-flops and 5.6 % of the DSP
slices of an Artix-7 35T, which leaves ample room for the current controllers,
the encoder interface and the protection logic. The five DSP48E1 slices are the
five products in the datapath: two sine × modulation-index products and three
duty → threshold products. The 96 CARRY4 cells are the angle arithmetic, the
dwell-time adds and the comparator chains.

These are synthesis numbers, not place-and-route numbers: no timing analysis was
run, so `f_max` at 50 MHz is unverified. `docs/synthesis_xc7.txt` holds the full
report.

## 6. How to run

```bash
# verification (needs python3 + pytest, iverilog, octave)
make test

# individual pieces
make sim       # compile + run the self-checking testbench
make matlab    # run the three .m files (Octave or MATLAB)
make assets    # regenerate assets/*.png from the simulation data
make synth     # Yosys resource report (optional, needs yosys)
```

MATLAB users can run the same `.m` files directly:

```matlab
cd matlab
svpwm_inverter_sim
foc_current_controller
generate_simulink_model
```

To watch the gates in GTKWave:

```bash
vvp fpga_verilog/sim/tb_svpwm_top.vvp +vcd
gtkwave fpga_verilog/sim/svpwm.vcd
```

## 7. Assumptions and limitations

- **Dead time is modelled as pure gate-drive delay.** IGBT/driver propagation
  delay, switching losses and the reverse-recovery spike are not modelled.
- **The bridge is ideal.** No device forward drop, no switching transient, no
  DC-link ripple; the DC bus is an ideal 400 V source.
- **The LC filter is linear** and the load is a balanced R–L bench load, not a
  machine; the machine dynamics live in the FOC model instead.
- **The FOC model is a d/q average-value model.** It assumes the current loops
  see the average voltage over a carrier period; the switching ripple is not
  represented. That is standard for control design but means the FOC figure
  shows no ripple.
- **Hall/encoder quantisation, sampling delay and PWM update delay are not
  modelled**; a real 10 kHz digital controller has one sample of delay that
  moves the current-loop phase margin.
- **No MTPA for salient machines**, no field weakening, no flux estimation.
- **Yosys synthesis only** — no vendor place-and-route, no static timing
  analysis, no hardware run.
- The Simulink builder script is written for MATLAB R2024b; block paths such as
  `simulink/Continuous/PID Controller` are library-version dependent and may
  need adjusting in older releases.

## 8. References

- H. W. van der Broeck, H.-C. Skudelny, G. Stanke, "Analysis and realization of
  a pulsewidth modulator based on voltage space vectors", *IEEE Trans. Ind.
  Appl.*, vol. 24, no. 1, 1988.
- D. G. Holmes, T. A. Lipo, *Pulse Width Modulation for Power Converters*,
  IEEE Press / Wiley, 2003 (chapters 5–6: SVPWM and overmodulation).
- N. Mohan, T. Undeland, W. Robbins, *Power Electronics: Converters,
  Applications and Design*, 3rd ed., Wiley, 2003.
- Seung-Ki Sul, *Control of Electric Machine Drive Systems*, IEEE Press, 2011
  (current regulators, anti-windup, dead-time compensation).
- IEC 60255-151 for the inverse-time characteristic normally added on top of
  this modulator in a protection relay.

## License

MIT, see [LICENSE](LICENSE). Author: Iliass Kjaja, electrical engineering and automation student. This is a simulation and teaching project, not a certified engineering tool.
