# MFID MATLAB model — 48 V / 24 V / 12 V, 100 W

Scaled version of Kim & Park, *"Multifunctional Integrated DC–DC Converter for
Electric Vehicles"*, IEEE TPEL 39(6), 2024, following the Batch 05 outline.
Plain MATLAB, no toolboxes. Also runs in GNU Octave (slower). Tested in Octave 8.4.

## Files
| File | What it does |
|---|---|
| `run_mfid.m` | Main script. Runs G2V, V2G and LDC, prints a summary table, saves figures |
| `mfid_params.m` | All parameters, including the relay table from slide 6. Values match your `params.m` |
| `mfid_design_check.m` | Paper eqs (6)–(8) turns-ratio check, (16) C1/C2, (23)–(25) minimum dead time |
| `mfid_simulate.m` | Switched-circuit simulation of one mode (fixed 25 ns step) |
| `mfid_plot.m` | Figures laid out like slides 25–37 |

Put everything in one folder, `cd` there, and run `run_mfid`.
In `run_mfid.m`, set `P.loadType = 'R'` for voltage regulation into a resistor
(as on the slides) or `'battery'` for constant-current charging (as in `mfid.slx`).

## What the model contains
* The relays M, M1–M3 choose the winding: (Ns+Nt):Np for G2V, Np:Nt for V2G, Np:Ns for LDC.
* The active bridge is a phase-shift full bridge with 100 ns dead time. During the dead time,
  the body diode sets the leg voltage.
* The rectifier is the back-side full bridge in G2V. In V2G and LDC it is the
  middle-side leg with C1/C2 as a voltage doubler, which resonates with Lr as in paper Fig. 6.
* The controller is a digital PI that updates the phase shift once per switching period,
  with a 5 ms soft start.
* Efficiency counts conduction losses only (Rds = 20 mΩ).
  Switching and core losses are not modelled.

## Results (P.loadType = 'R')
| Mode | Path | Vout | Iout | Pout | Eff. | Phase shift |
|---|---|---|---|---|---|---|
| G2V | 24 V → 48 V | 48.01 V | 2.08 A | 100 W | 97.2 % | 0.60 |
| V2G | 48 V → 24 V | 24.01 V | 4.17 A | 100 W | 94.8 % | 0.33 |
| LDC | 48 V → 12 V | 12.00 V | 8.33 A | 100 W | 93.1 % | 0.79 |

In battery mode, all three modes hold the reference current exactly
(2.07 A, 3.85 A and 8.98 A).

## Corrections to the slides
1. **The 4:2:1 turns ratio (slides 16–17) cannot work.** It ignores two things:
   G2V uses Ns+Nt in series, and V2G/LDC use a voltage doubler.
   With 4:2:1, G2V can reach at most 24 × 4/3 = 32 V, so it can never charge the 48 V battery.
   **20:3:6 (Np:Ns:Nt)** satisfies all three conditions: 53.3 V, 28.8 V and 14.4 V.
2. **C1/C2 (slides 19–20)** must use n = Np/Ns, the LDC winding, not Np/N24.
   With your Lr = 0.22 µH and Llk = 1 µH, that gives **C1 = C2 = 8.6 µF**, not 1.1 µF.
3. **Dead time (slides 21–22).** The ≥ 3.21 µs figure applies 1/(4fr) to the
   77.9 kHz C1/C2 resonance. That is the wrong resonance. Paper eqs (23)–(25) use the resonance of
   the switch capacitances (Coss, Cj) with Lm/Llk/Lr. That gives only **14–27 ns**, so 100 ns is used here.
   A 3.2 µs dead time would remove about 64 % of each 5 µs half-cycle.

## Your Simulink model (mfid.slx) — issues found
The model is G2V only: 24 V battery, full bridge, Lr, series Ns+Nt, Llk, diode bridge, 48 V battery.
The topology is correct. These problems need fixing:

1. **The PI controller drives nothing.** Its output goes only to Scope5.
   The phase shift is fixed by `Constant2 = 1.9e-6` (φ = 0.38), so the converter runs open loop.
   To close the loop, replace Constant2 with `saturate(PI_out, 0, 0.95) * Ts/2`.
   Use a Zero-Order Hold at Ts so the phase changes once per period.
2. **The `Transfer Fcn` has denominator `[tauF]`.** That makes it a constant gain of 1/tauF,
   not a low-pass filter. It should be `[tauF 1]`.
3. **There is no dead time.** Each leg's two gates are exact complements (NOT block).
   Delay each turn-on by about 100 ns. One way: compare `mod(t,Ts)` against
   `[td, Ts/2)` for the upper switch and `[Ts/2+td, Ts)` for the lower switch.
4. **Undefined variables.** `Kp`, `Ki`, `w0`, `tauF`, `V0cell` and `R0cell` are not defined in `params.m`.
   Starting values for the current loop: φ per ampere, Kp ≈ 0.03, Ki ≈ 200 (from this model).
5. **`tdead_min = 1/(4*fr)` in params.m** gives 3.21 µs. See correction 3 above.
6. **Extending to V2G and LDC needs three changes:**
   * Replace the four diodes with MOSFETs (S5–S8) so the back-side bridge can be the active bridge.
   * Add C1/C2 (8.6 µF) as the doubler on the middle side.
   * Add relays: Simscape `Switch` blocks driven by a mode constant, following the table on slide 6.

## Parameter mapping (this model ↔ params.m)
`Vdc`↔`Vlo`, `VH`↔`Vhv`, `VL`↔`Vlv`, `Np/Ns/Nt` 20/3/6, `Lr` 0.22 µH,
`Llk` 1 µH, `Lm` 2.1 mH, `CoH`↔`Co` 1 mF, `Cdc` 1 mF, `fs` 100 kHz.

---

## Simulink / Simscape version (batteries on all three ports)

| File | What it does |
|---|---|
| `build_mfid_simulink.m` | Builds `mfid_simulink.slx`, the full circuit from paper Fig. 1, from library blocks |
| `run_mfid_simulink.m` | Main script. Rebuilds the model when needed, runs each mode, plots, prints a summary |
| `mfid_sim_setup.m` | Sets relay positions, battery data and the current reference for one mode |
| `mfid_ctrl_fcn.m` | Code inside the model's MATLAB Function block (PI controller + gates with dead time) |
| `mfid_sl_plot.m` | Figures for each Simulink run |
| `mfid_build_version.m` | Version tag. If the saved model came from a different version, it is rebuilt automatically |

**Needs:** Simulink, Simscape, Simscape Electrical and a C compiler (MinGW64 works).

**Run:** `cd` into this folder and type `run_mfid_simulink`.
Each mode simulates 20 ms at a 50 ns step. To run one mode only, set `modes = 3` (for LDC) in the script.

**Batteries.** All three ports use **Battery (Table-Based)** blocks with the same cell as `mfid.slx`
(27 Ah cell, OCV and R0 tables at 25 °C, no temperature dependence):

| Battery | Pack | OCV at 50 % SOC | R0 |
|---|---|---|---|
| 24 V "grid" | 7S1P | 25.99 V | 57 mΩ |
| 48 V HVB | 13S1P | 48.27 V | 107 mΩ |
| 12 V LPB | 3S1P | 11.14 V | 25 mΩ |

Pack sizes and starting SOC are set in `mfid_params.m`, under `P.bat`.

**What each mode does.** One battery discharges and the receiving battery is charged at constant current
(CC), so the charging power is 100 W:

| Mode | Discharges | Charges | Iref |
|---|---|---|---|
| G2V | 24 V battery | 48 V HVB | 2.07 A |
| V2G | 48 V HVB | 24 V battery | 3.85 A |
| LDC | 48 V HVB | 12 V LPB | 8.98 A |

The MATLAB model with the same batteries reaches these currents in about 10 ms.
With the same parameters it shows 97 % (G2V), 96 % (V2G) and 92 % (LDC), counting conduction losses only.

**What's in the model:**
* **Middle-side bridge:** S1–S4, C1/C2, Cdc. Relay M connects either the 24 V battery (a) or the 12 V battery (b).
* **Transformer:** a Three-Winding Mutual Inductor with Np, Ns and Nt, perfectly coupled, plus Lr and Llk.
* **Relays M1, M2, M3:** each is a resistor, 1 mΩ when closed and 1 MΩ when open, following the slide 6 table.
* **Back-side bridge:** S5–S8, Co, and the 48 V HVB.
* **Switch control:** switches that aren't driven stay OFF and conduct through their body diodes.
* **Controller:** the measurements reach it through a one-step (50 ns) delay, which avoids an algebraic loop.
* **Scopes:** voltages, battery currents, transformer currents, gates, phase shift and SOC.
  `mfid_log` holds all the data.

Over 20 ms the SOC changes only by about 0.00004 %. To see it move, increase `P.tStop` or use smaller AH.

---

## Bode plot, transient / steady-state response, gate pulses

| Script | What it produces |
|---|---|
| `mfid_bode.m` | `MFID_Bode_<mode>.png` with four panels: plant G = ΔI/Δφ, PI controller C, loop gain L, and closed loop T, plus gain margin, phase margin, crossover and bandwidth. Also `MFID_OpenLoop_Step.png`. |
| `mfid_transient.m` | `MFID_Transient_<mode>.png`: start-up, a step of the current reference from 50 % to 100 % at 10 ms, and steady state. Prints rise time, settling time, overshoot, steady-state error, ripple and efficiency. |
| `mfid_gates.m` | `MFID_Gates_<mode>.png`: gate voltages of all eight MOSFETs S1–S8 over 3 switching periods, with zooms on the dead time and on the phase shift between legs. |

Helper files: `mfid_crossover.m`, `mfid_phasecross.m` and `mfid_unwrapdeg.m`.

**How the Bode plot is made.** A switching converter cannot be linearised directly, so the small-signal plant
is measured from the switching simulation. An open-loop step in φ is fitted to the discrete model
G(z) = (b0 + b1 z⁻¹)/(1 − a z⁻¹). The model is then checked against sine injection in φ at
300 Hz – 25 kHz, shown as yellow dots on the plot. The loop gain is L = z⁻¹·C(z)·G(z), where z⁻¹ is the
one-period delay of the digital controller and C(z) = Kp + Ki·Ts/(1 − z⁻¹).
No toolbox is needed. If you have the Control System Toolbox, you can also run
`margin(tf(...))` on the identified model.

Run order: `mfid_bode` first. It saves the operating points that `mfid_gates` uses.
`mfid_transient` and `mfid_gates` then run on their own.

## Automatic mode changing (practical operation) - mfid_auto.slx
Run `run_mfid_auto`. It builds `mfid_auto.slx` (build_mfid_auto.m) and simulates a
drive/charge scenario in one run: LDC (driving) -> G2V (plugged in) -> V2G (grid request) -> LDC.
* `Vehicle scenario` block : ignition / plug-in / V2G request vs time (edit SCN in mfid_auto_setup.m)
* `Mode manager` block     : decides the mode and performs the changeover
  (ramp down, gates off, zero current, open relays, precharge C1/C2, close relays, soft start)
* Relays M(a), M(b), M1, M2, M3 are controlled bidirectional switches (back-to-back MOSFETs);
  M(a) and M(b) have precharge relays with a 10 ohm resistor
* Files: build_mfid_auto.m, mfid_auto_setup.m, mfid_mode_mgr_fcn.m, mfid_scenario_fcn.m,
  mfid_ctrl_auto_fcn.m, mfid_auto_plot.m, mfid_auto_version.m

## Making the plots (Simulink)
Type `mfid_make_plots`. It runs the chosen modes (`modes = [1 2 3]` at the top),
checks the logged data, and saves six PNG figures per mode plus `results.csv`
in the folder `plots\`. Do not call `mfid_sl_plot` or `mfid_plot` on their own:
they are functions that need input data (`mfid_plot` belongs to the MATLAB-only
model `run_mfid.m`).
