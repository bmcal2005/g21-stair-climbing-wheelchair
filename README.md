# G21 Stair-Climbing Wheelchair: CAD + Physics Simulation

<p align="center">
  <img src="media/climb.gif" alt="Simulated backward stair ascent" width="600">
</p>

A tracked wheelchair with coaxial flippers and a self-leveling seat, designed for ME139 (UC Berkeley, Fall 2026). This repo holds the full-size **MuJoCo simulation** built from the team's **SolidWorks assembly**, used to test whether the flipper mechanism makes stair climbing stable.

## Result in one line

Climbing forward, the chair tips over: its support reaches only **190 mm** past the center of mass, but the stair nosings are **331 mm** apart along the slope. Climbing **rear-first with the flippers trailing downhill** extends the support to **461 mm**, and the chair climbs all 7 steps in about 40 s with the seat held level to ±1.4°.

![Flippers working vs stowed](figures/fig4_flipper_stabilization.png)

Independent hand calculations agree within 5 mm (192 / 161 / 456 mm). See [Hand-calculation check](#hand-calculation-check).

## The design

![Full SolidWorks assembly](media/cad_full_assembly.jpg)

| | |
|---|---|
| ![](media/cad_1.png) | ![](media/cad_2.png) |

- Two independent power paths per side: **drive** (motor → #40 chain → keyed rear axle → rear drum → belt) and **flippers** (motor → chain → keyed flipper shaft → hub → arm).
- Both chain stages are 12T → 32T (2.67:1).
- The front drum is **not keyed**. It idles on bearings around the flipper shaft, so flipper angle and belt speed are independent.
- The seat pivots on a single pin. A linear actuator (3.5 kN, 40 mm/s) driven by a PID loop keeps it level.

## How the simulation works

![Track model](figures/track_model.png)

- **Engine:** MuJoCo, 1 ms step. Stairs are 7 steps, 178 mm rise × 279 mm run (32.5°), with a 12 mm nosing radius.
- **Tracks:** a physics engine can't simulate a flexible belt, so each track is two drums plus rollers at a 20 mm pitch (31 on the main run, 13 plus a tip pulley on each flipper).
  - Every roller is tied to the drive drum by a joint-equality constraint, θ_roller = (R_drum / r_roller) · θ_drum, so the belt moves at one surface speed and all of its traction goes through the drive motor.
  - At a 50 mm pitch, nosings got trapped between rollers, so the pitch was tightened to 20 mm.
- **Friction:** μ = 0.8 for rubber on concrete. The belt lugs are modeled as μ = 1.2 on the nosing contacts.
- **Masses from CAD:** `cad_extract.py` drives the SolidWorks API (pywin32). It reads mass, center of mass, inertia and material for all parts, then sums them into the four sim bodies: chassis 98 kg, flippers 2 × 3.3 kg, seat 15.3 kg. With a 100 kg test rider, the total is 220 kg. It also exports STLs, so the video shows the real geometry.
- **Controllers:**
  - Drive: PI speed loop, torque-limited.
  - Flippers: position servo with a slew-rate limit.
  - Seat: PID (Kp 4.0, Ki 1.5, Kd 0.25) on platform pitch, which commands actuator speed. It is limited by the crank geometry and the actuator's force and speed ratings.

### Climb sequence (rear-first)
1. **Mount.** The flippers rise to +20° and the seat leans 12°. This unloads the rear drum so its belt can climb the 178 mm riser, which is taller than the 115 mm drum radius.
2. **Climb.** The flippers trail at −8° on the lower nosings, acting as a kickstand. The PID keeps the seat level.
3. **Crest.** The drive slows to 10%, and the flippers lower at 15°/s so the chassis rotates onto the landing.
4. **Landing.** The chair levels out and stops.

![Climb phases](figures/climb_phases.jpg)

### Seat leveling

The seat pivots on one pin, so a single actuator cancels the chassis pitch. With no roll axis (ρ = 0), the target seat angle reduces to tilting the seat back by exactly the chassis pitch:

$$\psi_p = -\arctan\left(\frac{\sin\varphi}{\cos\varphi\,\cos\rho}\right) \;\xrightarrow{\;\rho = 0\;}\; \psi_p = -\varphi$$

A PID loop turns the seat error into a seat rate, which is sent to the actuator as a speed (mm/s) through the crank geometry:

$$u(t) = K_p\,e(t) + K_i\int_0^t e(\tau)\,d\tau + K_d\,\frac{de(t)}{dt}, \qquad K_p = 4.0,\; K_i = 1.5,\; K_d = 0.25$$

| Result | Value |
|---|---|
| Max seat error, steady climb | ±1.4° |
| RMS seat error on the stairs | 0.46° |
| Max roll on the stairs | 0.05°, so pitch is the only axis that needs leveling |
| Actuator | 3.5 kN, 40 mm/s (20 mm/s keeps ±2°; 10 mm/s lets the error grow to about 9°) |

![Baseline time series](figures/fig1_baseline_timeseries.png)

## Hand-calculation check

The team checked the simulation's tip-over result by hand, using free-body diagrams of the chair on the stairs.

**Start of climb:** the rear drum is on the second nosing and the flipper tips are on the floor. The center of mass stays 214 mm inside the tipping point, giving a 463 N·m restoring moment and about 20° of pitch margin before tipping.

![Hand calculation: start of climb](figures/hand_calc_start_of_climb.png)

**During the climb:** this is the force balance on the 32.5° slope, plus the tip-over check about the lowest nosing. The chair is stable only if the support reaches at least one nosing pitch (331 mm) past the center of mass. The hand and simulation results agree within 5 mm for all three cases.

![Hand calculation: during the climb](figures/hand_calc_during_climb.png)

## Motor sizing

Torque and speed demands from the simulation, per side at the gearmotor output after the 2.67:1 chain, are plotted against two candidate gearmotors' curves. Both cover the demand, and the simulation still climbs with each motor's limits applied.

| Gearmotor, per side | Drive (max 79 N·m, 39 rpm) | Flipper (max 74 N·m, 16 rpm) | Sim with motor limit |
|---|---|---|---|
| Oriental BLV R 400 W, 100:1, brake | Covered | Covered | Climbs in 40.3 s |
| Dunker BG 75 + PLG 75 HT, 80:1, brake | Covered | Covered | Climbs in 40.4 s |

![Motor curves vs simulated demand](figures/motor_curves.png)

## Scenario sweep (one change from baseline each)

| Scenario | Result | Climb time (s) | Seat error RMS (°) |
|---|---|---|---|
| Baseline: backward ascent; 100 kg; dry | Climbs | 40.4 | 0.46 |
| Design as drawn: forward ascent | Tips over | — | 18.08 |
| Backward; flippers stowed (no outriggers) | Tips over | — | 24.66 |
| No seat lean at first step | Stuck at step 1 | — | — |
| Seat lean 5 deg at first step | Climbs | 40.9 | 0.36 |
| Seat lean 20 deg at first step | Climbs | 40.3 | 0.75 |
| Smooth belt (no lugs): edge mu 0.8 | Stalls at top | — | 0.23 |
| Edge mu 1.0 | Marginal (solver unstable near top) | — | 0.36 |
| Worn/dusty: mu 0.6; edge 1.0 | Stuck at step 1 | — | — |
| Wet stairs: mu 0.5; edge 0.8 | Stuck at step 1 | — | — |
| Left half wet; right dry | Stalls at top | — | 0.53 |
| Rider 70 kg | Marginal (solver unstable near top) | — | 0.46 |
| Rider 120 kg | Climbs | 40.6 | 0.46 |
| Seat actuator 10 mm/s | Climbs | 40.6 | 2.44 |
| Seat actuator 20 mm/s | Climbs | 40.4 | 0.71 |
| Leveling OFF (lean still used at mount) | Stalls at top | — | 32.99 |
| Drive limited to 120 N·m/side | Marginal (solver unstable near top) | — | 0.46 |
| Flipper limited to 100 N·m/side | Climbs | 40.4 | 0.56 |

**What it shows:**
- The climb needs the trailing flippers, the mount lean (5° is enough) and active seat leveling.
- A 100 N·m flipper motor is sufficient.
- Grip is the weak point: no lugs, worn stairs or wet stairs all fail.
- Three cases are marginal. They passed with approximate inertias, but with the CAD inertias the solver went unstable near the crest, so there is no real margin there.

**Drive torque per side:** 86 N·m RMS and 228 N·m peak at the drum, which is about 32 N·m RMS and 85 N·m peak at the motor after the 2.67:1 chain.

## Run it

```bash
pip install -r requirements.txt
cd sim
python climb.py 60      # one backward ascent, prints a log
python sweep.py         # all 18 scenarios -> results/sweep.json, sweep.csv, log_*.npz
python plots.py         # figures
python video.py         # results/G21_stair_climb_sim.mp4 (uses imageio-ffmpeg)
```

To rebuild the masses and meshes from the SolidWorks assembly, you need Windows with SolidWorks and `pip install pywin32`:

```bash
python cad_extract.py "C:\path\to\assembly.SLDASM"
```

This writes `cad_mass.json`, `cad_parts.csv` and `cad_meshes/` next to the scripts. Without `cad_mass.json`, `model.py` falls back to estimated masses. `data/` holds the sweep results and parts list from the run with the full assembly.

## Repo layout

```
sim/       model, controllers, sweep, plots, video, SolidWorks extraction
data/      sweep.csv (18 scenarios), cad_parts.csv (per-part mass properties)
figures/   result plots, climb phases, hand calcs, motor curves, track model
media/     climb GIF/video and CAD renders
docs/      final presentation
```

## Known limits

- Stairs are 2-D: no handrail or wall contact.
- The rider is rigid.
- Lugs are represented by friction, not by modeled geometry.
- The crest still ends in a short drop, with a 5–6 kN actuator demand that saturates the 3.5 kN actuator. The crest maneuver is the next thing to refine.

## Credits

ME139 Group 21: Bhavya Mamnani, Aryan, Sofia Sandoval, Victor Backouche.

**Bhavya Mamnani:**
- Detailed SolidWorks CAD of the full assembly
- SolidWorks-to-simulation pipeline
- MuJoCo model and controllers
- Scenario sweep and results analysis
