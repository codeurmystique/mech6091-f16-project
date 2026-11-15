# Handoff file – shared decisions

Both halves of the project must use these values. Change them only after both agree,
and write the date of the change. "Proposed" = Ogechi's proposal for the Nov 15 meeting.

| # | Decision | Value | Status |
|---|---|---|---|
| 1 | Shared folder | This GitHub repo (private) | Agreed |
| 2 | Model and trim point | Russell (2003) F-16 package from Moodle, HIFI model. Steady wings-level flight at 10,000 ft and 600 ft/s (Mach 0.557) | Confirmed in MATLAB R2026a (Nov 15) |
| 3 | Units | Code: ft, lb, slug, rad for state angles and rates, deg for control surfaces. Report: SI with ft values in brackets; angles in deg in plots | Proposed |
| 4 | State order | The package's 12 states: x = [npos, epos, alt, phi, theta, psi, V, alpha, beta, p, q, r]. Controls: u = [thrust (lb), elevator (deg), aileron (deg), rudder (deg)] | Proposed |
| 5 | Sign convention | +elevator (trailing edge down) gives nose down (checked: dq_dot/d_elevator < 0); +rudder gives nose left; +aileron gives roll left (negative p). Stick back = negative elevator | Proposed |
| 6 | Test commands | Steps: 5 deg pitch, 100 m (330 ft) altitude, 10 m/s (33 ft/s) speed, 5 deg roll | Proposed |
| 7 | Report assembler | | To decide |

## Model facts (from the package code, nlplant.c)

| Item | Value |
|---|---|
| Mass m | 636.94 slug (W = 20,490 lb) |
| Ix, Iy, Iz, Ixz | 9,496; 55,814; 63,100; 982 slug ft^2 |
| S, b, cbar | 300 ft^2, 30 ft, 11.32 ft |
| CG | x_cg = 0.30 cbar (aero data referenced to 0.35 cbar) |
| Engine gyro term | Heng = 0 (not modelled) |
| Thrust | Commanded directly in lb, 1,000 to 19,000 |
| Surface limits | elevator +-25 deg, aileron +-21.5 deg, rudder +-30 deg, LEF 0 to 25 deg |
| Actuators | First order 20.2/(s + 20.2) (time constant 0.0495 s) |
| Valid envelope (runF16Sim) | altitude 5,000 to 40,000 ft; V 300 to 900 ft/s; alpha -10 to 45 deg (LOFI), -10 to 90 deg (HIFI) |

## Trim values at 10,000 ft, 600 ft/s

HIFI column confirmed in MATLAB R2026a with runF16Sim.m on Nov 15, 2026 (identical to an independent calculation from nlplant.c). LOFI column computed from nlplant.c only.

| Quantity | LOFI | HIFI | Unit |
|---|---|---|---|
| Altitude h | 10,000 | 10,000 | ft |
| Airspeed V | 600 | 600 | ft/s |
| Mach | 0.557 | 0.557 | |
| Dynamic pressure qbar | 316.403 | 316.403 | lb/ft^2 |
| Angle of attack alpha = theta | 2.058 | 2.067 | deg |
| Thrust | 2,335.8 | 2,331.901 | lb |
| Elevator | -1.883 | -1.573 | deg |
| Aileron | 0.000 | -0.083 | deg |
| Rudder | 0.000 | 0.006 | deg |
| Leading-edge flap | 0.000 | 2.333 | deg |
| Trim cost (residual) | 1.952e-28 | 3.804e-06 | |

## 30-second check run (HIFI, no input), Nov 15

Speed stayed between 599.75 and 600.000 ft/s, altitude between 10,000 and 10,005 ft, angle of attack settled at 2.067 deg. Small start-up wiggles show the natural modes: Dutch roll period about 2 s (linear prediction 2.054 s), short period settled in about 3 s, phugoid speed-height swap. Slow sideways drift (bank 0.25 deg after 30 s) comes from the -0.083 deg leftover aileron. Figures: figures/step0_trim_check/.

## Files in the course package (course_model/)

| File | What it does |
|---|---|
| runF16Sim.m | Main script: asks for model, altitude, speed; trims; runs the nonlinear simulation F16Block.mdl for 30 s; saves a .txt; plots with graphF16.m |
| trim_F16.m | Trim routine: repeats fminsearch on trimfun.m; four flight conditions (wings level, turn, pull-up, roll) |
| trimfun.m | Trim cost: weighted sum of squared state derivatives from nlplant |
| nlplant.c / nlplant.mexw64 | The aircraft: 6-DOF equations, atmosphere, aerodynamic build-up (C code and its compiled Windows version) |
| lofi_F16_AeroData.c, hifi_F16_AeroData.c, mexndinterp.c | Aerodynamic table look-up and interpolation (compiled into nlplant) |
| *.dat (about 50 files) | HIFI wind-tunnel tables; must be in the current folder |
| F16Block.mdl | Simulink nonlinear simulation (with actuators, saturations, leading-edge flap) |
| LIN_F16Block.mdl | Simulink model used by linmod for linearization |
| SS_F16_Block.mdl, runLINF16sim.m | Linear (state-space) simulation |
| F16_Actuator_Library.mdl | Actuator blocks |
| FindF16Dynamics.m | Trims and linearizes, extracts longitudinal and lateral A, B, C, D (needs a modern rewrite) |
| graphF16.m, graphF16_all.m, graphCoefficientTest.m | Plotting |
| F16Manual.pdf | Russell's manual |
| StateMatrices.xlsx, hatha.mat, ploba.mat, ele_..._vel502.txt | Example outputs and saved data |

## Fixes the 2003 code needs in today's MATLAB

1. runF16Sim.m: replace the 3 "break;" with "return;" (break outside a loop is an error). Done in our local copy; the GitHub copy stays original.
2. FindF16Dynamics.m: uses removed mu-Tools functions (sel, pck, spoles, rifd, mprintf) and has a typo line; to be rewritten.
3. nlplant.mexw64 from 2011 works in R2026a; if it ever fails, install MinGW-w64 from Add-Ons and run "mex nlplant.c".
4. The legends in graphF16.m always say LOFI/HIFI whatever model was run; the dotted line in the 3-D plot is the path's shadow.
