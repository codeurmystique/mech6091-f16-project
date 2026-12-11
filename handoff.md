# Handoff file – shared decisions

Both halves of the project must use these values. Change them only after both agree,
and write the date of the change. "Proposed" = Ogechi's proposal for the Nov 15 meeting.
Last updated: Nov 29, 2026, evening (put together with Claude).

| # | Decision | Value | Status |
|---|---|---|---|
| 1 | Shared folder | This GitHub repo (private) | Agreed |
| 2 | Model and trim point | Russell (2003) F-16 package from Moodle, HIFI model. Steady wings-level flight at 10,000 ft and 600 ft/s (Mach 0.557) | Confirmed in MATLAB R2026a (Nov 15) |
| 3 | Units | Code: ft, lb, slug, rad for state angles and rates, deg for control surfaces. Report: SI with ft values in brackets; angles in deg in plots | Proposed |
| 4 | State order | The package's 12 states: x = [npos, epos, alt, phi, theta, psi, V, alpha, beta, p, q, r]. Controls: u = [thrust (lb), elevator (deg), aileron (deg), rudder (deg)] | Proposed |
| 5 | Sign convention | +elevator (trailing edge down) gives nose down (checked: dq_dot/d_elevator < 0); +rudder gives nose left; +aileron gives roll left (negative p). Stick back = negative elevator | Proposed |
| 6 | Test commands | Steps: 5 deg pitch, 100 m (330 ft) altitude, 10 m/s (33 ft/s) speed, 5 deg roll | Proposed |
| 7 | Report assembler | Pooria compiles the report in Overleaf (LaTeX starter in report/) | Agreed (Nov 15 meeting) |
| 8 | Planar model in 1a | Outline says "horizontal or lateral plane"; we read "horizontal" as longitudinal (the project description pairs "longitudinal/lateral"). We give both planar models, so either reading is covered. Stated in the report (Section 3.8) | Agreed (Nov 29) |
| 9 | Pole notation in the report | Prof. Zhang's Lecture 7 letters: lambda = xi +- j eta; omega_0 = undamped natural frequency; zeta; period P = 2 pi / eta; T1/2 = 0.693/abs(xi). (MATLAB "Wn" = omega_0) | Agreed (Nov 29) |
| 10 | Work split update | 1a: Ogechi wrote it, Pooria reviews and owns the lateral part. 2c: Ogechi did the trim choice and justification; Pooria does the aero force/moment part. Pooria compiles the report and takes more of the writing. Task Distribution doc updated | Agreed (Nov 29) |

## Model facts (from the package code, nlplant.c)

| Item | Value |
|---|---|
| Mass m | 636.94 slug (W = 20,490 lb) |
| Ix, Iy, Iz, Ixz | 9,496; 55,814; 63,100; 982 slug ft^2 (code calls them Jx, Jy, Jz, Jxz; full-size F-16 values from Nguyen et al. 1979 / Stevens & Lewis) |
| Gamma = Ix*Iz - Ixz^2 | 598,233,276 slug^2 ft^4 (used to solve the roll and yaw equations together) |
| Scale | The 16% wind-tunnel model supplied only non-dimensional coefficients; the code uses full-size S, b, cbar, mass and inertias, so the simulation is full scale |
| S, b, cbar | 300 ft^2, 30 ft, 11.32 ft |
| CG | x_cg = 0.30 cbar (aero data referenced to 0.35 cbar) |
| Engine gyro term | Heng = 0 (not modelled) |
| Thrust | Commanded directly in lb, 1,000 to 19,000 |
| Surface limits | elevator +-25 deg, aileron +-21.5 deg, rudder +-30 deg, LEF 0 to 25 deg |
| Actuators | First order 20.2/(s + 20.2) (time constant 0.0495 s) |
| Valid envelope (runF16Sim) | altitude 5,000 to 40,000 ft; V 300 to 900 ft/s; alpha -10 to 45 deg (LOFI), -10 to 90 deg (HIFI) |

## Trim values at 10,000 ft, 600 ft/s

Both columns confirmed in MATLAB R2026a with runF16Sim.m (HIFI Nov 15, rerun Nov 29; LOFI Nov 29).

| Quantity | LOFI | HIFI | Unit |
|---|---|---|---|
| Altitude h | 10,000 | 10,000 | ft |
| Airspeed V | 600 | 600 | ft/s |
| Mach | 0.557 | 0.557 | |
| Dynamic pressure qbar | 316.403 | 316.403 | lb/ft^2 |
| Angle of attack alpha = theta | 2.058 | 2.066 | deg |
| Thrust | 2,335.757 | 2,331.901 | lb |
| Elevator | -1.883 | -1.573 | deg |
| Aileron | 0.000 | -0.083 | deg |
| Rudder | 0.000 | 0.006 | deg |
| Leading-edge flap | 0.000 | 2.333 | deg |
| Trim cost (residual) | 1.120e-27 | 3.804e-06 | |

Lower cost does not mean more accurate: LOFI is a simpler model (no leading-edge flap, smaller tables), so the search balances it exactly. HIFI is closer to the real F-16 and stays our choice; LOFI is the cross-check. dLEF = leading-edge flap deflection, scheduled automatically: dLEF = 1.38*alpha(deg) - 9.05*qbar/ps + 1.45 = 2.333 deg at our trim.

## Step 0: 30-second check run, no input (HIFI, rerun Nov 29)

Largest change from trim in 30 s: V 0.256 ft/s, altitude 5.357 ft, alpha 0.040 deg, theta 0.069 deg, beta 0.009 deg, phi 0.248 deg, psi 0.807 deg, p 0.065 deg/s, q 0.132 deg/s, r 0.048 deg/s.

The small wobbles come from the HIFI trim residual (3.804e-06), which acts as a tiny initial kick: Dutch roll (period about 2 s, linear prediction 2.053 s, several wobbles), short period (one overshoot, settled by about 4 s), start of the phugoid (speed lowest and altitude highest together near 18-20 s), slow spiral drift in bank and heading. Cross-check: LOFI (residual 1.120e-27) gives perfectly flat lines.

Report figure: F16_step0_report_figure.m makes one 8-panel figure (two panels per mode: phugoid, short period, Dutch roll, spiral) and the table above, saved in figures/step0/.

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
2. FindF16Dynamics.m: uses removed mu-Tools functions (sel, pck, spoles, rifd, mprintf) and has a typo line. Replaced by our F16_step2d_linearize.m (linear/).
7. No C compiler: Windows Smart App Control blocks MinGW (gcc.exe). Our model reads the .dat tables in MATLAB instead (model/F16_aero_tables.m).
3. nlplant.mexw64 from 2011 works in R2026a; if it ever fails, install MinGW-w64 from Add-Ons and run "mex nlplant.c".
4. The legends in graphF16.m always say LOFI/HIFI whatever model was run; the dotted line in the 3-D plot is the path's shadow (drawn 2,000 ft below the lowest altitude to show the ground track). graphF16 draws both models automatically when both .txt files are in the folder.
5. Simulink 5.0 warning ("last saved using Simulink 5.0") on F16Block.mdl and F16_Actuator_Library.mdl: harmless. The trim does not use Simulink, the 30-s run behaves as predicted, and the 2d script calls nlplant directly. For 3f: Save As .slx in our own folder (sim/) and check results match.
6. Answer "n" to "Continue trim routine iterations?" once the cost stops changing.

## Status of the steps (Nov 29)

| Step | Owner | Status |
|---|---|---|
| 0 Run course model, trim | Ogechi | Done: HIFI trim, LOFI cross-check, report figure and table |
| 1a Equations of motion | Ogechi; Pooria reviews | Draft done by Ogechi; full derivation now in the report (Section 3); Pooria reviews and owns the lateral part |
| 1b Own Simulink 6-DOF model | Ogechi | Done Nov 29: superblock "F-16 nonlinear (ours)" in model/F16_ours.slx; rates match nlplant to 2.27e-13, 10-s doublet flight matches to solver tolerance |
| 2c Aero forces, trim choice | Pooria (forces), Ogechi (trim) | Done Nov 29: trim (Step 0); one Simulink block per force/moment term, grouped with the 1b equations into the superblock (tables read in MATLAB, no compiler) |
| 2d Linearize | Ogechi (lon), Pooria (lat) | Done Nov 29: matrices, modes, flying qualities (report Section 6); linear Simulink blocks linear/F16_linear_lon.slx and F16_linear_lat.slx (match lsim to about 1e-6 relative) |
| 3 design | Ogechi (all 7 parts) | Done Dec 9. Part 1 pitch SAS (K_alpha 0.661, K_q 0.237, CAP 0.786). Part 2 pitch hold PI (K_P 0.913, K_I 0.274). Parts 3-4 altitude hold (K_h 0.020) and autothrottle (K_V 200, K_IV 20). Part 5 yaw damper with 1 s washout (K_r 0.405, Dutch roll zeta 0.123 -> 0.400). Parts 6-7 roll hold (K_phi 0.5, K_p 0.1) and heading hold (K_psi 2). All Category A Level 1 criteria pass |
| 3e-3h | Ogechi | Done Dec 9-10. 3e: full autopilot block + linear model (control/), matches lsim to ~1e-6 relative. 3f: same block on the course nonlinear model (sim/F16_step3f_nonlinear_CL.slx), 330 ft + 10 deg climbing turn: 1.7% altitude overshoot. 3h: noise, filters (surface activity /4 to /9, altitude overshoot 7%), conditional heading integral (heading 9.64 -> 10.26 deg). 3g conclusions written in the report |
| Demo: 3D animation | Ogechi | Done Dec 9: demo/F16_demo_animation.m -> figures/demo/F16_climbing_turn.mp4 (30 s, 3f climbing turn, chase camera + live plots) |
| 4 Submission, 5 Presentation | Both | Report (Pooria compiles), code, PowerPoint slides, demo video; MOVED (Prof. Zhang, last class Dec 3): presentation Mon Dec 21, 2026, 09:30-12:30, EV 12.163, about 20 min; all files (report, code, slides, video) handed in on the presentation day, no Moodle link. Final exam Dec 17, 19:00-22:00, MB3.430 |

## Our files (new, not the professor's)

| File | Folder | What it does |
|---|---|---|
| F16_step0_report_figure.m | sim/ | 8-panel report figure (phugoid, short period, Dutch roll, spiral) and max-change table, saved in figures/step0/ |
| F16_step2d_linearize.m | linear/ | Trim, linearize (A, B), modes, MIL-F-8785C check, figures in figures/step2d |
| F16_step2d_linear_blocks.m, F16_linear_lon.slx, F16_linear_lat.slx | linear/ | 2d linear Simulink blocks (servo + State-Space), checked against lsim |
| model/ (12 functions), F16_ours.slx, F16_step1b_2c_superblock.m | model/ | 1b + 2c: our own nonlinear F-16 superblock and its checks against nlplant |
| F16_step3_pitchSAS.m | control/longitudinal/ | Step 3 design part 1: pitch SAS (alpha and q feedback), root loci, flying-quality check |
| F16_step3_pitchHold.m | control/longitudinal/ | Step 3 design part 2: pitch-attitude hold (PI on theta over the pitch SAS), 5 deg step; figures in figures/step3_pitchHold |
| F16_step3_altSpeedHold.m | control/longitudinal/ | Design parts 3-4: altitude hold and autothrottle; figures/step3_altSpeed |
| F16_step3_lateral.m | control/lateral/ | Design parts 5-7: yaw damper, roll hold, heading hold; figures/step3_lateral |
| F16_step3e_linear_closed_loop.m | control/ | 3e: builds control/F16_step3e_linear_CL.slx (Autopilot + linear F-16); figures/step3e |
| F16_step3f_nonlinear_closed_loop.m | sim/ | 3f: builds sim/F16_step3f_nonlinear_CL.slx (Autopilot + course nonlinear model); needs sim/F16Block.slx; figures/step3f |
| F16_step3h_noise_and_fixes.m | sim/ | 3h: builds sim/F16_step3h_CL.slx; noise, filters, heading integral; figures/step3h |
| F16_demo_animation.m | demo/ | Demo video from step3f_results.mat; figures/demo/F16_climbing_turn.mp4 |
| step2d_results.mat | figures/step2d/ | Saved by the 2d script: A, B, A_lon, B_lon, A_lat, B_lat, modes, CAP. Load with load('step2d_results.mat') for Step 3 |
| main.tex, refs.bib | report/ | Report (Overleaf); Pooria compiles |

## Expected Step 2d results (HIFI, 10,000 ft, 600 ft/s)

| Mode | Eigenvalue(s) | wn (rad/s) | zeta |
|---|---|---|---|
| Short period | -1.083 +- j0.831 | 1.365 | 0.793 |
| Phugoid | -0.006 +- j0.048 | 0.048 | 0.114 |
| Dutch roll | -0.378 +- j3.060 | 3.083 | 0.123 |
| Roll | -3.144 (tau 0.318 s) | | |
| Spiral | -0.014 (tau 73.314 s, stable) | | |

n/alpha = 17.554 g/rad, CAP = 0.106. Category B Level 1: all pass. Category A: CAP fails (min 0.28) and Dutch roll damping fails (min 0.19), so Step 3 adds a pitch SAS and a yaw damper.

