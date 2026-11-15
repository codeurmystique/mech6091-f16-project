# Handoff file – shared decisions

Both halves of the project must use these values. Change them only after both agree,
and write the date of the change. "Proposed" = Ogechi's proposal for the Nov 15 meeting.

| # | Decision | Value | Status |
|---|---|---|---|
| 1 | Shared folder | This GitHub repo (private) | Agreed |
| 2 | Model and trim point | Russell (2003) F-16 package from Moodle, HIFI model. Steady wings-level flight at 10,000 ft and 600 ft/s (Mach 0.557) | Proposed |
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

## Trim values at 10,000 ft, 600 ft/s (to confirm in MATLAB)

Computed by Claude from nlplant.c with the same trim cost as trimfun.m. Check that MATLAB gives the same.

| Quantity | LOFI | HIFI | Unit |
|---|---|---|---|
| Altitude h | 10,000 | 10,000 | ft |
| Airspeed V | 600 | 600 | ft/s |
| Mach | 0.557 | 0.557 | |
| Dynamic pressure qbar | 316.4 | 316.4 | lb/ft^2 |
| Angle of attack alpha = theta | 2.058 | 2.067 | deg |
| Thrust | 2,336 | 2,332 | lb |
| Elevator | -1.88 | -1.57 | deg |
| Leading-edge flap | 0 | 2.33 | deg |
| Trim cost (residual) | 2e-28 | 4e-6 | |
