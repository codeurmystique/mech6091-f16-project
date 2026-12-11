# F-16 flight-control course project

This package addresses option 2 and steps 1–5 of the Fall 2026 MECH 6091 outline. It contains an independently derived six-degree-of-freedom model, a fixed LQI controller in both motion planes, executed linear/nonlinear experiments, editable Simulink models, a report and implementation guide, slides, and recorded flight demonstrations.

The main condition is **10,000 m altitude and 200 m/s**. The previous project's 300 m/s condition is retained in `evidence/benchmark_300ms`. It is near Mach 1 in the course atmosphere, while the supplied aerodynamic coefficients omit Mach dependence. Main results therefore use the more defensible subsonic condition. This remains an educational model; the report explains its limits.

## Deliverables

- `report/Final_Project_Report.tex` and `.pdf`: derivations, numerical matrices/gains, requirements map, implementation, test results, limitations and references.
- `report/Implementation_Guide.tex` and `.pdf`: step-by-step execution and explanation.
- `presentation/F16_Project_Presentation.pptx`: editable slides with speaker notes and approximately 20 minutes of speaking guidance.
- `matlab/*.m` and three `.slx` files: developed source and editable Simulink models.
- `demo/circle_flight.mp4` and `demo/rectangle_flight.mp4`: 20-second accelerated recordings of executed nonlinear trajectories.
- `results/*.mat`, `.csv`, `.json`: raw data, trim, gains and verification receipts.
- `figures/*.png`, `.pdf`: plotted simulation evidence.

## Reproduce in MATLAB

Required: MATLAB, Control System Toolbox, Optimization Toolbox; additionally Simulink for the model stage. Results were generated with R2022b. The shipped original MEX is Windows x64. The independent MATLAB implementation needs no C compiler.

Open the `matlab` folder as MATLAB's current folder:

```matlab
addpath(pwd)
run_project('numerical')
run_project('simulink')
run_project('media')
run_project('verify') % short fresh reproduction and raw-data consistency check
% Or run_project('all')
```

`run_project('simulink')` rebuilds the three models from readable source and executes the linear step, independent nonlinear step, original-core step, circle and rectangle comparisons. Model initialization loads the saved design and preserves the caller's selected experiment. To open the main model:

```matlab
open_system('F16_Nonlinear_Autopilot.slx')
```

On the authoring host, a native heap crash occurred in ordinary desktop-mode nonlinear Simulink runs. **All five full comparisons passed with Java disabled**, using the already-built models. From a terminal opened in the package's `matlab` folder, the tested headless command is:

```powershell
matlab -nojvm -batch "addpath(pwd); run_simulink_checks(false); run_pure_lqi_tests"
```

This changes desktop initialization, not the model or solver. Plots/videos were exported in a separate normal MATLAB session. The diagnostic attempts and successful headless log are preserved in `evidence`.

The additional `inner_step` experiments prescribe altitude and bank commands directly, disable outer guidance, and compare the exact fixed LQI inner controller on linear and nonlinear plants. Their MATLAB and Simulink evidence is recorded in `pure_lqi_verification.json`.

The `verify` stage recomputes trim, matrices and gains, repeats 100 perturbed-state comparisons and the full 120-second nominal nonlinear step, and recomputes metrics from all ten saved MATLAB trajectories. It records exactly which evidence is fresh in `results/delivery_verification.json`. The `all` and `numerical` stages also check scaled controllability; `all` includes slide figures and video verification. Run the full Simulink stage separately with Java disabled on this authoring host, as shown above.

For a manual circle run on the independent model:

```matlab
load('../results/design.mat','c','d')
c.name='circle'; c.backend='matlab';
sim('F16_Nonlinear_Autopilot','StopTime','360')
```

For the rounded rectangle, set `c.name='rectangle'` and `StopTime='580'`. The original-core comparison requires MATLAB's current folder at `matlab/legacy`, since the unmodified binary opens `.dat` files relative to that directory. Automated experiments handle this and restore the original folder.

## Model changes and evidence

Internal units are feet, feet/second, lbf and slugs. Aircraft angles/rates are radians and rad/second; surface deflections are degrees. Outputs convert to SI for reporting.

- Independent MATLAB interpolation preserves the original alpha-fastest table ordering and rejects out-of-grid queries.
- High-fidelity `C_Z` pitch-rate damping uses `delta_Czq_lef`, correcting the static-increment substitution in the original source.
- The original source and binary remain unchanged. A verified wrapper applies the equivalent derivative correction; `legacy/nlplant_corrected.c` provides optional corrected C source.
- LEF uses the quasi-steady schedule. The original dynamic LEF filter/actuator is an explicit future extension. The core comparison imposes the same LEF value; it does not claim identity to every block in the full legacy model.
- Trim includes beta, aileron and rudder because the measured high-fidelity tables are slightly asymmetric.
- Actual actuator lags, rate/position limits, integral anti-windup and bounded guidance are explicit.
- Noise is sampled only at controller ticks. The low-pass filter uses an 80 ms time constant and seed 6091.
- Numerical, model-parity, sampled-stability, actuator, path, noise and parameter-stress checks save their results in JSON. The report cites these measured outputs.

If a supported compiler is installed, the optional C correction can be built from `matlab/legacy`:

```matlab
mex('nlplant_corrected.c','-output','nlplant_corrected')
```

This optional build was **not executed** on the authoring host because no C compiler was selected. The delivered numerical results use the verified original-binary wrapper and independent MATLAB backend. Do not apply the wrapper correction again to an already corrected binary. Verify any newly built binary against the independent MATLAB model before adopting it.

## Report and slides

Compile each `.tex` document from `report` with Tectonic or a standard LaTeX toolchain. Keep the adjacent `figures` and `matlab` folders, since the final report includes plots and source listings by relative path. The bundled authoring tools regenerate report numbers from JSON evidence; they are supporting tools, not required to run the controller.

The demonstration videos condense simulation time and use a generic enlarged aircraft marker. They show the recorded trajectory and telemetry, not a scale reconstruction of the F-16 airframe. The 3D view uses a separate vertical scale to reveal metre-level altitude variation against kilometre horizontal distances.

## Team fields and submission

Names supplied: **Pooria Saberi** and **Laura**. Laura's full name, student IDs and individual contributions have not been supplied. The report explicitly reserves these fields for truthful team completion. Review, reproduce and rehearse the work before submission, and follow the course's requirements for acknowledging AI/software assistance.

The course outline requires project selection/group communication by October 29, 2026 at 5:30 pm and final submission/presentation on December 10, 2026. This package does not email the professor, upload to Moodle, or claim human contributions or hardware flight testing.

## Original-source preservation

The user's original folder remains untouched. `evidence/original_sha256.json` records source hashes; `matlab/data` and `matlab/legacy` contain copies of the supplied data/source used for portability. Course model/data attribution remains with the supplied Russell (2003) package and NASA TP-1538 (1979).
