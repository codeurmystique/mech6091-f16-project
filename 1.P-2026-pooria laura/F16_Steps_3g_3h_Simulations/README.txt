MECH 6091 - Steps 3g and 3h, lateral bank hold

Report: the Overleaf ZIP contains main.tex, step3g.tex, step3h.tex and figures/.
For your existing report, upload step3g.tex, step3h.tex and figures, then place
\input{step3g} below the existing Step 3g heading and \input{step3h} below
the Step 3h heading. The report subsections cover the lateral-loop contribution.

To reproduce the nonlinear simulations:
1. Place F16_step3gh.m and F16_step3h_figures.m together on the MATLAB path.
2. Set projectRoot to the team directory containing course_model and figures.
3. Set baselineDir to one completed Step 3f output folder containing both
   F16_step3f_nonlinear_bank.mdl and step3f_results.mat from the same run.
4. In MATLAB:
   runDir = F16_step3gh(projectRoot,baselineDir);
   F16_step3h_figures(runDir);
5. The new folder contains the per-run metrics, histories, model and two plots.
   The saved model opens with the nominal, noise-free settings. The runner sets
   the command, seed-specific noise and filter switch per scenario. Seed 0
   denotes a clean signal. The chosen noise levels are hypothetical test inputs.

All sensor and actuator perturbations are for the MECH 6091 numerical simulation.
The run uses the existing course package (Windows nlplant MEX, HIFI tables and
actuator library), MATLAB/Simulink R2022b and the saved Step 3f operating point.

