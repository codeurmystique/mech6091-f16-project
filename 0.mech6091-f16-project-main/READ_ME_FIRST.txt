MECH 6091 F-16 project - GitHub upload for Nov 29, 2026 (put together with Claude)

This zip mirrors the GitHub repo "mech6091-f16-project". Upload each folder's
files into the folder with the same name on GitHub
(open the folder -> Add file -> Upload files -> drag -> Commit changes).
Files with the same name are replaced automatically.

  handoff.md                      -> main page (replaces the old one)
  report/                         -> main.tex, refs.bib, preview_report.pdf,
                                     MECH6091_Files_and_Step_Explanations.pdf (for Pooria)
  sim/                            -> F16_step0_report_figure.m
  linear/                         -> F16_step2d_linearize.m, F16_step2d_linear_blocks.m
  model/                          -> 12 functions + F16_step1b_2c_superblock.m
  control/longitudinal/           -> F16_step3_pitchSAS.m
  course_model/                   -> NOTHING (professor's files stay unchanged)

ALSO upload from your laptop (they were made by MATLAB there, not in this zip):
  linear/   F16_linear_lon.slx, F16_linear_lat.slx   (MECH6091\linear)
  model/    F16_ours.slx                              (MECH6091\model)
  figures/  drag these whole folders from MECH6091\figures:
            step0, step2d (includes step2d_results.mat), step2d_blocks,
            step1b, step3_pitchSAS   (PNG files; .fig files optional)

Separately, for Overleaf (Pooria): MECH6091_Report_Skeleton.zip
  -> Overleaf: New Project -> Upload Project.

Next session (Thursday): Step 3 design, part 2 - pitch-attitude hold.
