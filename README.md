# MECH 6091 – F-16 Flight Control Project (Fall 2026)

Team: Ogechi Amajuoyi, Pooria Saberi · Prof. Youmin Zhang · Due Dec. 10, 2026

Option 2: model the F-16, linearize it at a trim point, design SAS + autopilots,
and test them on the linear (3e) and nonlinear (3f) models.

## Folders

| Folder | What goes in it | Outline step | Owner |
|---|---|---|---|
| course_model/ | The professor's F-16 package, unchanged | 0 | Both |
| model/ | Our own 6-DOF block (1b) and force/moment blocks (2c) | 1b, 2c | Ogechi (1b), Pooria (2c) |
| trim/ | Trim script and the trim values | 2c | Pooria |
| linear/ | Linearization, A/B/C/D, mode tables | 2d | Ogechi (long.), Pooria (lat.) |
| control/longitudinal/ | Alpha/q SAS, pitch, altitude and speed hold | 3 | Ogechi |
| control/lateral/ | LQI roll SAS, roll-angle hold | 3 | Pooria |
| sim/ | Closed-loop runs: linear (3e), nonlinear (3f), noise (3h) | 3e–3h | Both |
| figures/ | Every plot used in the report or slides | all | Both |
| report/ | Report and slides drafts | 4 | Both |

## Rules

1. Read handoff.md before starting work: it holds the shared trim, units, state order and signs.
2. Pull before you start, commit and push when you stop.
3. One owner per .slx file. Simulink files cannot be merged, so never edit the
   other person's .slx at the same time; ask first.
4. Never edit files in course_model/. Copy them into another folder first.
