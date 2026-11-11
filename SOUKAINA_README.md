# Group 3 — Soukaina's contribution (B1–B4)

This archive contains **only files for Soukaina's contribution**. It intentionally excludes the original Group 1 files, Group 2 files, and Aya's `draft2.py`. It is **not** a standalone repository: the code runs inside the team's repository after everyone's original files are present.

## Files and responsibilities

- `src/symbolic_control/mission/product_system.py` — B1 product states; B2 nondeterministic product transitions; Group 2 transition/solver adapters.
- `src/symbolic_control/mission/dynamic_controller.py` — B3 command selection and B4 memory-aware controller; independently checks selected commands against their possible successors.
- `src/symbolic_control/mission/robust_validation.py` — validates a finite robust controller's rank, fixed point, admissible commands, and winning initial set.
- `src/symbolic_control/mission/__init__.py` — public exports for the owned mission modules.
- `examples/soukaina_integration.py`, `examples/soukaina_formal_validation.py` — reproducible integration/verification scripts.
- `soukaina_paper_robust_GROUP2_VERIFIED.py` — robust synthesis for the full paper grid, integrating the original Group 2 transition function and Aya's original synthesis; independent small real-graph check of Group 2's completed reachability solver.
- `tests/test_soukaina_*.py` — your automated integration and validation tests.
- `notebooks/Soukaina_Group3_Complete.ipynb` — original B1–B4 explanations, runnable lightweight tests, and final test findings.

## Local full-grid result (6 November 2026)

The following output was reproduced by the student on a **separate local test copy** using Group 1's proposed, control-specific derivative bound:

| Measure | Observed value |
| --- | ---: |
| Paper-grid robot states (including outside) | 300,001 |
| Controls | 15 |
| Group 2 successor entries | 205,697,663 |
| Aya synthesis fixed-point iterations | 33 |
| Robust winning initial robot cells | **211,248** |
| Winning paper reference initial conditions | **3 / 3** |
| Selected action successor checks | **201 checked, PASS** |

**Important scope:** Aya's vectorized synthesis calculated the full-grid controller. The completed Group 2 reachability solver was independently compared on a real paper-grid subgraph, *not* run over the full graph. Group 2's original transition adapter was used for the full graph. The finite-state result does not constitute independent numerical certification of Group 1's floating-point enclosures.

## Team dependency — no teammate edits in this archive

Before reproducing the full-grid result, Group 1 must approve and apply **in its own source file**:

`src/symbolic_control/overapproximation.py` within `reachable_box_unwrapped()`:

```diff
- dx, dw = derivative_bounds(model)
+ dx, dw = derivative_bounds(model, u)
```

Group 1 should regenerate its affected demo JSON snapshot and run its tests. Group 2 and Aya's implementations do not need to be modified for this verified integration, but should rerun their checks after the changed Group 1 abstraction is merged. Do **not** stage or commit Group 1's change as part of your work.

## Commands (from repository root, after Group 1 approval)

```cmd
python -m unittest discover -s tests -v
python soukaina_paper_robust_GROUP2_VERIFIED.py --check
python soukaina_paper_robust_GROUP2_VERIFIED.py --entire --save full_robot_controller.npz
```

The last command is very RAM-intensive; it has already completed once on the student's laptop. The generated `full_robot_controller.npz` is a result file on that laptop and **is not included in this ZIP**. Keep it as evidence; don't accidentally commit a large binary to GitHub.

## Safe Git procedure

Copy the files to your team repository, preserving their relative paths. Run `git status`, inspect the diff, and explicitly stage **only** the paths contained in this archive. Never use `git add .` for the team repository. Check `git diff --cached --name-only` before committing. Confirm Aya's actual `draft2.py` import path matches the path already used in the shared repository.
