# levels/

This folder now holds only the harness that the warehouse arena in `accident_scene/arena/` runs on.

| File | Used by |
|---|---|
| `run_isaac.sh` | the installed `carter-run` wrapper, which every arena test drive and grading goes through |
| `common/carter_env.py` | `accident_scene/arena/arena_harness.py` and every recorded `*_carter_run.py` runner, which add `levels/common` to their import path |
| `common/check_edit_region.py` | the submission gate in `accident_scene/arena/turn_loop.py` and `static_screen.py` |
| `common/probe_scene.py` | the smoke test of the installer kit (`accident_scene/arena/fractal_setup/carter-isaac-env/setup/30_smoke_test.sh`) |

Do not rename, move or empty this folder. The wrapper path, the runners' import path and the installer's check for an existing `levels/common` all depend on it. If `levels/common` is missing, the installer copies its own payload over the checkout.

The L0-L3 level ladder that used to live here (base and solution runners, results, videos, ladder checkers) and the folders `levels_zero2level/`, `scenarios/` and `portable-env/` were removed in 2026-12 because they are no longer developed. They are in the git history, for example `git show 9f59125:levels/README.md`.
