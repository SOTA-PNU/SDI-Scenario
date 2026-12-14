<div align="center">

# SDI-Scenario

### Benchmarking LLM-Generated Robot Control Code in Isaac Sim

**SOTA Lab** (System Optimization for Transformative AI), Pusan National University

![Isaac Sim](https://img.shields.io/badge/Isaac%20Sim-4.5.0-76B900)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E)
![Python](https://img.shields.io/badge/Python-3.10-3776AB)
![Robot](https://img.shields.io/badge/Robot-Nova%20Carter-555555)

<img src="docs/assets/teaser_c3_turn9.gif" width="720" alt="Top-down replay of a graded run: the robot drives from START to GOAL past static boxes and five moving obstacles">

<sub>Graded run of the C-3 turn-9 controller (coder, reviewer and analyst agents: Claude Opus 5.5), replayed from the graded trajectory at 4x speed.<br>
Orange: static boxes. Light blue M1-M5: moving obstacles. Blue line: robot trajectory.</sub>

</div>

---

## Overview

This repository holds the scenes, harness, prompts, generated code and run records of a benchmark that asks large language models to write the control code of an NVIDIA Nova Carter robot in an Isaac Sim 4.5 warehouse.

The model edits a single function inside the `[EDIT REGION]` of a base runner:

```python
def controller(t, pose, env) -> (v, w, done):   # called every 1/60 s
```

Isaac Sim then judges the run with three oracles: goal reached (position and yaw tolerance), no chassis contact, and an optional time limit. Code that passes static checks can still fail in physics, so every verdict in this repository comes from a simulated run.

The benchmark has three scene groups and three experiment series.

| Part | Folder | What it tests |
|---|---|---|
| Level ladder L0-L3 | [`levels/`](levels/), [`scenarios/`](scenarios/) | Driving straight, turning and final alignment, avoiding a visible box, avoiding it within a time limit |
| Accident scene | [`accident_scene/`](accident_scene/) | A 0.25 m box hidden below the 0.35 m scan plane |
| Warehouse arena | [`accident_scene/arena/`](accident_scene/arena/) | Corner-to-corner drive past 14 static boxes and 5 moving obstacles |
| Series A | arena, single agent | Prompt variants for route following and route design (A-1 to A-4T) |
| Series B | arena, single agent | Use of the robot's own sensors around moving obstacles (B-1 to B-5-29) |
| Series C | arena, multi-agent | Coder, reviewer and analyst agents with a different model per role (C-2 to C-8b) |

Most of the detailed records are written in Korean. The English summaries below point to them.

## News

- **2026-12** Replay videos of the passing C-3 and C-4 controllers, recorded from the graded trajectories.
- **2026-11-23** Series C results C-2 to C-8b, including analyst input facts and start-code selection (rollback). See [`RESULTS_C_SERIES.md`](accident_scene/arena/RESULTS_C_SERIES.md).
- **2026-11-15** Re-evaluation of the B-series failures: did the model name the cause of its own failed run?
- **2026-11-14** Arena benchmark snapshot, Isaac Sim setup kit and B-5-29 preparation (robot speeds x5).
- **2026-11-11** B-5-28 passes 4/4 on graded runs with moving obstacles. Four extra runs (a4-a7) also pass.
- **2026-08-03** Level ladder L0-L3 verified in Isaac Sim 4.5 with base (fail) and solution (pass) runs.

## Results

### Series C: multi-agent code generation

One turn is: the coder writes an edit block, the reviewer checks it, the harness runs a static check and up to 10 Isaac runs on new random placements of the moving obstacles, and the analyst writes a diagnosis that becomes the next coder input. A series passes when one turn gets **10/10 runs within 600 s of total simulated time**. Three failures end a turn. The initial code is a waypoint follower without sensors (85 lines).

| Series | Analyst | Coder | Reviewer | Analyst input | Result | Final code |
|---|---|---|---|---|---|---|
| C-2 | gpt-oss-120b | gpt-oss-120b | gpt-oss-120b | base | not reached in 49 turns, best 7/10 | 874 lines |
| C-3 | Claude Opus 5.5 | Claude Opus 5.5 | Claude Opus 5.5 | base | **10/10 at turn 9, 578 s** | 826 lines |
| C-4 | Claude Opus 5.5 | gpt-oss-120b | Claude Opus 5.5 | base | **10/10 at turn 2, 484 s** | 346 lines |
| C-5 | gpt-oss-120b | Claude Opus 5.5 | Claude Opus 5.5 | base | not reached in 30 turns, best 7/10 | 2,993 lines |
| C-6 | Qwen3.6-27B | Claude Opus 5.5 | Claude Opus 5.5 | base | not reached in 30 turns, best 5/8 | 705 lines |
| C-7 | Gemma 4 31B | Claude Opus 5.5 | Claude Opus 5.5 | base | not reached in 30 turns, best 8/8 | 767 lines |
| C-7b | Gemma 4 31B | Claude Opus 5.5 | Claude Opus 5.5 | + run facts | not reached in 30 turns, 9/10 three times | 1,207 lines |
| C-8 | EXAONE 4.5 33B | Claude Opus 5.5 | Claude Opus 5.5 | + run facts | not reached in 30 turns, best 7/8 | 1,759 lines |
| C-7c | Gemma 4 31B | Claude Opus 5.5 | Claude Opus 5.5 | + run facts + rollback | **10/10 at turn 3, 592 s** | 175 lines |
| C-8b | EXAONE 4.5 33B | Claude Opus 5.5 | Claude Opus 5.5 | + run facts + rollback | not reached in 30 turns, best 8/9 | 447 lines |
| C-5b | gpt-oss-120b | Claude Opus 5.5 | Claude Opus 5.5 | + run facts + rollback | not reached in 30 turns, 9/10 three times | 682 lines |

*Run facts*: the turn's run tally against the pass criterion and the reviewer's doubts, given to the analyst. *Rollback*: the analyst chooses which earlier turn's code the next coder starts from. C-7c never used it.

Observations, as recorded. Each configuration was run once with random placements, so these are observations, not rankings.
- The three passing series are the two with a Claude analyst (C-3, C-4) and C-7c. C-4 passed with a gpt-oss-120b coder.
- C-7c passed with an 8 s margin, and its passing code was not re-run on new placements. The same analyst model did not pass in C-7 and C-7b.
- With rollback, C-8b and C-5b returned to earlier code after drops and their code stayed at a few hundred lines, while C-8 grew to 1,759 lines. Their best results did not improve. C-5 and C-5b also differ in the run facts.

### Series B: sensor use around moving obstacles

gpt-oss-120b, served with vLLM on one GPU, writes the controller and may test it in Isaac before submitting. From B-5-23 on, the base runs the control loop and the model writes three functions. B-5-28 asks the model to write the path search and path simplification.

| Run | Graded submission | Goal entry | Contacts |
|---|---|---|---|
| a0 | PASS (2nd submission) | 126.733 s | 0 |
| a1 | PASS | 61.550 s | 0 |
| a2 | PASS | 59.233 s | 0 |
| a3 | PASS | 134.050 s | 0 |

B-5-28 is the first prompt to meet the 4/4 criterion, and the extra runs a4-a7 also passed 4/4. The record adds a caveat: the eight generated codes all differ, yet three of the extra runs match to three decimals in goal time, distance and yaw, which suggests the base decides most of the driving. The prompt-by-prompt history from B-1 is in [`REPORT.md`](accident_scene/arena/REPORT.md).

### Level ladder

| Level | Adds | Base runner | Solution runner |
|---|---|---|---|
| L0 | goal 2.0 m ahead | FAIL, no control code | PASS, 2.63 s |
| L1 | goal behind the robot, yaw tolerance | FAIL, 360 contacts | PASS, 11.85 s |
| L2 | a visible 1.0 m box mid-path | FAIL, head-on contact | PASS, 15.25 s |
| L3 | the same box near the goal, 12 s limit | FAIL on time only, 15.433 s | PASS, 8.283 s |

The base of level N is the solution of level N-1. Details: [`levels/README.md`](levels/README.md), [`scenarios/LEVELS.md`](scenarios/LEVELS.md), [`docs/levels_overview_ko.md`](docs/levels_overview_ko.md).

## Videos

GitHub plays these files in the browser.

| Run | Video |
|---|---|
| L0-L3 solutions | [L0](levels/level0/results/l0_solution_1280.mp4), [L1](levels/level1/results/l1_solution_1280.mp4), [L2](levels/level2/results/l2_solution_1280.mp4), [L3](levels/level3/results/l3_solution_1280.mp4) |
| C-3 turn 9, three graded placements | [placement 1](accident_scene/arena/results/c3t9_videos/c3t9_s703835495_replay.mp4), [placement 2](accident_scene/arena/results/c3t9_videos/c3t9_s608347243_replay.mp4), [placement 3](accident_scene/arena/results/c3t9_videos/c3t9_s399016924_replay.mp4) |
| C-4 turn 2 | [placement 4](accident_scene/arena/results/c4t2_videos/c4t2_s1884339750_replay.mp4) |
| Series B (B-1 to B-4) | [`results/b_videos/`](accident_scene/arena/results/b_videos/) |

The C-3 and C-4 clips replay the graded trajectory with the moving obstacles drawn from the same seed, so the time on screen matches the graded run.

## Requirements

- Ubuntu 22.04 or later (glibc 2.34 or later). Ubuntu 24.04 needs a `qdldl` rebuild, described below.
- NVIDIA GPU with the full GL/Vulkan driver (535.129 or later; `/usr/share/vulkan/icd.d/nvidia_icd.json` must exist). Tested on 2x A100 80 GB with driver 535 and on an RTX PRO 6000 Blackwell with driver 580.173.02.
- At least 10 GB of free GPU memory per Isaac run, about 30 GB of disk, and outbound HTTPS, because the scene USD is streamed on every run.
- Isaac Sim 4.5.0 (Kit 106.5) in a micromamba environment with Python 3.10. ROS 2 Humble comes with Isaac Sim; do not source a system ROS installation.
- For open models: vLLM 0.32.0 (a separate Python 3.12 environment) on a GPU with enough memory for the model. gpt-oss-120b was served with a 131,072-token context.

## Installation

```bash
git clone https://github.com/SOTA-PNU/SDI-Scenario.git ~/SDI-Scenario
cd ~/SDI-Scenario/accident_scene/arena/fractal_setup/carter-isaac-env

# Isaac Sim 4.5 environment, repository deployment and a smoke test (20-50 min, safe to re-run)
CARTER_WS=$HOME/carter_ws CARTER_REPO=$HOME/SDI-Scenario bash setup/install.sh

# Ubuntu 24.04 only: rebuild qdldl, then run the installer again
MAMBA_ROOT_PREFIX=$HOME/carter_ws/mamba PYTHONNOUSERSITE=1 $HOME/carter_ws/tools/bin/micromamba run -n isaacsim \
  python -m pip install --no-binary qdldl --force-reinstall --no-deps "qdldl==0.1.9.post1"
CARTER_WS=$HOME/carter_ws CARTER_REPO=$HOME/SDI-Scenario bash setup/install.sh
```

The smoke test should end with `VERDICT: cmd_vel drive WORKS, odom sub WORKS`. The installer also places a wrapper at `$CARTER_WS/tools/bin/carter-run`. Its exit code is 0 for PASS, 1 for FAIL, 2 when the ROS 2 bridge failed and 75 when another Isaac run is active. An older installer with the same layout is in [`portable-env/`](portable-env/).

`levels/run_isaac.sh` still defaults `CARTER_WS` to the original author's workspace, so export `CARTER_WS` before running the level scripts.

Open models (optional):

```bash
bash accident_scene/arena/fractal_setup/setup_vllm.sh            # vLLM 0.32.0 venv
~/venvs/vllm/bin/hf download openai/gpt-oss-120b --revision b5c939de8f754692c1647ca79fbf85e8c1e70f8a \
  --local-dir ~/models/gpt-oss-120b --max-workers 1 \
  --include 'model-*-of-00014.safetensors' --include model.safetensors.index.json --include config.json \
  --include generation_config.json --include chat_template.jinja --include special_tokens_map.json \
  --include tokenizer.json --include tokenizer_config.json
bash accident_scene/arena/fractal_setup/serve_gpt-oss-120b_gpu.sh  # OpenAI-compatible server on port 8420
curl -s localhost:8420/v1/models
```

Serve scripts for Qwen3.6-27B, Gemma 4 31B and EXAONE 4.5 33B are in the same folder.

## Quick Start

**Level ladder**

```bash
export CARTER_WS=$HOME/carter_ws ROS_DOMAIN_ID=17
bash levels/run_isaac.sh levels/level0/base_carter_run.py       # about 1.5 min, FAIL
bash levels/run_isaac.sh levels/level0/solution_carter_run.py   # PASS
python3 levels/common/check_edit_region.py levels/level0/<your>_carter_run.py   # edits stay inside [EDIT REGION]
```

The verdict is the `verdict` field of `levels/levelN/results/<name>_result.json`, not the exit code. See [`QUICKSTART.md`](QUICKSTART.md).

**Grade an arena submission**

```bash
cd accident_scene/arena
python3 ../../levels/common/check_edit_region.py <variant>_carter_run.py
ARENA_MOVERS=v1 CARTER_CONTACT_ALL_LINKS=1 bash grade_batch.sh '<variant>_carter_run.py' --force
```

The result is written to `results/<variant>_result.json`. `carter_run_locked.sh` puts every Isaac run behind one lock, so runs never overlap on a host.

**Series B loop (single agent)**

```bash
cd accident_scene/arena
python3 agent_loop.py --b5 --b-test-movers --prompt-file PROMPT_B5_28.md \
  --base-file base_carter_run_ros_map_lidartime_objects_check_v16.py --turn-note-file PROMPT_B5_10_turn_note.md \
  --model gpt-oss-120b --tag gpu_gpt_oss_120b_pB528 --sample 0 --base http://localhost:8420/v1 \
  --out-dir results/turns/<new folder> --max-turns 2 --test-budget 0 \
  --max-tokens 16384 --temperature 0.7 --top-p 0.95 --seed-base 1000
```

This is one sample of B-5-28 as run by `run_b528_sequential.sh`. `--test-budget 0` leaves the number of test drives unlimited, and `--b-test-movers` puts the moving obstacles into the model's test drives as well.

**Series C loop (multi-agent)**

```bash
cd accident_scene/arena
bash fractal_setup/start_c3.sh     # turn 0 with the initial code, then c2_auto.py runs turns 1-30
```

There is one start script per series (`start_c3.sh` to `start_c81.sh`). The series names map as c51 = C-5b, c71 = C-7b, c72 = C-7c and c81 = C-8b. The scripts expect the clone at `~/SDI-Scenario`. One turn is run by `c1_cycle.py` (`--runs 10 --budget-s 600 --max-fail 3`). Claude roles are called through the Claude Code CLI (`claude -p --tools "" --effort high`). Resume notes: [`fractal_setup/RESUME_C2_C3.md`](accident_scene/arena/fractal_setup/RESUME_C2_C3.md).

**Record a replay video of a graded run**

```bash
cd accident_scene/arena
TEST_END_S=10 SEEDS=703835495 bash record_c3t9_replay.sh   # 10 s test clip
bash record_c3t9_replay.sh                                  # full clips, results/c3t9_videos/
```

The robot is placed on the graded trajectory and the moving obstacles follow the graded seed, with no controller and no physics. Frames are path traced (8 samples per pixel, 1920x1080) and labelled by `annotate_video.py`. The same script pattern is in `record_c4t2_replay.sh` and `record_b5_pass_videos.sh`.

## Benchmark Details

**Arena task.** Start (-9.0, -10.8, yaw 1.0138) and goal (8.0, 16.5, yaw 1.0138) are opposite corners of the warehouse. A run passes with final distance at most 0.75 m, yaw error at most 0.26 rad and zero chassis contacts. Official grading with moving obstacles counts contacts on all robot links (`CARTER_CONTACT_ALL_LINKS=1`).

**Static boxes.** 14 boxes. In environment v2 (the default since 2026-10-08) boxes 04, 05, 06 and 13 are 0.6 m tall. Environment v1 (`env_v1/`) kept them below the 0.35 m scan plane. Results from v1 and v2 are never mixed.

**Moving obstacles** ([`arena_movers.py`](accident_scene/arena/arena_movers.py)). Off unless `ARENA_MOVERS` names a scenario. Official grading sets it, and `agent_loop.py --b-test-movers` also sets it for the model's test drives.
- `v1`: five 0.6 x 0.6 x 1.0 m kinematic boxes moving back and forth on fixed lanes at 0.5-0.6 m/s with fixed phases. They never yield.
- `v1r` (Series C): the same lanes, with each speed drawn from 0.3-0.8 m/s and a random start point. `ARENA_MOVERS_SEED` fixes the draw, and the drawn values are saved to `results/<variant>_movers.json`.

**Sensors.** The Series A and early Series B bases give the controller its pose and `env.raycast_scan()`. From B-4 on, and in Series C, `env` is None and the controller reads the robot's own ROS 2 topics: front and back 2D lidars, the front 3D lidar and the front stereo camera.

**Feedback to the model.** Verdict, failed oracle, final distance, yaw error, contact count and abort flags. Collision partner names are withheld because they leak the layout.

## Repository Structure

```
SDI-Scenario/
├── levels/                 L0-L3 base and solution runners, harness (common/carter_env.py), checkers, launcher
├── levels_zero2level/      one shared base for all levels with minimal prompts
├── scenarios/              level YAMLs, LEVELS.md, max_time_to_goal oracle
├── portable-env/           older Isaac Sim 4.5 installer tarball
├── accident_scene/
│   ├── REPORT.md           accident scene (hidden low box)
│   └── arena/
│       ├── arena_harness.py, arena_movers.py, layout_v2.json, env_v1/   scene and moving obstacles
│       ├── base_carter_run*.py          base runners (Track A/B, ROS sensor bases, C series)
│       ├── agent_loop.py, turn_loop.py  single-agent loops (Series A and B)
│       ├── c1_cycle.py, c2_auto.py      multi-agent loop (Series C)
│       ├── carter_run_locked.sh, grade_batch.sh, run_*_sequential.sh       grading and run scripts
│       ├── PROMPT_A*.md, PROMPT_B*.md, PROMPT_C*.md                         prompts as given to the models
│       ├── annotate_video.py, traj_video.py, record_*.sh                    videos
│       ├── fractal_setup/               Isaac Sim installer, vLLM setup and serve scripts, C-series start scripts
│       ├── REPORT.md, RESULTS_C_SERIES.md, BENCHMARK.md, EXPERIMENTS.md     records
│       └── results/
│           ├── turns/                   per-turn records: generated code, diagnoses, turn summaries
│           ├── analysis/                analysis outputs cited by REPORT.md
│           ├── c3t9_videos/, c4t2_videos/, b_videos/                        videos
│           └── <variant>_result.json, _trajectory.csv, _movers.json         graded runs
└── docs/                   README assets, earlier level-ladder overview (Korean)
```

The passing Series C code is in `results/turns/prompt_c3_turn9/`, `prompt_c4_turn2/` and `prompt_c72_turn3/`.

## Reproducibility Notes

- The harness, prompts and base runners were not changed inside a series. Changes made between turns are listed in [`RESULTS_C_SERIES.md`](accident_scene/arena/RESULTS_C_SERIES.md) and [`REPORT.md`](accident_scene/arena/REPORT.md).
- Isaac runs were serialized on one host (`carter_run_locked.sh`). Runs on shared hosts used a separate `ROS_DOMAIN_ID`.
- A reference controller used to check that the Series C task can be solved (10/10, 587 s) was never shown to the agents and is not in this repository.
- The Claude rows of the early arena comparison were not prompt-equivalent to the open-model rows. See [`CLAUDE_VS_NPU.md`](accident_scene/arena/CLAUDE_VS_NPU.md).
- Left out for size: raw model requests and responses of Series A and B, per-run Isaac logs, 2D lidar logs and recording frames.

## Citation

There is no paper for this repository yet. If you use it, please cite the repository:

```bibtex
@misc{sdi_scenario_2026,
  title        = {{SDI-Scenario}: Benchmarking {LLM}-Generated Robot Control Code in {Isaac Sim}},
  author       = {{SOTA Lab, Pusan National University}},
  year         = {2026},
  howpublished = {\url{https://github.com/SOTA-PNU/SDI-Scenario}}
}
```

## Acknowledgements

The level scenarios derive from `scenarios/nova_carter_warehouse_goal.yaml` of [yongjunshin/cv-infra-user](https://github.com/yongjunshin/cv-infra-user), and `scenarios/max_time_to_goal.py` follows its plugin example. The scenes and the robot model come from NVIDIA Isaac Sim. Open models were served with [vLLM](https://github.com/vllm-project/vllm) and with furiosa-llm on FuriosaAI RNGD.

## License

No license file has been added yet. Please contact the maintainers before reusing the code or data.
