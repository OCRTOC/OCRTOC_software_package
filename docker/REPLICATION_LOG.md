---
venue: RAL
year: 2022
repo: OCRTOC__OCRTOC_software_package
url: https://github.com/OCRTOC/OCRTOC_software_package
commit: 2346ae0
paper: "OCRTOC: A Cloud-Based Competition and Benchmark for Robotic Grasping and Manipulation"
languages: Python
ros: none (HEAD is the 2024 MuJoCo/Gymnasium edition; the paper's 2020/2021 ROS Melodic + Gazebo/Sapien stack is no longer in the repository)
upstream_docker: Dockerfile works (docker/Dockerfile builds, 8.9 GB; prebuilt ocrtoc/ocrtoc2024_mujoco:v3.0 not used)
replication_files: docker/Dockerfile.demo, docker/fetch_materials.sh, docker/demo/{run_demo.sh,run_demo.py,demo_agent.py}
base_image: nvidia/cuda:12.0.0-devel-ubuntu22.04
gpu_required: optional
data: downloaded ocrtoc_materials_mujoco (scenes, object models, targets; 1.44 GB zip from the authors' Google Drive, 1.7 GB unpacked)
demo: official run.py pose-task evaluation of task 1-1-1 (render off, 1 episode) with an idle agent and with a scripted pick-and-place MyAgent (Cartesian DLS IK on the bundled Panda URDF; privileged initial object poses); per-object bounding-box IoU scoring as in the paper
run_command: bash docker/fetch_materials.sh <data> && docker build -f docker/Dockerfile.demo -t osrr/ocrtoc__ocrtoc_software_package:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e MUJOCO_GL=osmesa -v <data>/ocrtoc_materials_mujoco:/opt/ocrtoc/ocrtoc_materials_mujoco:ro osrr/ocrtoc__ocrtoc_software_package:demo
result: partial
result_detail: "official run.py evaluation, task 1-1-1, CPU/OSMesa: idle agent scene score 0.2 (only the clear box already in place) -> scripted pick-and-place agent 0.8 (orion_pie IoU 0.67, two suger_2 0.71/0.84; lying potato chip skipped), 13 min; same agent scores 0.6 on 1-1-2 and 0.4 on 1-1-3 but 0 on 1-2-1/1-2-2/1-3-1/2-1-1 (objects lying or wider than the gripper); GPU path not run (host CDI spec stale); paper competition results not reproducible (no baseline/participant solutions in repo)"
fixes: kinpy needs python3-dev + build-essential to compile transformations; added PyYAML pin; demo pre-creates ocrtoc_env/evaluation (compute_score_pose opens the score file before makedirs); render/debug off and MPLCONFIGDIR set for headless runs; ocrtoc_gym copied to a temp work dir (run.py writes results in-tree); own scripted MyAgent since the only bundled agent is keyboard tele-operation
image_size: 8.5 GB
build_minutes: 8
work_minutes: 110
date: "2026-12-14"
---

## Summary

The repository at HEAD (2346ae0, May 2024) is the **OCRTOC 2024** software package: a
pure-Python MuJoCo 3.1.3 + Gymnasium benchmark for table rearrangement with a simulated
Franka Panda. The paper (RA-L 2022) describes the 2020/2021 editions, which used ROS
Melodic, Gazebo/Sapien and a real robot in the cloud. That stack is gone from the
repository. The local clone is shallow (one commit), and only the old `.gitmodules`
(pddlstream, franka_ros, realsense) remains. The scoring rule is the same as in the paper: each
object's 3-D bounding-box IoU with its target pose, a threshold (0.6 here), and the scene score
as the fraction of objects placed.

The upstream `docker/Dockerfile` builds unchanged. I added a self-contained
`docker/Dockerfile.demo` (same base and pins) and a headless demo. The demo runs the
**official `run.py` evaluation** of task 1-1-1 twice, first with an idle agent and then
with a scripted pick-and-place `MyAgent`. The idle agent scores 0.2 and the scripted
agent 0.8, which is `[demo] RESULT: PASS`. The run is CPU-only with OSMesa rendering, as
non-root, and takes 13 min with `--cpus=3`. I ran nothing against the competition cloud
and registered no account.

The result is **partial**. The repository ships no automatic baseline or participant
solution, only a keyboard tele-operation agent. The paper's results are competition
outcomes of the 2020/2021 teams on the old stack, so they cannot be reproduced. The demo
shows that the benchmark (simulation, controller interface, cameras and scoring) runs end
to end and scores a working agent correctly.

## Repository

- `ocrtoc_gym/run.py`: entry point. It reads `ocrtoc_agent/agent_config.yml` and calls
  `evaluate_agent_pose.evaluate` (pose tasks) or `evaluate_agent_language.evaluate`.
- `ocrtoc_gym/ocrtoc_env/`: the Gymnasium env registration (one env per scene XML found in
  `../ocrtoc_materials_mujoco/scenes`, a path relative to the working directory),
  `FrankaEnv`, and the scoring code (`compute_score_pose.py`, `iou.py`, `box.py`).
  `FrankaEnv` has 7 joint-position actuators plus a gripper force, 50 substeps per action,
  a 10 Hz wall-clock throttle, and RGB-D from a fixed and an in-hand camera at every step.
- `ocrtoc_env/src/example_agent/keyborad_agent.py`: the only agent, terminal tele-operation.
- `tools/setup_env_mujoco.sh`: gdown download of `ocrtoc_materials_mujoco` (Google Drive).
- `docker/Dockerfile`: CUDA 12.0 devel / Ubuntu 22.04 with the pip pins.

## Steps

1. Read README, code and Dockerfile. The README says an NVIDIA GPU is required. In practice
   physics is MuJoCo on the CPU, and the GPU is used only for offscreen camera rendering.
2. **Upstream Dockerfile**: `docker build -f docker/Dockerfile docker` succeeded (8.9 GB).
   I removed the image afterwards.
3. **Materials**: ran gdown in a throw-away `python:3.10-slim` container. The zip is
   1.44 GB (1.7 GB unpacked) and took about 10 min (slow Google Drive). I wrapped this as
   `docker/fetch_materials.sh`.
4. **Dockerfile.demo**: the first build failed in pip:
   `transformations/transformations.c:57:10: fatal error: Python.h: No such file or directory`.
   kinpy pulls `transformations`, which compiles from source. Upstream gets python3-dev
   through pip's recommended packages. Fix: `build-essential python3-dev`. I also added
   OSMesa/EGL libraries, PyYAML, an NVIDIA EGL vendor file, a non-root `USER`, and
   `MPLCONFIGDIR`.
5. **GPU attempt**: every `--gpus all` run on this host fails before the container starts:
   `failed to fulfil mount request: open /usr/lib/x86_64-linux-gnu/libnvidia-egl-wayland.so.1.1.23: no such file or directory`.
   This even happens with `ubuntu:22.04 nvidia-smi` and
   `NVIDIA_DRIVER_CAPABILITIES=compute,utility`. `/var/run/cdi/nvidia.yaml` (Dec 7) is stale:
   the host now has `libnvidia-egl-wayland.so.1.1.24` after a driver update. Regenerating the
   CDI spec needs root, so I left it alone. All runs below use `MUJOCO_GL=osmesa`.
6. **First demo run**: the idle agent's evaluation crashed:
   `FileNotFoundError: .../ocrtoc_env/evaluation/1-1-1_score.txt`.
   This is an upstream bug: `compute_score_pose.calculate_score` opens the file before it
   calls `os.makedirs` on the folder. It only works upstream because the repository ships
   that folder. Fix in the demo: empty the shipped `result/` and `evaluation/` folders but
   keep them. With that fix the idle agent scored 0.2, the same as the sample results
   shipped in the repository (0.2).
7. **Scripted agent**: I wrote it and tuned it in a fast physics-only harness (no
   rendering and no 10 Hz throttle, about 20 s per task; scratch `sim.py`). It reads the
   initial object poses from the scene keyframe, which is privileged information forbidden
   in the competition. It then does top-down grasps across each object's narrow axis, with
   IK by damped least squares on the bundled `panda_arm.urdf` (kinpy, link8; hand at
   link8·Rz(-π/4), TCP 0.1034 m).
   - Joint-space interpolation swerved 2.5 cm while descending and knocked an object over.
     Fix: straight Cartesian lines with IK at every step, plus settle holds.
   - Placements were off by 1.3 to 1.8 cm. A contact trace showed the palm (about 20 cm
     wide) hitting the rim of the clear box target container, so the release height is now
     at least 0.16 m and the grasp is 2 cm above the object centre.
   - Result: sugar IoUs went from 0.46/0.40 to 0.71/0.84, and the scene score from 0.4 to
     0.8.
8. **Final run** through the official `run.py` (render off, 1 episode, `n_cores` 1), as the
   image's non-root user, `--cpus=3`, `NVIDIA_VISIBLE_DEVICES=void`. The output is in
   Result below. The IoUs equal those of the physics-only harness: the simulation is
   deterministic and rendering does not affect it.
9. Other tasks, physics-only harness (idle → scripted): 1-1-1 0.2 → 0.8; 1-1-2 0.2 → 0.6;
   1-1-3 0.2 → 0.4; 1-2-1, 1-2-2, 1-3-1 and 2-1-1 0.0 → 0.0. In those last four, every
   object is lying down, needs re-orientation, or is wider than the gripper, so the agent
   skips it.

Build and run limits: the containers ran with `--cpus=3`. No compilation step accepts a job
count beyond pip's single wheel build.

## Result

```
[demo] task 1_1_1, MUJOCO_GL=osmesa, work dir /tmp/ocrtoc_demo_o02bzh39
[demo][idle] OCROTC task: 1_1_1 average score in  1 episodes is  0.2
[demo] idle     agent: scene score 0.2 (12 s)
[demo][scripted] [agent] plan orion_pie_v1: (-0.080,-0.150,0.050) -> (-0.070,0.350,0.070), dyaw 0.12
[demo][scripted] [agent] skip potato_chip_1_v1: not upright (would need re-orientation)
[demo][scripted] [agent] plan suger_2_v1: (0.120,-0.190,0.050) -> (0.100,0.350,0.070), dyaw -0.25
[demo][scripted] [agent] plan suger_2_v2: (0.100,0.130,0.050) -> (0.100,0.450,0.070), dyaw -0.84
[demo][scripted] mesh_name:clear_box_1, IoU score = 0.9838062403093908
[demo][scripted] mesh_name:orion_pie, IoU score = 0.6713062462633158
[demo][scripted] mesh_name:potato_chip_1, IoU score = 0.0
[demo][scripted] mesh_name:suger_2, IoU score = 0.7127552868241688
[demo][scripted] mesh_name:suger_2, IoU score = 0.835635677533684
[demo][scripted] time cost: 746.2740986347198
[demo][scripted] OCROTC task: 1_1_1 average score in  1 episodes is  0.8
[demo] scripted agent: scene score 0.8 (761 s)
[demo] RESULT: PASS (task 1_1_1: idle 0.2 -> scripted 0.8)
real	12m52.760s
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/OCRTOC__OCRTOC_software_package.git
cd OCRTOC__OCRTOC_software_package
bash docker/fetch_materials.sh <data>          # ~1.4 GB from Google Drive
docker build -f docker/Dockerfile.demo -t osrr/ocrtoc__ocrtoc_software_package:demo .
# CPU (tested):
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e MUJOCO_GL=osmesa \
  -v <data>/ocrtoc_materials_mujoco:/opt/ocrtoc/ocrtoc_materials_mujoco:ro \
  osrr/ocrtoc__ocrtoc_software_package:demo
# GPU (EGL rendering, untested here):
docker run --rm --gpus all \
  -v <data>/ocrtoc_materials_mujoco:/opt/ocrtoc/ocrtoc_materials_mujoco:ro \
  osrr/ocrtoc__ocrtoc_software_package:demo
```

Options: `-e DEMO_TASK=1_1_2`, `-e DEMO_OUT=/out -v <out>:/out` (keeps the work dir with
`idle.log`, `scripted.log`, `result/` and `evaluation/` files), `-e DEMO_TIMEOUT=1800`.

## Limitations / notes

- The code is the 2024 MuJoCo edition, not the ROS/Gazebo/Sapien system evaluated in the
  paper. The paper's tables are competition outcomes of participant teams and cannot be
  re-run.
- The scripted agent is **not** a valid OCRTOC solution: it uses the objects' initial poses
  from the scene file, which the README forbids. It exists only to exercise the
  benchmark's control and scoring pipeline. It handles only upright objects narrower than
  7.5 cm.
- About 0.8 s per step on CPU because of OSMesa rendering of 4 images per step; the
  10 Hz throttle only matters with GPU rendering. 1-1-1 takes about 1000 steps.
- GPU path not tested because the host's NVIDIA CDI spec is stale (see step 5). A CPU-only
  path exists and is the one tested.
- Upstream bug (reported as an observation): `compute_score_pose.py` /
  `compute_score.py` open `evaluation/<task>_score.txt` before creating the folder.
  `compute_score.py` also uses `ax.w_xaxis`, which was removed in matplotlib 3.9 (pinned
  version); it is only reached with `debug: True`.
- Not submitted anything to the OCRTOC cloud; no account registered.

## Reviewer note (main session, 2026-12-14)
Partial confirmed. The repository at HEAD is the 2024 MuJoCo/Gymnasium edition, not the 2020/2021 ROS/Gazebo/Sapien stack the paper describes, and it ships no baseline or participant solution, so no number from the paper could be compared. The scripted agent reads object poses from the scene file, which the competition forbids. It only exercises the simulator, controller and the official IoU scoring end to end, so its scores (0.8 on 1-1-1) are not a method result.
