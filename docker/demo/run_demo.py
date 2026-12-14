"""Headless OCRTOC demo: run the official run.py evaluation with two scripted agents.

1. copies ocrtoc_gym to a work directory (DEMO_OUT or a tempfile dir) and links the
   materials next to it, so results/evaluation files are written there;
2. installs demo_agent.py as ocrtoc_agent/agent_builder.MyAgent;
3. runs `python3 run.py -c <config>` (render off, debug off, 1 episode) with the idle agent
   (score of the untouched scene) and with the scripted pick-and-place agent;
4. PASS if both runs finish and the scripted agent scores higher than the idle one.
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time

import yaml

ROOT = os.environ.get("OCRTOC_ROOT", "/opt/ocrtoc")
MATERIALS = os.environ.get("OCRTOC_MATERIALS", os.path.join(ROOT, "ocrtoc_materials_mujoco"))
TASK = os.environ.get("DEMO_TASK", "1_1_1")
HERE = os.path.dirname(os.path.abspath(__file__))

BUILDER = '''from ocrtoc_agent.demo_agent import IdleAgent, ScriptedPickPlaceAgent


class MyAgent(ScriptedPickPlaceAgent if "{mode}" == "scripted" else IdleAgent):
    pass
'''


def run_mode(work, mode):
    gym_dir = os.path.join(work, mode, "ocrtoc_gym")
    shutil.copytree(os.path.join(ROOT, "ocrtoc_gym"), gym_dir)
    os.symlink(MATERIALS, os.path.join(work, mode, "ocrtoc_materials_mujoco"))
    agent_dir = os.path.join(gym_dir, "ocrtoc_agent")
    shutil.copy(os.path.join(HERE, "demo_agent.py"), agent_dir)
    with open(os.path.join(agent_dir, "agent_builder.py"), "w") as f:
        f.write(BUILDER.format(mode=mode))
    # Drop the sample outputs shipped in the repo but keep the folders: compute_score_pose
    # opens evaluation/<task>_score.txt before it creates the folder.
    for sub in ("result", "evaluation"):
        folder = os.path.join(gym_dir, "ocrtoc_env", sub)
        shutil.rmtree(folder, ignore_errors=True)
        os.makedirs(folder)
    with open(os.path.join(agent_dir, "agent_config.yml")) as f:
        cfg = yaml.safe_load(f)
    cfg.update(render=False, debug=False, n_episodes=1, n_cores=1, env=[TASK])
    cfg_path = os.path.join(work, mode, "demo_config.yml")
    with open(cfg_path, "w") as f:
        yaml.safe_dump(cfg, f)
    t0 = time.time()
    proc = subprocess.run([sys.executable, "run.py", "-c", cfg_path], cwd=gym_dir,
                          capture_output=True, text=True, check=False)
    dt = time.time() - t0
    log = proc.stdout + proc.stderr
    with open(os.path.join(work, mode + ".log"), "w") as f:
        f.write(log)
    for line in log.splitlines():
        if line.startswith(("[agent]", "OCROTC task", "mesh_name", "time cost")):
            print("[demo][{}] {}".format(mode, line))
    m = re.search(r"average score in\s+\d+\s+episodes is\s+([0-9.eE+-]+)", log)
    if proc.returncode != 0 or m is None:
        print("[demo][{}] run.py failed (rc={}):\n{}".format(mode, proc.returncode, log[-3000:]))
        return None, dt
    return float(m.group(1)), dt


def main():
    if not os.path.isdir(os.path.join(MATERIALS, "scenes")):
        print("[demo] materials not found at {} (mount ocrtoc_materials_mujoco there)".format(MATERIALS))
        print("[demo] RESULT: FAIL")
        return 1
    work = os.environ.get("DEMO_OUT") or tempfile.mkdtemp(prefix="ocrtoc_demo_")
    os.makedirs(work, exist_ok=True)
    print("[demo] task {}, MUJOCO_GL={}, work dir {}".format(TASK, os.environ.get("MUJOCO_GL"), work))
    scores = {}
    for mode in ("idle", "scripted"):
        score, dt = run_mode(work, mode)
        scores[mode] = score
        print("[demo] {:8s} agent: scene score {} ({:.0f} s)".format(mode, score, dt))
    ok = None not in scores.values() and scores["scripted"] > scores["idle"]
    print("[demo] RESULT: {} (task {}: idle {} -> scripted {})".format(
        "PASS" if ok else "FAIL", TASK, scores["idle"], scores["scripted"]))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
