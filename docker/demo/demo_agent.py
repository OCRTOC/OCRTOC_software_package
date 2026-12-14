"""Scripted agents for the OCRTOC MuJoCo benchmark (replication demo only).

IdleAgent keeps the robot at its home pose and declares the task done at once; it gives the
score of the untouched scene. ScriptedPickPlaceAgent does top-down pick-and-place of the
objects whose target pose is upright, with joint targets from damped least-squares IK on
the bundled panda_arm.urdf (kinpy) and linear interpolation in joint space.

ScriptedPickPlaceAgent reads the initial object poses from the scene file (keyframe 0).
That is privileged information which the OCRTOC rules forbid in a real solution; here it
only serves to exercise the simulator, the controller interface and the scoring pipeline.
"""
import os

import kinpy as kp
import mujoco
import numpy as np
import yaml
from transforms3d.euler import euler2mat, mat2euler
from transforms3d.quaternions import quat2mat

from ocrtoc_env.src.agent_base import AgentBase

HOME = np.array([0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.78])
OPEN, CLOSE = 30.0, -30.0
LOWER = np.array([-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973])
UPPER = -LOWER
UPPER[3], UPPER[5] = -0.0698, 3.7525


class IdleAgent(AgentBase):
    def draw_action(self, observation):
        action = np.zeros(8)
        action[:7] = HOME
        action[7] = OPEN
        return action, True


class ScriptedPickPlaceAgent(AgentBase):
    def __init__(self, target_path, **kwargs):
        AgentBase.__init__(self, target_path, **kwargs)
        urdf = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                            "ocrtoc_env", "src", "example_agent", "panda_arm.urdf")
        with open(urdf) as f:
            self.chain = kp.build_serial_chain_from_urdf(f.read(), "panda_link8")
        self.base_xyz = np.array(kwargs.get("world_to_panda", [-0.42, 0, 0, 0, 0, 0])[:3])
        self.tcp = float(kwargs.get("demo_tcp_offset", 0.1034))
        self.grasp_offset = float(kwargs.get("demo_grasp_offset", 0.02))
        self.z_safe = float(kwargs.get("demo_safe_height", 0.38))
        self.min_release = float(kwargs.get("demo_min_release", 0.16))
        self.max_objects = int(kwargs.get("demo_max_objects", 10))
        self.verbose = bool(kwargs.get("demo_verbose", True))
        with open(target_path) as f:
            targets = yaml.safe_load(f)
        scene = os.path.join(os.path.dirname(os.path.dirname(target_path)), "scenes",
                             os.path.basename(target_path).replace(".yaml", ".xml"))
        self.plan = self._make_plan(scene, targets)
        self.k = 0

    # ---------------------------------------------------------------- planning
    def _initial_poses(self, scene, targets):
        model = mujoco.MjModel.from_xml_path(scene)
        data = mujoco.MjData(model)
        if model.nkey > 0:
            mujoco.mj_resetDataKeyframe(model, data, 0)
        mujoco.mj_forward(model, data)
        poses = {}
        for name, lst in targets.items():
            for i in range(len(lst)):
                alias = "{}_v{}".format(name, i + 1)
                bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, alias)
                if bid < 0:
                    continue
                poses[alias] = (data.xpos[bid].copy(), quat2mat(data.xquat[bid]))
        return poses

    def _make_plan(self, scene, targets):
        init = self._initial_poses(scene, targets)
        models = os.path.join(os.path.dirname(os.path.dirname(scene)), "models")
        q = HOME.copy()
        traj = [(q.copy(), OPEN)] * 5
        moved = 0
        for name, lst in targets.items():
            extent = np.ptp(np.load(os.path.join(models, name, "bbox.npy")), axis=0)
            for i, tgt in enumerate(lst):
                alias = "{}_v{}".format(name, i + 1)
                if alias not in init or moved >= self.max_objects:
                    continue
                p0, r0 = init[alias]
                p1 = np.array(tgt[:3], dtype=float)
                r1 = euler2mat(*tgt[3:6])
                if np.linalg.norm(p1 - p0) < 0.02:
                    continue  # already in place
                if abs(r1[2, 2]) < 0.9 or abs(r0[2, 2]) < 0.9:
                    if self.verbose:
                        print("[agent] skip {}: not upright (would need re-orientation)".format(alias))
                    continue
                if min(extent[0], extent[1]) > 0.075:
                    if self.verbose:
                        print("[agent] skip {}: wider than the gripper".format(alias))
                    continue
                yaw0 = mat2euler(r0, "sxyz")[2]
                dyaw = mat2euler(r1 @ r0.T, "sxyz")[2]
                # close the fingers along the object's narrow horizontal axis
                close_dir = yaw0 if extent[0] <= extent[1] else yaw0 + np.pi / 2
                psi = self._wrap(close_dir + np.pi / 2)
                seg = self._pick_place(q, p0, p1, psi, dyaw)
                if seg is None:
                    if self.verbose:
                        print("[agent] skip {}: IK failed".format(alias))
                    continue
                if self.verbose:
                    print("[agent] plan {}: ({:.3f},{:.3f},{:.3f}) -> ({:.3f},{:.3f},{:.3f}), dyaw {:.2f}"
                          .format(alias, *p0, *p1, dyaw))
                traj += seg
                q = seg[-1][0]
                moved += 1
        traj += self._move(q, HOME, OPEN, 30)
        return traj

    def _pick_place(self, q, p0, p1, psi, dyaw):
        z_safe = self.z_safe
        z_grasp = max(p0[2] + self.grasp_offset, 0.02)
        # release at least min_release high: the hand palm is ~20 cm wide and must not hit
        # the rim of a container (e.g. the clear box in task 1-1-1)
        z_place = max(p1[2] + (z_grasp - p0[2]) + 0.01, self.min_release)
        psi_p = psi + dyaw
        waypoints = [
            (np.array([p0[0], p0[1], z_safe]), psi, OPEN, 40),
            (np.array([p0[0], p0[1], z_grasp]), psi, OPEN, 30),
            (None, None, CLOSE, 15),
            (np.array([p0[0], p0[1], z_safe]), psi, CLOSE, 30),
            (np.array([p1[0], p1[1], z_safe]), psi_p, CLOSE, 40),
            (np.array([p1[0], p1[1], z_place]), psi_p, CLOSE, 30),
            (None, None, OPEN, 15),
            (np.array([p1[0], p1[1], z_safe]), psi_p, OPEN, 25),
        ]
        seg = []
        pos_prev, yaw_prev = None, None
        for pos, yaw, grip, n in waypoints:
            if pos is None:
                seg += [(q.copy(), grip)] * n
                continue
            if pos_prev is None:  # free motion from the previous configuration
                q_new = self._ik(pos, yaw, q)
                if q_new is None:
                    return None
                seg += self._move(q, q_new, grip, n)
                q = q_new
            else:  # straight Cartesian line, IK at every step
                for k in range(n):
                    a = (k + 1) / n
                    q_new = self._ik(pos_prev + a * (pos - pos_prev), yaw_prev + a * (yaw - yaw_prev), q)
                    if q_new is None:
                        return None
                    seg.append((q_new, grip))
                    q = q_new
                seg += [(q.copy(), grip)] * 10
            pos_prev, yaw_prev = pos, yaw
        return seg

    @staticmethod
    def _wrap(yaw):
        # the gripper is symmetric: use the yaw closest to 0 modulo pi
        return (yaw + np.pi / 2) % np.pi - np.pi / 2

    @staticmethod
    def _move(qa, qb, grip, n, settle=10):
        # linear joint interpolation, then hold so the position controllers catch up
        return [(qa + (qb - qa) * (k + 1) / n, grip) for k in range(n)] + [(qb, grip)] * settle

    def _ik(self, pos_world, psi, q_seed):
        # hand frame: z axis down, yawed by psi; link8 = hand * Rz(pi/4)
        target_p = pos_world - self.base_xyz + np.array([0, 0, self.tcp])
        target_r = euler2mat(0, 0, psi, "sxyz") @ euler2mat(np.pi, 0, 0, "sxyz") \
            @ euler2mat(0, 0, np.pi / 4, "sxyz")
        q = q_seed.copy()
        for _ in range(500):
            fk = self.chain.forward_kinematics(q)
            r = quat2mat(fk.rot)
            err_p = target_p - fk.pos
            r_err = target_r @ r.T
            ang = np.array([r_err[2, 1] - r_err[1, 2], r_err[0, 2] - r_err[2, 0],
                            r_err[1, 0] - r_err[0, 1]]) * 0.5
            if np.linalg.norm(err_p) < 1e-3 and np.linalg.norm(ang) < 1e-2:
                return q
            jac = self.chain.jacobian(q)
            dq = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), np.concatenate([err_p, ang]))
            q = np.clip(q + 0.5 * dq, LOWER, UPPER)
        return None

    # ---------------------------------------------------------------- control
    def draw_action(self, observation):
        action = np.zeros(8)
        if self.k < len(self.plan):
            q, grip = self.plan[self.k]
            self.k += 1
        else:
            q, grip = self.plan[-1]
            self.is_success = True
        action[:7] = q
        action[7] = grip
        return action, self.is_success
