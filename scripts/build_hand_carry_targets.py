"""Add a "carry" family of palm goals (palms tilted up 30-90 deg) to the natural library.

Why: the natural library samples wrist roll from only 25% of its range, so palms-up poses never
appear (0% of goals above 60 deg) and the policy cannot carry with palms up. Widening the joint
ranges uniformly gives few palms-up goals and many twisted ones (what v1 could not learn).
So here we pick the palm POSE we want, then solve inverse kinematics (IK) for joint angles that
reach it while staying well inside the joint limits. Each kept goal is reachable by construction.

Output: the natural library + the carry family, same file format.
Run from the repo root:  python scripts/build_carry_targets.py
"""
import multiprocessing
import os
import time
from pathlib import Path

import mujoco
import numpy as np
import torch

import build_hand_targets as B   # reuse the natural builder's helpers (same folder)

ROOT = Path(__file__).resolve().parents[1]
NATURAL = ROOT / "src/assets/robots/unitree_g1/hand_pose_targets_27dof_natural.pt"
OUT = ROOT / "src/assets/robots/unitree_g1/hand_pose_targets_27dof_carry.pt"
N_CARRY = 50_000          # carry goals to add (natural library has 200k -> carry = 20%)
MAX_JOINT_USE = 0.75      # every arm joint within 75% of its half-range (deploy trips at 90%)
SEED = 1

# Carry family, per hand (heading frame, left hand; the right hand mirrors y and the rotation):
# Palm normal angle above horizontal [deg]: 30 = tilted, 90 = palms up. Steep angles fail the IK
# joint margin more often, so each band gets an equal quota (otherwise palms-up stays rare).
ELEVATION_BANDS = [(30, 45), (45, 60), (60, 75), (75, 90)]
FINGER_YAW = (-10, 35)    # fingers turned inward [deg]
FINGER_PITCH = (-10, 10)  # fingers up (+) or down (-) [deg]; pitch also tilts the palm, so keep it small
X, Y, Z = (0.15, 0.40), (0.08, 0.30), (0.70, 1.10)   # palm position [m], |y| for each hand


def rot_x(a):
  c, s = np.cos(a), np.sin(a)
  return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
  c, s = np.cos(a), np.sin(a)
  return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
  c, s = np.cos(a), np.sin(a)
  return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def sample_carry_pose(rng, side, band):
  """A random palm target (position (3,), rotation (3, 3)) from the carry family.

  Palm normal: -y of the left wrist frame, +y of the right one (the fingers curl that way).
  Starting from "palms face each other, fingers forward", rotate about the forearm (x) to tilt
  the palm up, then pitch the fingers, then yaw them inward. sign = +1 left, -1 right (mirror).
  """
  sign = 1.0 if side == "left" else -1.0
  e, yaw, pitch = np.radians([rng.uniform(*band), rng.uniform(*FINGER_YAW), rng.uniform(*FINGER_PITCH)])
  rot = rot_z(-sign * yaw) @ rot_y(-pitch) @ rot_x(-sign * e)
  pos = np.array([rng.uniform(*X), sign * rng.uniform(*Y), rng.uniform(*Z)])
  return pos, rot


def solve_arm_ik(model, data, qpos_adr, dof_adr, centre, half, site, pos, rot, rng, seeds=3, iters=80):
  """Damped least-squares IK for one 7-joint arm, pulled toward mid-range (null space).

  Tries a few random starting angles; returns the first solution that reaches the pose with
  every joint inside MAX_JOINT_USE of its range, or None if none does.
  """
  jacp, jacr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
  for _ in range(seeds):
    q = centre + half * rng.uniform(-0.5, 0.5, 7)
    for _ in range(iters):
      data.qpos[qpos_adr] = q
      mujoco.mj_kinematics(model, data)
      mujoco.mj_comPos(model, data)                      # needed before mj_jacSite
      cur_rot = data.site_xmat[site].reshape(3, 3)
      err_pos = pos - data.site_xpos[site]
      err_rot = 0.5 * (np.cross(cur_rot[:, 0], rot[:, 0]) + np.cross(cur_rot[:, 1], rot[:, 1])
                       + np.cross(cur_rot[:, 2], rot[:, 2]))   # small-angle rotation error [rad]
      if np.linalg.norm(err_pos) < 0.002 and np.linalg.norm(err_rot) < 0.02:
        break                                            # close enough: stop early
      mujoco.mj_jacSite(model, data, jacp, jacr, site)
      jac = np.vstack([jacp[:, dof_adr], 0.3 * jacr[:, dof_adr]])           # 0.3 m per radian
      jjt_inv = np.linalg.inv(jac @ jac.T + 1e-3 * np.eye(6))
      dq = jac.T @ jjt_inv @ np.concatenate([err_pos, 0.3 * err_rot])
      # Null space: also move toward mid-range, without (to first order) moving the palm.
      null = np.eye(7) - jac.T @ jjt_inv @ jac
      dq += null @ (-0.1 * (q - centre) / half)
      q = np.clip(q + dq, centre - half, centre + half)
    if np.linalg.norm(err_pos) < 0.005 and np.linalg.norm(err_rot) < 0.05 and np.abs((q - centre) / half).max() <= MAX_JOINT_USE:
      return q
  return None


def generate(seed, count):
  """One worker: make `count` carry goals with its own random seed.

  Returns (targets (count, 6), rotmats (count, 2, 3, 3)). Each worker loads its own MuJoCo
  model, because MjModel/MjData cannot be shared between processes.
  """
  model = mujoco.MjModel.from_xml_path(str(B.XML))
  data = mujoco.MjData(model)
  standing = B.default_standing_qpos(model)
  arm_geoms = B.arm_collision_geoms(model)
  palm_sites = [B.site_id(model, "left_palm"), B.site_id(model, "right_palm")]
  arms = {}
  for side in ("left", "right"):
    ids = [B.joint_id(model, f"{side}_{j}_joint") for j in B.ARM_JOINTS]
    low, high = model.jnt_range[ids, 0], model.jnt_range[ids, 1]
    arms[side] = (model.jnt_qposadr[ids], model.jnt_dofadr[ids], (low + high) / 2, (high - low) / 2)

  rng = np.random.default_rng(seed)
  targets, rotmats = [], []
  per_band = [0] * len(ELEVATION_BANDS)          # goals kept so far in each elevation band
  while len(targets) < count:
    band = int(np.argmin(per_band))              # fill the band that is furthest behind
    data.qpos[:] = standing
    q_both = {}
    for s, side in enumerate(("left", "right")):  # both hands from the same band (carrying)
      pos, rot = sample_carry_pose(rng, side, ELEVATION_BANDS[band])
      qpos_adr, dof_adr, centre, half = arms[side]
      q = solve_arm_ik(model, data, qpos_adr, dof_adr, centre, half, palm_sites[s], pos, rot, rng)
      if q is None:
        break
      q_both[side] = q
    if len(q_both) < 2:
      continue
    # Both arms at their IK solutions, then the same checks as the natural library.
    data.qpos[:] = standing
    for side in ("left", "right"):
      data.qpos[arms[side][0]] = q_both[side]
    mujoco.mj_forward(model, data)
    if B.arm_is_touching_something(data, arm_geoms) or not B.palms_in_workspace(data.site_xpos[palm_sites]):
      continue
    # Save the palm pose the robot really reaches (from forward kinematics), not the request.
    targets.append(data.site_xpos[palm_sites].reshape(-1).copy())
    rotmats.append(B.palm_rotation_matrices(data, palm_sites).copy())
    per_band[band] += 1
  return np.array(targets), np.array(rotmats)


def main():
  workers = os.cpu_count()
  per_worker = -(-N_CARRY // workers)            # ceiling division
  t0 = time.time()
  # Pool runs generate() in parallel processes; starmap passes (seed, count) to each call.
  with multiprocessing.Pool(workers) as pool:
    parts = pool.starmap(generate, [(SEED + w, per_worker) for w in range(workers)])
  targets = np.concatenate([p[0] for p in parts])[:N_CARRY]
  rotmats = np.concatenate([p[1] for p in parts])[:N_CARRY]
  print(f"{len(targets)} carry goals in {time.time() - t0:.0f} s with {workers} workers")

  natural = torch.load(NATURAL)
  merged = {
    "targets": torch.cat([natural["targets"], torch.tensor(targets, dtype=torch.float32)]),
    "targets_rotmat": torch.cat([natural["targets_rotmat"], torch.tensor(rotmats, dtype=torch.float32)]),
    "default": natural["default"],
    "default_rotmat": natural["default_rotmat"],
  }
  torch.save(merged, OUT)
  print(f"Saved {len(merged['targets'])} goals ({len(natural['targets'])} natural + {len(targets)} carry) to {OUT}")


if __name__ == "__main__":
  main()
