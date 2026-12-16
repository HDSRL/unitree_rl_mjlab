from mjlab.tasks.registry import register_mjlab_task
from src.tasks.velocity.rl import VelocityOnPolicyRunner

from .env_cfgs import (
  unitree_g1_27dof_flat_env_cfg,
  unitree_g1_27dof_hands_flat_env_cfg,
  unitree_g1_27dof_hands_pose_flat_env_cfg,
  unitree_g1_27dof_rough_env_cfg,
  unitree_g1_27dof_hands_v2_flat_env_cfg,
  unitree_g1_27dof_hands_v21_flat_env_cfg,
  unitree_g1_27dof_hands_v26_flat_env_cfg,
  unitree_g1_27dof_hands_v27_flat_env_cfg,
)
from .rl_cfg import (
  unitree_g1_27dof_hands_pose_ppo_runner_cfg,
  unitree_g1_27dof_hands_ppo_runner_cfg,
  unitree_g1_27dof_ppo_runner_cfg,
  unitree_g1_27dof_hands_v2_ppo_runner_cfg,
  unitree_g1_27dof_hands_v21_ppo_runner_cfg,
  unitree_g1_27dof_hands_v26_ppo_runner_cfg,
  unitree_g1_27dof_hands_v27_ppo_runner_cfg,
)


register_mjlab_task(
  task_id="Unitree-G1-27Dof-Rough",
  env_cfg=unitree_g1_27dof_rough_env_cfg(),
  play_env_cfg=unitree_g1_27dof_rough_env_cfg(play=True),
  rl_cfg=unitree_g1_27dof_ppo_runner_cfg(),
  runner_cls=VelocityOnPolicyRunner,
)

register_mjlab_task(
  task_id="Unitree-G1-27Dof-Flat",
  env_cfg=unitree_g1_27dof_flat_env_cfg(),
  play_env_cfg=unitree_g1_27dof_flat_env_cfg(play=True),
  rl_cfg=unitree_g1_27dof_ppo_runner_cfg(),
  runner_cls=VelocityOnPolicyRunner,
)

register_mjlab_task(
  task_id="Unitree-G1-27Dof-Hands-Flat",
  env_cfg=unitree_g1_27dof_hands_flat_env_cfg(),
  play_env_cfg=unitree_g1_27dof_hands_flat_env_cfg(play=True),
  rl_cfg=unitree_g1_27dof_hands_ppo_runner_cfg(),
  runner_cls=VelocityOnPolicyRunner,
)

# v1: palm position AND orientation (actor observation 110).
register_mjlab_task(
  task_id="Unitree-G1-27Dof-HandsPose-Flat",
  env_cfg=unitree_g1_27dof_hands_pose_flat_env_cfg(),
  play_env_cfg=unitree_g1_27dof_hands_pose_flat_env_cfg(play=True),
  rl_cfg=unitree_g1_27dof_hands_pose_ppo_runner_cfg(),
  runner_cls=VelocityOnPolicyRunner,
)

# v2: ResGAC-style E2E hand pose tracking (pose-error obs, curriculum; actor obs 134).
register_mjlab_task(
  task_id="Unitree-G1-27Dof-HandsV2-Flat",
  env_cfg=unitree_g1_27dof_hands_v2_flat_env_cfg(),
  play_env_cfg=unitree_g1_27dof_hands_v2_flat_env_cfg(play=True),
  rl_cfg=unitree_g1_27dof_hands_v2_ppo_runner_cfg(),
  runner_cls=VelocityOnPolicyRunner,
)

# v2.1: v2 + multi-scale final stage, resumed from v2's model_10000.
register_mjlab_task(
  task_id="Unitree-G1-27Dof-HandsV21-Flat",
  env_cfg=unitree_g1_27dof_hands_v21_flat_env_cfg(),
  play_env_cfg=unitree_g1_27dof_hands_v21_flat_env_cfg(play=True),
  rl_cfg=unitree_g1_27dof_hands_v21_ppo_runner_cfg(),
  runner_cls=VelocityOnPolicyRunner,
)

# v2.7: v2.5 fine-tuned for NMPC-speed base tracking (narrow velocity kernels,
# small standing dead zone, hand mass); resumes v2.5's model_30000.
register_mjlab_task(
  task_id="Unitree-G1-27Dof-HandsV27-Flat",
  env_cfg=unitree_g1_27dof_hands_v27_flat_env_cfg(),
  play_env_cfg=unitree_g1_27dof_hands_v27_flat_env_cfg(play=True),
  rl_cfg=unitree_g1_27dof_hands_v27_ppo_runner_cfg(),
  runner_cls=VelocityOnPolicyRunner,
)


# v2.6: carry goals + payload/partner forces + delay + joint friction/armature DR.
register_mjlab_task(
  task_id="Unitree-G1-27Dof-HandsV26-Flat",
  env_cfg=unitree_g1_27dof_hands_v26_flat_env_cfg(),
  play_env_cfg=unitree_g1_27dof_hands_v26_flat_env_cfg(play=True),
  rl_cfg=unitree_g1_27dof_hands_v26_ppo_runner_cfg(),
  runner_cls=VelocityOnPolicyRunner,
)
