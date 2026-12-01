"""Payload and partner forces on the hands (v2.6), as an mjlab "step" event.

Two forces on each wrist_yaw_link (the body that holds the palm), in the world frame:
  1. A payload: constant downward force for the whole episode, mass sampled at reset
     (some episodes carry nothing). Each hand carries half: F = -m g / 2.
  2. A partner pull/push: a horizontal force, the SAME on both hands (as if a partner
     pulls on a rigid object both hands hold), on for 1-3 s, then off for 1-4 s.
Both are scaled by a curriculum: zero before `start_iteration`, full after
`start_iteration + ramp_iterations` (like FALCON's force curriculum).

mjlab calls __init__ once, __call__ every env step (mode="step"), and reset(env_ids)
whenever environments reset.
"""
from __future__ import annotations

import torch

from mjlab.managers.scene_entity_config import SceneEntityCfg


class hand_loads:
  def __init__(self, cfg, env):
    asset_cfg: SceneEntityCfg = cfg.params["asset_cfg"]
    self._asset = env.scene[asset_cfg.name]
    self._body_ids = asset_cfg.body_ids           # resolved by mjlab from body_names
    self._env = env
    self._params = cfg.params                     # the settings below, kept for reset()
    n, dev = env.num_envs, env.device
    self._load = torch.zeros(n, device=dev)       # payload mass per env [kg]
    self._pull = torch.zeros(n, 3, device=dev)    # partner force per env [N], world frame
    self._on_left = torch.zeros(n, device=dev)    # time left in the current pull [s]
    self._off_left = torch.zeros(n, device=dev)   # time left in the pause [s]

  def _scale(self, start_iteration, ramp_iterations, steps_per_iteration):
    """Curriculum factor in [0, 1] from the global step counter."""
    iteration = self._env.common_step_counter / steps_per_iteration
    return min(max((iteration - start_iteration) / ramp_iterations, 0.0), 1.0)

  def reset(self, env_ids: torch.Tensor | None = None):
    """New episode: new payload (or none), no pull, a random pause before the first pull."""
    if env_ids is None:
      env_ids = torch.arange(self._load.shape[0], device=self._load.device)
    p = self._params
    n = len(env_ids)
    carry = torch.rand(n, device=self._load.device) < p["load_probability"]
    mass = torch.rand(n, device=self._load.device) * p["max_load_kg"]
    self._load[env_ids] = torch.where(carry, mass, torch.zeros_like(mass))
    self._pull[env_ids] = 0.0
    self._on_left[env_ids] = 0.0
    self._off_left[env_ids] = torch.rand(n, device=self._load.device) * 4.0

  def __call__(self, env, env_ids, asset_cfg, load_probability, max_load_kg, max_pull_n,
               pull_s, pause_s, start_iteration, ramp_iterations, steps_per_iteration):
    del env_ids, asset_cfg                         # step events act on all envs
    dt = env.step_dt
    dev = self._load.device
    # 1. Pull timers: active pulls count down; when one ends, a pause starts.
    self._on_left -= dt
    ended = (self._on_left <= 0) & (self._pull.abs().sum(-1) > 0)
    self._pull[ended] = 0.0
    self._off_left[ended] = pause_s[0] + torch.rand(int(ended.sum()), device=dev) * (pause_s[1] - pause_s[0])
    # 2. Pauses count down; when one ends, a new pull starts (horizontal, random direction).
    self._off_left -= dt
    start = (self._off_left <= 0) & (self._pull.abs().sum(-1) == 0)
    k = int(start.sum())
    if k > 0:
      self._pull[start, :2] = (torch.rand(k, 2, device=dev) * 2 - 1) * max_pull_n
      self._on_left[start] = pull_s[0] + torch.rand(k, device=dev) * (pull_s[1] - pull_s[0])
      self._off_left[start] = 1e9                  # no new pull until this one ends
    # 3. Total force on each hand, scaled by the curriculum, written every step.
    scale = self._scale(start_iteration, ramp_iterations, steps_per_iteration)
    force = self._pull.unsqueeze(1).repeat(1, 2, 1)                  # same pull on both hands
    force[:, :, 2] -= (self._load * 9.81 / 2).unsqueeze(1)           # half the payload per hand
    force = force * scale
    self._asset.write_external_wrench_to_sim(force, torch.zeros_like(force), body_ids=self._body_ids)
