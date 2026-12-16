# Legacy code (not used by v6)

* `rl_v5/`: the V5 pure-RL stack (PPO training, the MuJoCo env, evaluation, policy
  checkpoints, GIFs) and its own `requirements.txt`. Kept as a reference. Why it failed on
  hardware is written up in [../docs/why_v5_failed.md](../docs/why_v5_failed.md).
* `firmware_v5/`: the V5.2 ESP32 firmware (policy inference).

The exact V5.2 state of the whole repository is preserved as git tag `v5.2-pure-rl` and
branch `backup/v5.2-pure-rl`. The V1–V4 environments were deleted. They remain in git
history.

The scripts here still import `sim.env_v5` and friends from their old paths. Running them
needs `legacy/rl_v5` on `PYTHONPATH`, or a checkout of the tag.
