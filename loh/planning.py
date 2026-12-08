"""The planner and the closed loop of one episode (the same for every agent).

CEM samples candidate plans of 5 blocks, keeps the 30 best (the elites) and refits its sampling distribution to them:
300 samples, 30 iterations, a unit initial std in normalised units, the mean as a candidate, and a warm start from
the rest of the last plan. The cost is the squared distance from the predicted final latent to the goal latent.

The robot executes the plan block by block. After each block the agent computes its own one-block prediction error;
above the surprise threshold theta it replans at once, otherwise after five blocks.

An environment has three calls: reset(task, seed) -> the goal frame, frame() -> the current frame, and
step(raw action) -> True when the goal is reached. A privileged agent also reads env.hand_state().
"""
from __future__ import annotations

import numpy as np
import torch

from .maps import BLOCK
from .sensor import to_raw

HORIZON = 5                      # blocks in one plan
SAMPLES, ITERS, ELITES = 300, 30, 30


def cem(agent, z0, goal, init, gen, ctx: dict, samples: int = SAMPLES, iters: int = ITERS, elites: int = ELITES):
    """The plan [HORIZON, A] (normalised) that minimises agent.cost, from the initial mean init [HORIZON, A]."""
    mean, std = init.clone(), torch.ones_like(init)
    with torch.no_grad():
        for _ in range(iters):
            cand = torch.randn(samples, *init.shape, generator=gen, device=init.device) * std + mean
            cand[0] = mean
            idx = torch.topk(agent.cost(z0, cand, goal, ctx), elites, largest=False).indices
            mean, std = cand[idx].mean(0), cand[idx].std(0)
    return mean


def run_episode(agent, env, encode, task, seed: int, threshold: float, budget: int, device="cpu",
                receding: int = HORIZON, **cem_kwargs) -> dict:
    """One episode. encode: frame -> latent [D]. budget: the control steps of the episode. seed: the seed of the
    environment and of the planner, so that every agent sees the same episode."""
    agent.start_episode()
    goal = encode(env.reset(task, seed))
    z = encode(env.frame())
    gen = torch.Generator(device=device).manual_seed(int(seed))
    init = torch.zeros(HORIZON, agent.adim, device=device)
    steps, success, plans, surprises = 0, False, 0, 0
    while steps < budget and not success:
        ctx = env.hand_state() if agent.privileged else {}
        agent.before_plan(z, goal, ctx)
        plan = cem(agent, z, goal, init, gen, ctx, **cem_kwargs)
        plans += 1
        executed = 0
        for b in range(receding):
            c = plan[b]
            ctx = env.hand_state() if agent.privileged else {}
            raw = to_raw(c.detach().cpu().numpy().astype(np.float64), agent.mean_np, agent.std_np)
            for k in range(BLOCK):
                success = env.step(raw[k]) or success
                steps += 1
                if success or steps >= budget:
                    break
            executed += 1
            z_next = encode(env.frame())
            surprise = agent.one_step_error(z, c, z_next, ctx) > threshold
            agent.observe(z, c, z_next, bool(success))
            z = z_next
            if success or steps >= budget or surprise:
                surprises += int(surprise and not success and steps < budget)
                break
        init = torch.cat([plan[executed:], torch.zeros(executed, agent.adim, device=device)], 0)
    agent.end_episode(bool(success))
    return dict(success=bool(success), steps=steps, plans=plans, surprises=surprises)
