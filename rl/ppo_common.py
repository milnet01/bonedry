"""What train_puffer_2d.py and train_puffer_rig.py share: the network, its input scaling and the policy file.

train_puffer_balance.py has its own: its network ends without a tanh, and its policy file has another format.
"""
import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn


class RunningNorm:
    def __init__(self, shape):
        self.mean = np.zeros(shape, dtype=np.float64)
        self.var = np.ones(shape, dtype=np.float64)
        self.count = 1e-4

    def update(self, x):
        x = np.asarray(x, dtype=np.float64)
        bm = x.mean(axis=0)
        bv = x.var(axis=0)
        bc = x.shape[0]
        delta = bm - self.mean
        tot = self.count + bc
        self.mean = self.mean + delta * bc / tot
        m2 = self.var * self.count + bv * bc + np.square(delta) * self.count * bc / tot
        self.var = m2 / tot
        self.count = tot

    def normalize(self, x):
        std = np.sqrt(np.maximum(self.var, 1e-6))
        return np.clip((x - self.mean) / std, -10.0, 10.0).astype(np.float32)


class ActorCritic(nn.Module):
    def __init__(self, obs_dim, act_dim, hidden=64):
        super().__init__()
        self.actor = nn.Sequential(
            nn.Linear(obs_dim, hidden),
            nn.Tanh(),
            nn.Linear(hidden, hidden),
            nn.Tanh(),
            nn.Linear(hidden, act_dim),
            nn.Tanh(),
        )
        self.critic = nn.Sequential(
            nn.Linear(obs_dim, hidden),
            nn.Tanh(),
            nn.Linear(hidden, hidden),
            nn.Tanh(),
            nn.Linear(hidden, 1),
        )
        self.log_std = nn.Parameter(torch.full((act_dim,), -0.45))
        for m in self.modules():
            if isinstance(m, nn.Linear):
                nn.init.orthogonal_(m.weight, gain=math.sqrt(2.0))
                nn.init.zeros_(m.bias)
        nn.init.orthogonal_(self.actor[-2].weight, gain=0.05)
        nn.init.orthogonal_(self.critic[-1].weight, gain=1.0)

    def get_action_and_value(self, x, action=None):
        mean = self.actor(x)
        std = torch.exp(self.log_std.clamp(-2.4, 0.35)).expand_as(mean)
        dist = torch.distributions.Normal(mean, std)
        if action is None:
            action = dist.sample()
        return action, dist.log_prob(action).sum(-1), dist.entropy().sum(-1), self.critic(x).squeeze(-1)


def load_env_module(path: Path):
    """The Python module that BoneDry exported for a rig."""
    spec = importlib.util.spec_from_file_location("bonedry_env_mod", str(path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def write_bdpol(model: ActorCritic, norm: RunningNorm, metadata: dict, out_path: Path):
    """Write the actor as a `.bdpol.json` policy."""
    linears = [m for m in model.actor if isinstance(m, nn.Linear)]
    layers = []
    for lin in linears:
        w = lin.weight.detach().cpu().numpy().astype(np.float64)
        b = lin.bias.detach().cpu().numpy().astype(np.float64)
        layers.append({
            "in_dim": int(w.shape[1]),
            "out_dim": int(w.shape[0]),
            "weights": [round(float(v), 6) for v in w.reshape(-1)],
            "bias": [round(float(v), 6) for v in b.reshape(-1)],
            "activation": "tanh",
        })
    payload = {
        "format": "bdpol/1.0",
        "obs_dim": int(norm.mean.shape[0]),
        "act_dim": int(linears[-1].out_features),
        "obs_mean": [round(float(v), 6) for v in norm.mean],
        "obs_std": [round(float(v), 6) for v in np.sqrt(np.maximum(norm.var, 1e-6))],
        "layers": layers,
        "metadata": metadata,
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(payload, separators=(",", ":")))
