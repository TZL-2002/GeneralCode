import numpy as np
import scipy.signal
from gymnasium.spaces import Box, Discrete

import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.distributions.normal import Normal
from torch.distributions.categorical import Categorical

def check_validity(tensor, name):
    if not torch.isfinite(tensor).all():
        raise ValueError(f"The parameter {name} has invalid values: {tensor}")


def combined_shape(length, shape=None):
    if shape is None:
        return (length,)
    return (length, shape) if np.isscalar(shape) else (length, *shape)


def mlp(sizes, activation, output_activation=nn.Softsign):
    layers = []
    for j in range(len(sizes)-1):
        act = activation if j < len(sizes)-2 else output_activation
        layers += [nn.Linear(sizes[j], sizes[j+1]), act()]
    return nn.Sequential(*layers)


def count_vars(module):
    return sum([np.prod(p.shape) for p in module.parameters()])


def discount_cumsum(x, discount):
    """
    magic from rllab for computing discounted cumulative sums of vectors.
    input: vector x, [x0, x1, x2]
    output: [x0 + discount * x1 + discount^2 * x2,  x1 + discount * x2, x2]
    """
    return scipy.signal.lfilter([1], [1, float(-discount)], x[::-1], axis=0)[::-1]


def finite_horizon_cumsum(x, horizon):

    x = np.asarray(x)
    L = x.shape[0]
    H = int(horizon)
    assert H >= 1, "horizon must be >= 1"

    prefix0 = np.zeros((1,) + x.shape[1:], dtype=x.dtype)
    c = np.concatenate([prefix0, np.cumsum(x, axis=0)], axis=0)

    idx = np.arange(L)
    end = np.minimum(idx + H, L)

    return (c[end] - c[idx])


class MLPEstimator(nn.Module):

    def __init__(self, obs_dim, hidden_sizes, output_dim, activation, output_activation=nn.LeakyReLU):
        super().__init__()
        self.output_activation = output_activation
        self.power_net = mlp([obs_dim] + list(hidden_sizes) + [output_dim], activation, output_activation=self.output_activation)

    def forward(self, obs):
        return torch.squeeze(self.power_net(obs), -1) # Critical to ensure v has right shape.


class GRUEstimator(nn.Module):
    def __init__(self, obs_dim: int, hidden_size: int, num_layers: int, output_dim: int, dropout: float = 0.0):
        super().__init__()
        self.rnn = nn.GRU(
            input_size=obs_dim,
            hidden_size=hidden_size,
            num_layers=num_layers,
            batch_first=True,
            dropout=dropout if num_layers > 1 else 0.0,
        )
        self.head = nn.Linear(hidden_size, output_dim)

    def forward(self, obs: torch.Tensor):
        out, _ = self.rnn(obs.unsqueeze(1))
        return self.head(out[:, -1, :])


class LSTMEstimator(nn.Module):
    def __init__(self, obs_dim: int, hidden_size: int, num_layers: int, output_dim: int, dropout: float = 0.0):
        super().__init__()
        self.rnn = nn.LSTM(
            input_size=obs_dim,
            hidden_size=hidden_size,
            num_layers=num_layers,
            batch_first=True,
            dropout=dropout if num_layers > 1 else 0.0,
        )
        self.head = nn.Linear(hidden_size, output_dim)

    def forward(self, obs: torch.Tensor):
        out, _ = self.rnn(obs.unsqueeze(1))
        return self.head(out[:, -1, :])


if __name__ == "__main__":
    x = np.array([
        [1, 1, 1], 
        [2, 2, 2], 
        [3, 3, 3], 
        [4, 4, 4], 
        [5, 5, 5], 
        [6, 6, 6], 
        [7, 7, 7], 
        [8, 8, 8], 
        [9, 9, 9], 
        [10, 10, 10]
    ])
    print(finite_horizon_cumsum(x, 3, 0.02))