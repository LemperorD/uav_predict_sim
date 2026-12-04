"""Exact multi-output GP with a shared RBF kernel and a six-axis covariance."""
import numpy as np
import torch

from .dataset import HISTORY_SECONDS
from .geometry import log, matrix
from .native import replay


def fit(method, train_set, executable, output, max_samples, seed):
    history, truth, rotations, _ = train_set
    # Bound the exact Cholesky problem. Select complete histories across the split
    # before selecting time points from their native feature rows.
    rng = np.random.default_rng(seed)
    origins = np.sort(rng.choice(len(history), min(len(history), max_samples), replace=False))
    truth, rotations = truth[origins], rotations[origins]
    points = replay(executable, method + "_features", history[origins])
    rotations = rotations.reshape(-1, 3, 3)
    points = points.reshape(-1, 20)
    targets = np.column_stack((
        truth.reshape(-1, 3) - points[:, 13:16],
        np.stack([log(matrix(q).T @ r) for q, r in zip(points[:, 16:20], rotations)]),
    ))
    rows = np.sort(rng.choice(len(points), min(len(points), max_samples), replace=False))
    x, y = points[rows, :13], targets[rows]
    center, scale = x.mean(axis=0), np.maximum(x.std(axis=0), 1e-3)
    output_center = y.mean(axis=0)
    x, y = (x - center) / scale, y - output_center
    # Shared covariance across the six physical outputs, with shrinkage for
    # numerical stability. Noise has the same output correlation structure.
    covariance = y.T @ y / len(y)
    covariance = .9 * covariance + .1 * np.diag(np.maximum(np.diag(covariance), 1e-8))
    torch.set_num_threads(1)
    tx, ty = torch.from_numpy(x), torch.from_numpy(y)
    output_factor = torch.linalg.cholesky(torch.from_numpy(covariance))
    white_y = torch.linalg.solve_triangular(output_factor, ty.T, upper=False).T.contiguous()
    distance = torch.cdist(tx, tx).square()
    identity = torch.eye(len(x), dtype=torch.float64)
    best = None
    for length in (1., 2., 4., 8.):
        kernel = torch.exp(-.5 * distance / length**2)
        for scatter in (.01, .05, .2, .7):
            factor = torch.linalg.cholesky(kernel + (scatter + 1e-8) * identity)
            # The omitted terms are constant across candidates for fixed B.
            white_solution = torch.linalg.solve_triangular(factor, white_y, upper=False)
            loss = (.5 * white_solution.square().sum() +
                    y.shape[1] * factor.diagonal().log().sum()).item()
            if best is None or loss < best[0]:
                best = loss, length, scatter, factor
    loss, length, scatter, factor = best
    weights = torch.cholesky_solve(ty, factor).numpy()
    with output.open("x") as stream:
        stream.write(f"uav-gp-v1 {method} {len(x)} {length} {scatter} {HISTORY_SECONDS}\n")
        for values in (center, scale, output_center, covariance, x, weights, factor.numpy()):
            np.savetxt(stream, np.atleast_2d(values), fmt="%.17g")
    return loss
