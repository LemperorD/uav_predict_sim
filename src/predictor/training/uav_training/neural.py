"""LIMM and causal velocity GRU training and fixed-horizon native export."""
import copy
import json

import torch
from torch import nn
from torch.utils.data import DataLoader, TensorDataset

from uav_limm.config import ModelConfig
from uav_limm.limm import LIMM
from .dataset import COUNT, HISTORY, SAMPLE_INTERVAL, STEP


class VelocityGRU(nn.Module):
    """VECTOR-inspired adaptation to position-only observations."""
    def __init__(self):
        super().__init__()
        self.encoder = nn.GRU(3, 48, batch_first=True)
        self.head = nn.Linear(48, 3 * COUNT)
        nn.init.zeros_(self.head.weight)
        nn.init.zeros_(self.head.bias)
        times = torch.arange(-9, 1, dtype=torch.float32) * STEP
        design = torch.stack((torch.ones_like(times), times, .5 * times.square()), dim=1)
        self.register_buffer("fit", torch.linalg.pinv(design)[:2])

    def forward(self, positions):
        windows = positions.unfold(1, 10, 1)
        relative = windows - windows[..., -1:]
        velocity = torch.einsum("btcn,n->btc", relative, self.fit[1])
        start = positions[:, -1] + torch.einsum("bcn,n->bc", relative[:, -1], self.fit[0])
        _, hidden = self.encoder(velocity / 5)
        future = velocity[:, -1:] + self.head(hidden[0]).reshape(-1, COUNT, 3)
        return start[:, None] + STEP * future.cumsum(dim=1)

    def loss(self, positions, target):
        return (self(positions) - target).square().mean()


class LimmOutput(nn.Module):
    def __init__(self, model):
        super().__init__()
        self.model = model

    def forward(self, positions):
        return self.model(positions)["positions"]


def fit_stage(model, train, validation, epochs, stage):
    optimizer = torch.optim.AdamW((p for p in model.parameters() if p.requires_grad), lr=.001)
    training_batches = DataLoader(train, batch_size=64, shuffle=True)
    validation_batches = DataLoader(validation, batch_size=64)
    best, weights = float("inf"), None
    for epoch in range(1, epochs + 1):
        model.train()
        total = 0.
        for positions, target in training_batches:
            optimizer.zero_grad(set_to_none=True)
            loss = model.loss(positions, target)
            loss.backward()
            nn.utils.clip_grad_norm_(model.parameters(), 10., error_if_nonfinite=True)
            optimizer.step()
            total += loss.item() * len(positions)
        model.eval()
        with torch.no_grad():
            score = sum(model.loss(x, y).item() * len(x) for x, y in validation_batches) / len(validation)
        print(json.dumps({"stage": stage, "epoch": epoch,
                          "train_loss": total / len(train), "validation_loss": score}), flush=True)
        if score < best:
            best, weights = score, copy.deepcopy(model.state_dict())
    if weights is None:
        raise RuntimeError("No finite validation loss")
    model.load_state_dict(weights)
    return best


def fit(method, train_set, validation_set, output, epochs, seed):
    torch.manual_seed(seed)
    torch.set_num_threads(1)

    def positions(dataset):
        history, future = dataset[:2]
        history = history[:, ::SAMPLE_INTERVAL, :3]
        origin = history[:, :1]
        tensors = TensorDataset(torch.tensor(history - origin, dtype=torch.float32),
                                torch.tensor(future - origin, dtype=torch.float32))
        tensors.flights = [(None, sample.numpy(), None) for sample in tensors.tensors[0]]
        return tensors

    train, validation = map(positions, (train_set, validation_set))
    if method == "limm":
        model = LIMM(ModelConfig(observation=HISTORY, horizon=COUNT, dt=STEP,
                                 hidden=32, heads=4, layers=3, feedforward=128))
        model.upstream.fit_scalers(train)
        fit_stage(model.upstream, train, validation, epochs, "limm_upstream")
        model.freeze_upstream()
        score = fit_stage(model, train, validation, epochs, "limm_fusion")
        export = LimmOutput(model)
    else:
        export = VelocityGRU()
        score = fit_stage(export, train, validation, epochs, "gru")

    # A fixed-shape tensor graph is sufficient for the declared history/horizon.
    # Disable the MHA fastpath so tracing and C++ use the same stable graph.
    torch.backends.mha.set_fastpath_enabled(False)
    example = validation.tensors[0][:1]
    with torch.no_grad():
        export.eval()
        compiled = torch.jit.trace(export, example)
        for row in validation.tensors[0][:3]:
            probe = row.unsqueeze(0)
            torch.testing.assert_close(compiled(probe), export(probe))
        torch.jit.save(compiled, str(output), _extra_files={
            "predictor.txt": f"uav-torch-v1 {method} {HISTORY} {STEP} {COUNT}\n"
        })
    return score
