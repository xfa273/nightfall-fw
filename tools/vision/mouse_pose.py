"""Two independent heatmaps for the apparent centre and nose labels."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import torch
from markerless_trajectory import sha256_file
from torch import nn
from torch.nn import functional as F

VERSION = "nightfall_mouse_heatmaps_v1"
DEFAULT_MODEL = Path(__file__).resolve().parents[2] / "build/mouse_pose.pt"


def network():
    layers = []
    channels = 3
    for out, kernel, dilation, stride in [
        (16, 5, 1, 2),
        (24, 3, 1, 1),
        (32, 3, 1, 1),
        (32, 3, 2, 1),
        (32, 3, 3, 1),
        (32, 3, 2, 1),
        (24, 3, 1, 1),
    ]:
        layers.extend(
            [
                nn.Conv2d(
                    channels,
                    out,
                    kernel,
                    stride,
                    dilation * (kernel // 2),
                    dilation=dilation,
                    bias=False,
                ),
                nn.BatchNorm2d(out),
                nn.ReLU(),
            ]
        )
        channels = out
    return nn.Sequential(*layers, nn.Conv2d(channels, 2, 1))


def device():
    return "mps" if torch.backends.mps.is_available() else "cpu"


def load_model(path):
    checkpoint = torch.load(path, map_location="cpu", weights_only=True)
    if checkpoint["version"] != VERSION:
        raise ValueError("Incompatible mouse checkpoint")
    model = network()
    model.load_state_dict(checkpoint["weights"])
    model.low_color = checkpoint.get("low_color", False)
    return model.to(device()).eval(), checkpoint["videos"]


def batch(images, points, positive_count, size, low_color=False):
    """Sample rotated, translated, relit crops. The network input is BGR."""
    dev = images.device

    def rand(n=1):
        return torch.rand(size, n, device=dev)

    idx = torch.randint(positive_count, (size,), device=dev)
    background = rand() < 0.20
    angle = rand() * (2 * np.pi)
    c, s = angle.cos(), angle.sin()
    rot = torch.stack([torch.cat([c, -s], 1), torch.cat([s, c], 1)], dim=1)
    scale = 0.93 + 0.14 * rand()[:, :, None]
    dest = 32 + (rand(2) - 0.5) * 20
    axis = torch.arange(64, device=dev, dtype=torch.float32)
    xy = torch.stack(torch.meshgrid(axis, axis, indexing="xy"), -1)
    source = ((xy.reshape(1, -1, 2) - dest[:, None]) @ rot) / scale + 48
    frames = images[idx + background[:, 0].long() * positive_count]
    crops = F.grid_sample(
        frames,
        (source.view(size, 64, 64, 2) + 0.5) / 48 - 1,
        padding_mode="border",
        align_corners=False,
    )
    target = (points[idx] - 48) @ rot.transpose(1, 2) * scale + dest[:, None]
    # Partial desaturation, neutral glare, highlight clipping and sensor noise.
    saturation = torch.where(
        rand() < (0.22 if low_color else 0.12), rand() * 0.15, 0.65 + rand() * 0.55
    )
    gray = crops.mean(1, keepdim=True)
    crops = gray + (crops - gray) * saturation[:, :, None, None]
    floor, span = (0.38, 2.05) if low_color else (0.52, 1.9)
    gain = floor + rand().square() * span
    tint = 0.84 + 0.32 * rand(3)
    glare = 0.35 * rand().square() - 0.055
    crops = crops * (gain * tint)[:, :, None, None] + glare[:, :, None, None]
    crops = (crops + 0.014 * torch.randn_like(crops)).clamp(0, 1)
    if low_color:
        mono = 0.114 * crops[:, :1] + 0.587 * crops[:, 1:2] + 0.299 * crops[:, 2:3]
        crops = torch.where((rand() < 0.22)[:, :, None, None], mono, crops)
    d = xy[::2, ::2] - target[:, :, None, None]
    heat = torch.exp(-d.square().sum(-1) / (2 * 2.1**2))
    return crops, heat * (~background)[:, :, None, None]


def train(dataset, output, steps, size, low_color=False):
    if steps < 1 or size < 1:
        raise ValueError("steps and batch size must be positive")
    torch.manual_seed(1729)
    dev = device()
    data = np.load(dataset, allow_pickle=False)
    images = np.concatenate([data["positive"], data["negative"]])
    images = torch.from_numpy(images).permute(0, 3, 1, 2).to(dev).float() / 255
    points = torch.from_numpy(data["points"]).to(dev)
    model = network().to(dev)
    optimizer = torch.optim.AdamW(model.parameters(), lr=0.002)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(
        optimizer, steps, eta_min=0.00015
    )
    print(dev, len(points), "examples", flush=True)
    for i in range(steps):
        x, y = batch(images, points, len(points), size, low_color)
        optimizer.zero_grad(set_to_none=True)
        prediction = model(x)
        loss = F.binary_cross_entropy_with_logits(prediction, y, reduction="sum") / size
        loss.backward()
        optimizer.step()
        schedule.step()
        if i % 100 == 0 or i == steps - 1:
            print(i + 1, round(loss.item(), 3), flush=True)
    sources = json.loads(str(data["sources"]))
    output.parent.mkdir(exist_ok=True, parents=True)
    torch.save(
        {
            "version": VERSION,
            "weights": model.cpu().state_dict(),
            "videos": [s["video_sha256"] for s in sources],
            "dataset_sha256": sha256_file(dataset),
            "steps": steps,
            "batch_size": size,
            "low_color": low_color,
        },
        output,
    )
    output.with_suffix(".sources.json").write_text(json.dumps(sources, indent=2) + "\n")


def peaks(heat):
    """Use local mass around each peak to recover sub-cell coordinates."""
    n, k, height, width = heat.shape
    maps = heat.reshape(-1, height, width)
    iy, ix = np.unravel_index(maps.reshape(n * k, -1).argmax(1), (height, width))
    idx = np.arange(n * k)
    scores = maps[idx, iy, ix]
    offsets = np.arange(-3, 4)
    y = iy[:, None, None] + offsets[None, :, None]
    x = ix[:, None, None] + offsets[None, None, :]
    weights = maps[idx[:, None, None], y.clip(0, height - 1), x.clip(0, width - 1)]
    weights *= (x >= 0) & (x < width) & (y >= 0) & (y < height)
    weights /= np.maximum(weights.sum((1, 2), keepdims=True), 1e-8)
    xy = np.stack([(weights * v).sum((1, 2)) for v in [x, y]], axis=-1)
    return xy.reshape(n, k, 2) * 2, scores.reshape(n, k)


@torch.inference_mode()
def predict_view(model, frames):
    x = (
        torch.from_numpy(np.stack(frames)).permute(0, 3, 1, 2).to(device()).float()
        / 255
    )
    heat = model(x).sigmoid().cpu().numpy()
    points, scores = peaks(heat)
    # A red maze wall can win the global nose heatmap. Reconsider only
    # geometrically impossible pairs with a strong centre.
    distance = np.linalg.norm(points[:, 0] - points[:, 1], axis=1)
    retry = np.flatnonzero((scores[:, 0] >= 0.6) & ((distance < 9) | (distance > 16.5)))
    if len(retry):
        y, x = np.ogrid[: heat.shape[2], : heat.shape[3]]
        for i in retry:
            cx, cy = points[i, 0]
            radius2 = (2 * x - cx) ** 2 + (2 * y - cy) ** 2
            heat[i, 1][(radius2 < 8**2) | (radius2 > 18**2)] = 0
        points[retry, 1:], scores[retry, 1:] = peaks(heat[retry, 1:])
    return points, scores


def predict(model, frames):
    points, scores = predict_view(model, frames)
    # Near a red wall the nose score can depend on orientation. Check a
    # second view only for weak noses with a well-localized centre. Require
    # agreement on BOTH points within 3 mm before trusting that view.
    weak = np.flatnonzero((scores[:, 0] >= 0.6) & (scores[:, 1] < 0.4))
    if len(weak):
        rotated = [frames[i][::-1, ::-1] for i in weak]
        other, confidence = predict_view(model, rotated)
        other = np.array(rotated[0].shape[1::-1]) - 1 - other
        agreement = np.linalg.norm(other - points[weak], axis=-1).max(axis=1)
        accept = (agreement <= 1.5) & (confidence.min(axis=1) >= 0.5)
        # Keep the already strong centre unchanged to avoid a position step.
        points[weak[accept], 1] = other[accept, 1]
        scores[weak[accept], 1] = confidence[accept, 1]
    return points, scores


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument(
        "--low-color", action="store_true", help="add a monochrome training mix"
    )
    parser.add_argument("--steps", type=int, default=1800)
    parser.add_argument("--batch-size", type=int, default=96)
    args = parser.parse_args()
    default = (
        DEFAULT_MODEL.with_name("mouse_gray.pt") if args.low_color else DEFAULT_MODEL
    )
    train(
        args.dataset,
        args.output or default,
        args.steps,
        args.batch_size,
        args.low_color,
    )
