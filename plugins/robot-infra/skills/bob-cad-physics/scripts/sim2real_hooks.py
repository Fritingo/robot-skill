#!/usr/bin/env python3
"""Reusable Sim-to-Real Calibration & Domain Randomization Hooks.

Provides lightweight, deterministic hooks for:
- Control latency buffering (fieldbus / servo cycle delay)
- Encoder Gaussian noise + quantization
- Camera extrinsic/intrinsic calibration perturbation
- Dynamics domain randomization (mass, friction, damping, CoM jitter)
"""
from __future__ import annotations

from collections import deque
from typing import Any

import numpy as np


class ControlLatencyBuffer:
    """FIFO ring buffer simulating fixed control/fieldbus latency."""

    def __init__(self, delay_steps: int = 0) -> None:
        if delay_steps < 0:
            raise ValueError(f"delay_steps must be >= 0, got {delay_steps}")
        self.delay_steps = int(delay_steps)
        self._queue: deque[np.ndarray] = deque()

    def push(self, cmd: Any) -> np.ndarray:
        arr = np.asarray(cmd, dtype=np.float64).copy()
        if self.delay_steps == 0:
            return arr
        self._queue.append(arr)
        if len(self._queue) <= self.delay_steps:
            return self._queue[0].copy()
        return self._queue.popleft()

    def reset(self) -> None:
        self._queue.clear()


class EncoderNoiseInjector:
    """Injects realistic encoder Gaussian noise and bit quantization."""

    def __init__(
        self,
        std_rad: float = 0.0002,
        quantization_bits: int = 17,
        full_scale_rad: float = 2.0 * np.pi,
        seed: int = 42,
    ) -> None:
        self.std_rad = float(std_rad)
        self.quantization_bits = int(quantization_bits)
        self.full_scale_rad = float(full_scale_rad)
        self.rng = np.random.default_rng(seed)

    def apply(self, q_rad: Any) -> np.ndarray:
        arr = np.asarray(q_rad, dtype=np.float64)
        noisy = arr + self.rng.normal(0.0, self.std_rad, size=arr.shape)
        if self.quantization_bits > 0:
            step = self.full_scale_rad / float(1 << self.quantization_bits)
            noisy = np.round(noisy / step) * step
        return noisy


class CameraCalibrationPerturber:
    """Perturbs camera extrinsics (pos/rot) and focal length for DR."""

    def __init__(
        self,
        pos_std_m: float = 0.002,
        rot_std_deg: float = 0.3,
        focal_scale_std: float = 0.01,
        seed: int = 42,
    ) -> None:
        self.pos_std_m = float(pos_std_m)
        self.rot_std_deg = float(rot_std_deg)
        self.focal_scale_std = float(focal_scale_std)
        self.rng = np.random.default_rng(seed)

    def sample(self) -> dict[str, Any]:
        return {
            "pos_offset_m": self.rng.normal(0.0, self.pos_std_m, size=3).tolist(),
            "rot_offset_deg": self.rng.normal(0.0, self.rot_std_deg, size=3).tolist(),
            "focal_scale": float(1.0 + self.rng.normal(0.0, self.focal_scale_std)),
        }


class DynamicsDomainRandomizer:
    """Samples reproducible physical parameter multipliers for DR."""

    def __init__(
        self,
        mass_scale_range: tuple[float, float] = (0.95, 1.05),
        friction_scale_range: tuple[float, float] = (0.85, 1.15),
        damping_scale_range: tuple[float, float] = (0.85, 1.15),
        com_jitter_m: float = 0.002,
        seed: int = 42,
    ) -> None:
        self.mass_scale_range = mass_scale_range
        self.friction_scale_range = friction_scale_range
        self.damping_scale_range = damping_scale_range
        self.com_jitter_m = float(com_jitter_m)
        self.rng = np.random.default_rng(seed)

    def sample(self, num_links: int = 6) -> dict[str, Any]:
        return {
            "mass_scale": self.rng.uniform(*self.mass_scale_range, size=num_links).tolist(),
            "friction_scale": self.rng.uniform(*self.friction_scale_range, size=num_links).tolist(),
            "damping_scale": self.rng.uniform(*self.damping_scale_range, size=num_links).tolist(),
            "com_jitter_m": self.rng.uniform(-self.com_jitter_m, self.com_jitter_m, size=(num_links, 3)).tolist(),
        }
