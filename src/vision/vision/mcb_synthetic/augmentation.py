"""Deterministic image-domain RGB augmentation for MCB V3."""

from dataclasses import dataclass
import math
import random

import cv2
import numpy as np


@dataclass(frozen=True)
class AugmentationConfig:
    enabled: bool = True
    brightness_min: float = 0.85
    brightness_max: float = 1.15
    contrast_min: float = 0.85
    contrast_max: float = 1.15
    gamma_min: float = 0.85
    gamma_max: float = 1.15
    hue_shift_max: int = 4
    saturation_scale_min: float = 0.90
    saturation_scale_max: float = 1.10
    temperature_shift_max: int = 8
    noise_std_max: float = 2.0
    shadow_probability: float = 0.25
    shadow_strength_min: float = 0.70
    shadow_strength_max: float = 0.90
    jpeg_quality_min: int = 88
    jpeg_quality_max: int = 100


@dataclass(frozen=True)
class AugmentationPlan:
    enabled: bool
    brightness: float
    contrast: float
    gamma: float
    hue_shift: int
    saturation_scale: float
    temperature_shift: int
    noise_std: float
    shadow_enabled: bool
    shadow_center_xy: tuple[float, float]
    shadow_axes_xy: tuple[float, float]
    shadow_angle_deg: float
    shadow_strength: float
    jpeg_quality: int
    noise_seed: int


def _finite_range(name, lower, upper, *, positive=False):
    low = float(lower)
    high = float(upper)
    if not math.isfinite(low) or not math.isfinite(high):
        raise ValueError(f"{name} range must be finite")
    if low > high:
        raise ValueError(f"{name} minimum exceeds maximum")
    if positive and low <= 0.0:
        raise ValueError(f"{name} values must be positive")
    return low, high


def _validate_config(config):
    _finite_range(
        "brightness",
        config.brightness_min,
        config.brightness_max,
        positive=True,
    )
    _finite_range(
        "contrast",
        config.contrast_min,
        config.contrast_max,
        positive=True,
    )
    _finite_range(
        "gamma",
        config.gamma_min,
        config.gamma_max,
        positive=True,
    )
    _finite_range(
        "saturation_scale",
        config.saturation_scale_min,
        config.saturation_scale_max,
        positive=True,
    )
    _finite_range(
        "shadow_strength",
        config.shadow_strength_min,
        config.shadow_strength_max,
        positive=True,
    )

    if int(config.hue_shift_max) < 0:
        raise ValueError("hue_shift_max must be nonnegative")
    if int(config.temperature_shift_max) < 0:
        raise ValueError(
            "temperature_shift_max must be nonnegative"
        )
    if (
        not math.isfinite(float(config.noise_std_max))
        or float(config.noise_std_max) < 0.0
    ):
        raise ValueError(
            "noise_std_max must be finite and nonnegative"
        )

    probability = float(config.shadow_probability)
    if (
        not math.isfinite(probability)
        or probability < 0.0
        or probability > 1.0
    ):
        raise ValueError(
            "shadow_probability must be in [0, 1]"
        )

    quality_min = int(config.jpeg_quality_min)
    quality_max = int(config.jpeg_quality_max)
    if (
        quality_min < 1
        or quality_max > 100
        or quality_min > quality_max
    ):
        raise ValueError(
            "JPEG quality range must be inside [1, 100]"
        )


def sample_augmentation(config, seed):
    """Create a complete immutable augmentation plan."""

    _validate_config(config)
    root_seed = int(seed)
    rng = random.Random(root_seed)
    noise_seed = rng.getrandbits(64)

    if not bool(config.enabled):
        return AugmentationPlan(
            enabled=False,
            brightness=1.0,
            contrast=1.0,
            gamma=1.0,
            hue_shift=0,
            saturation_scale=1.0,
            temperature_shift=0,
            noise_std=0.0,
            shadow_enabled=False,
            shadow_center_xy=(0.5, 0.5),
            shadow_axes_xy=(0.0, 0.0),
            shadow_angle_deg=0.0,
            shadow_strength=1.0,
            jpeg_quality=100,
            noise_seed=noise_seed,
        )

    shadow_enabled = (
        rng.random() < float(config.shadow_probability)
    )

    return AugmentationPlan(
        enabled=True,
        brightness=rng.uniform(
            float(config.brightness_min),
            float(config.brightness_max),
        ),
        contrast=rng.uniform(
            float(config.contrast_min),
            float(config.contrast_max),
        ),
        gamma=rng.uniform(
            float(config.gamma_min),
            float(config.gamma_max),
        ),
        hue_shift=rng.randint(
            -int(config.hue_shift_max),
            int(config.hue_shift_max),
        ),
        saturation_scale=rng.uniform(
            float(config.saturation_scale_min),
            float(config.saturation_scale_max),
        ),
        temperature_shift=rng.randint(
            -int(config.temperature_shift_max),
            int(config.temperature_shift_max),
        ),
        noise_std=rng.uniform(
            0.0,
            float(config.noise_std_max),
        ),
        shadow_enabled=shadow_enabled,
        shadow_center_xy=(
            rng.uniform(0.20, 0.80),
            rng.uniform(0.20, 0.80),
        ),
        shadow_axes_xy=(
            rng.uniform(0.18, 0.48),
            rng.uniform(0.12, 0.38),
        ),
        shadow_angle_deg=rng.uniform(0.0, 180.0),
        shadow_strength=rng.uniform(
            float(config.shadow_strength_min),
            float(config.shadow_strength_max),
        ),
        jpeg_quality=rng.randint(
            int(config.jpeg_quality_min),
            int(config.jpeg_quality_max),
        ),
        noise_seed=noise_seed,
    )


def _validate_image(image_bgr):
    image = np.asarray(image_bgr)
    if (
        image.ndim != 3
        or image.shape[2] != 3
        or image.dtype != np.uint8
    ):
        raise ValueError(
            "image_bgr must be an HxWx3 uint8 array"
        )
    return image


def _apply_shadow(image, plan):
    if not plan.shadow_enabled:
        return image

    height, width = image.shape[:2]
    center = (
        int(round(plan.shadow_center_xy[0] * (width - 1))),
        int(round(plan.shadow_center_xy[1] * (height - 1))),
    )
    axes = (
        max(1, int(round(plan.shadow_axes_xy[0] * width))),
        max(1, int(round(plan.shadow_axes_xy[1] * height))),
    )

    mask = np.zeros((height, width), dtype=np.float32)
    cv2.ellipse(
        mask,
        center,
        axes,
        float(plan.shadow_angle_deg),
        0.0,
        360.0,
        1.0,
        thickness=-1,
        lineType=cv2.LINE_AA,
    )

    blur_radius = max(
        1,
        int(round(min(height, width) * 0.06)),
    )
    kernel = blur_radius * 2 + 1
    mask = cv2.GaussianBlur(
        mask,
        (kernel, kernel),
        0,
    )

    multiplier = (
        1.0
        - mask[:, :, None]
        * (1.0 - float(plan.shadow_strength))
    )
    return image * multiplier


def apply_augmentation(image_bgr, plan):
    """Apply only RGB-domain transforms; input pixels are never modified."""

    image = _validate_image(image_bgr)
    if not plan.enabled:
        return image.copy()

    working = image.astype(np.float32)

    # Brightness and contrast.
    working = (
        (working - 127.5) * float(plan.contrast)
        + 127.5
    )
    working *= float(plan.brightness)
    working = np.clip(working, 0.0, 255.0)

    # Gamma.
    normalized = working / 255.0
    working = (
        np.power(normalized, float(plan.gamma))
        * 255.0
    )
    working = np.clip(working, 0.0, 255.0)

    # HSV hue and saturation.
    hsv = cv2.cvtColor(
        working.astype(np.uint8),
        cv2.COLOR_BGR2HSV,
    )
    hue = hsv[:, :, 0].astype(np.int16)
    hue = (hue + int(plan.hue_shift)) % 180
    hsv[:, :, 0] = hue.astype(np.uint8)
    saturation = (
        hsv[:, :, 1].astype(np.float32)
        * float(plan.saturation_scale)
    )
    hsv[:, :, 1] = np.clip(
        saturation,
        0.0,
        255.0,
    ).astype(np.uint8)
    working = cv2.cvtColor(
        hsv,
        cv2.COLOR_HSV2BGR,
    ).astype(np.float32)

    # BGR temperature shift: positive warms, negative cools.
    temperature = float(plan.temperature_shift)
    working[:, :, 0] -= temperature
    working[:, :, 2] += temperature
    working = np.clip(working, 0.0, 255.0)

    working = _apply_shadow(working, plan)

    if float(plan.noise_std) > 0.0:
        generator = np.random.default_rng(
            int(plan.noise_seed)
        )
        noise = generator.normal(
            0.0,
            float(plan.noise_std),
            size=working.shape,
        )
        working = working + noise.astype(np.float32)

    working = np.clip(
        working,
        0.0,
        255.0,
    ).astype(np.uint8)

    success, encoded = cv2.imencode(
        ".jpg",
        working,
        [
            int(cv2.IMWRITE_JPEG_QUALITY),
            int(plan.jpeg_quality),
        ],
    )
    if not success:
        raise ValueError("JPEG augmentation encoding failed")

    decoded = cv2.imdecode(
        encoded,
        cv2.IMREAD_COLOR,
    )
    if decoded is None or decoded.shape != image.shape:
        raise ValueError("JPEG augmentation decoding failed")

    return decoded.astype(np.uint8, copy=False)


def augmentation_to_metadata(plan):
    """Convert an augmentation plan to JSON-safe metadata."""

    return {
        "enabled": bool(plan.enabled),
        "brightness": float(plan.brightness),
        "contrast": float(plan.contrast),
        "gamma": float(plan.gamma),
        "hue_shift": int(plan.hue_shift),
        "saturation_scale": float(
            plan.saturation_scale
        ),
        "temperature_shift": int(
            plan.temperature_shift
        ),
        "noise_std": float(plan.noise_std),
        "shadow_enabled": bool(plan.shadow_enabled),
        "shadow_center_xy": [
            float(value)
            for value in plan.shadow_center_xy
        ],
        "shadow_axes_xy": [
            float(value)
            for value in plan.shadow_axes_xy
        ],
        "shadow_angle_deg": float(
            plan.shadow_angle_deg
        ),
        "shadow_strength": float(
            plan.shadow_strength
        ),
        "jpeg_quality": int(plan.jpeg_quality),
    }
