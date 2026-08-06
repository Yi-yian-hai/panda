"""Deterministic lighting/occluder parameters and batch size estimates."""

from dataclasses import dataclass
import math
import random

from .gazebo_client import DATASET_OCCLUDER_PREFIX


@dataclass(frozen=True)
class OccluderSpec:
    name: str
    size_m: tuple
    offset_xy_m: tuple
    yaw_rad: float
    rgba: tuple


@dataclass(frozen=True)
class SceneRandomization:
    lighting: dict
    occluders: tuple
    occlusion_mode: str


@dataclass(frozen=True)
class ExtremeOccluderPlan:
    # Deterministic 2-3 box proposal for extreme occlusion.
    occluders: tuple
    geometric_coverage_fraction: float


def _finite_tuple(values, length, name):
    result = tuple(float(value) for value in values)
    if len(result) != length or not all(math.isfinite(value) for value in result):
        raise ValueError('{0} must contain {1} finite values'.format(name, length))
    return result


def sample_scene_randomization(seed, lighting_enabled, occlusion_enabled, maximum_occluders):
    """Return a reproducible scene plan without mutating Gazebo."""

    maximum_occluders = int(maximum_occluders)
    if maximum_occluders < 0 or maximum_occluders > 2:
        raise ValueError('maximum_occluders must be in [0, 2]')
    randomizer = random.Random(int(seed) ^ 0x4D43424F)
    if lighting_enabled:
        lighting = {
            'enabled': True,
            'diffuse_scale': randomizer.uniform(0.70, 1.15),
            'specular_scale': randomizer.uniform(0.50, 1.10),
            'attenuation_constant': randomizer.uniform(0.7, 1.0),
            'attenuation_linear': randomizer.uniform(0.0, 0.08),
            'attenuation_quadratic': randomizer.uniform(0.0, 0.02),
        }
    else:
        lighting = {'enabled': False, 'disabled_reason': 'CONFIG_DISABLED'}
    if not occlusion_enabled:
        return SceneRandomization(lighting, (), 'disabled')
    count = randomizer.randint(0, maximum_occluders)
    occluders = []
    for index in range(count):
        side = -1.0 if index % 2 == 0 else 1.0
        size = (
            randomizer.uniform(0.012, 0.030),
            randomizer.uniform(0.015, 0.040),
            randomizer.uniform(0.035, 0.095),
        )
        offset = (
            side * randomizer.uniform(0.025, 0.055),
            randomizer.uniform(-0.045, 0.045),
        )
        rgba = (
            randomizer.uniform(0.10, 0.85),
            randomizer.uniform(0.10, 0.85),
            randomizer.uniform(0.10, 0.85),
            1.0,
        )
        occluders.append(OccluderSpec(
            '{0}{1}'.format(DATASET_OCCLUDER_PREFIX, index),
            size, offset, randomizer.uniform(-math.pi, math.pi), rgba,
        ))
    return SceneRandomization(lighting, tuple(occluders), 'none' if not occluders else 'partial_box')



def sample_extreme_occluders(
    seed,
    target_size_m,
    minimum_count=2,
    maximum_count=3,
    minimum_coverage=0.90,
    maximum_coverage=0.98,
):
    # Plan target-overlapping plates; depth comparison is the final gate.
    target_size = _finite_tuple(
        target_size_m,
        3,
        "target_size_m",
    )
    if any(value <= 0.0 for value in target_size):
        raise ValueError(
            "target_size_m must be positive"
        )

    minimum_count = int(minimum_count)
    maximum_count = int(maximum_count)
    if (
        minimum_count < 2
        or maximum_count > 3
        or minimum_count > maximum_count
    ):
        raise ValueError(
            "extreme occluder count must stay in [2, 3]"
        )

    minimum_coverage = float(minimum_coverage)
    maximum_coverage = float(maximum_coverage)
    if (
        not math.isfinite(minimum_coverage)
        or not math.isfinite(maximum_coverage)
        or minimum_coverage < 0.0
        or maximum_coverage > 1.0
        or minimum_coverage > maximum_coverage
    ):
        raise ValueError(
            "coverage bounds must satisfy 0 <= min <= max <= 1"
        )

    randomizer = random.Random(
        int(seed) ^ 0x45585452
    )
    count = randomizer.randint(
        minimum_count,
        maximum_count,
    )
    coverage = randomizer.uniform(
        minimum_coverage,
        maximum_coverage,
    )

    # The target can rotate around world Z. Its apparent lateral
    # span can therefore approach the XY diagonal rather than merely
    # max(size_x, size_y).
    target_width = math.hypot(
        target_size[0],
        target_size[1],
    )
    target_height = target_size[2]
    covered_span = target_width * coverage

    nominal_segment_width = (
        covered_span / float(count)
    )

    # Adjacent plates must overlap. Plates that only touch in their
    # nominal pose expose gaps after the allowed yaw perturbation.
    overlap_margin = max(
        0.002,
        target_width * 0.03,
    )

    plate_width = (
        nominal_segment_width
        + overlap_margin
    )

    start_lateral = (
        -covered_span / 2.0
        + nominal_segment_width / 2.0
    )

    occluders = []
    for index in range(count):
        size = (
            plate_width,
            randomizer.uniform(0.010, 0.016),
            max(
                target_height
                * randomizer.uniform(1.70, 2.20),
                0.055,
            ),
        )
        offset = (
            start_lateral
            + index * nominal_segment_width,
            randomizer.uniform(-0.004, 0.004),
        )
        rgba = (
            randomizer.uniform(0.12, 0.82),
            randomizer.uniform(0.12, 0.82),
            randomizer.uniform(0.12, 0.82),
            1.0,
        )
        occluders.append(
            OccluderSpec(
                DATASET_OCCLUDER_PREFIX
                + str(index),
                size,
                offset,
                randomizer.uniform(
                    -math.radians(3.0),
                    math.radians(3.0),
                ),
                rgba,
            )
        )

    return ExtremeOccluderPlan(
        tuple(occluders),
        coverage,
    )


def occluder_box_sdf(size_m, rgba):
    size = _finite_tuple(size_m, 3, 'size_m')
    color = _finite_tuple(rgba, 4, 'rgba')
    if any(value <= 0.0 for value in size):
        raise ValueError('occluder size must be positive')
    if any(value < 0.0 or value > 1.0 for value in color):
        raise ValueError('occluder rgba must be in [0, 1]')
    size_text = ' '.join('{0:.6f}'.format(value) for value in size)
    color_text = ' '.join('{0:.6f}'.format(value) for value in color)
    return (
        '<?xml version="1.0"?><sdf version="1.7"><model name="dataset_occluder">'
        '<static>true</static><link name="body"><collision name="collision">'
        '<geometry><box><size>{0}</size></box></geometry></collision>'
        '<visual name="visual"><geometry><box><size>{0}</size></box></geometry>'
        '<material><ambient>{1}</ambient><diffuse>{1}</diffuse></material>'
        '</visual></link></model></sdf>'
    ).format(size_text, color_text)


def validate_requested_sample_count(num_samples):
    value = int(num_samples)
    if value < 1 or value > 200:
        raise ValueError('num_samples must be in [1, 200] without explicit higher-volume approval')
    return value


def estimate_dataset_storage(num_samples, width, height, depth_bytes_per_pixel, rgb_bytes_per_pixel_estimate=0.8):
    count, width, height = int(num_samples), int(width), int(height)
    depth_bpp = int(depth_bytes_per_pixel)
    if min(count, width, height, depth_bpp) <= 0:
        raise ValueError('storage estimate inputs must be positive')
    depth = width * height * depth_bpp
    rgb = int(width * height * float(rgb_bytes_per_pixel_estimate))
    metadata = 32 * 1024
    preview = rgb
    per_sample = depth + rgb + metadata + preview
    return {
        'rgb_bytes_per_sample': rgb,
        'depth_bytes_per_sample': depth,
        'metadata_bytes_per_sample': metadata,
        'preview_bytes_per_sample': preview,
        'bytes_per_sample': per_sample,
        'total_bytes': per_sample * count,
    }
