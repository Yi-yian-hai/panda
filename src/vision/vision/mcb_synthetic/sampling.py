"""Deterministic scene split, pose sampling, and plane placement."""

from dataclasses import dataclass
import hashlib
import math
import random

from .types import ScenePose, rotate_point


@dataclass(frozen=True)
class PoseSamplingConfig:
    pickup_center_x: float = -1.11053
    pickup_center_y: float = -0.83199
    position_x_half_range_m: float = 0.08
    position_y_half_range_m: float = 0.12
    yaw_min_rad: float = -math.pi
    yaw_max_rad: float = math.pi
    roll_min_rad: float = math.radians(-12.0)
    roll_max_rad: float = math.radians(12.0)
    pitch_min_rad: float = math.radians(-12.0)
    pitch_max_rad: float = math.radians(12.0)

    def __post_init__(self):
        values = tuple(float(value) for value in self.__dict__.values())
        if not all(math.isfinite(value) for value in values):
            raise ValueError('pose sampling configuration must be finite')
        if self.position_x_half_range_m < 0.0 or self.position_y_half_range_m < 0.0:
            raise ValueError('position half ranges must be nonnegative')
        for low, high in ((self.yaw_min_rad, self.yaw_max_rad), (self.roll_min_rad, self.roll_max_rad), (self.pitch_min_rad, self.pitch_max_rad)):
            if low > high:
                raise ValueError('pose sampling minimum must not exceed maximum')


def sample_scene_pose(config, seed):
    randomizer = random.Random(int(seed))
    x = config.pickup_center_x + randomizer.uniform(-config.position_x_half_range_m, config.position_x_half_range_m)
    y = config.pickup_center_y + randomizer.uniform(-config.position_y_half_range_m, config.position_y_half_range_m)
    roll = randomizer.uniform(config.roll_min_rad, config.roll_max_rad)
    pitch = randomizer.uniform(config.pitch_min_rad, config.pitch_max_rad)
    yaw = randomizer.uniform(config.yaw_min_rad, config.yaw_max_rad)
    return ScenePose.from_rpy((x, y, 0.0), roll, pitch, yaw)


def lowest_corner_z(local_corners, quaternion):
    rotated = [rotate_point(point, quaternion) for point in local_corners]
    if not rotated:
        raise ValueError('at least one local corner is required')
    return min(point[2] for point in rotated)


def plane_safe_origin_z(local_corners, quaternion, working_plane_z, plane_clearance_m):
    if not math.isfinite(float(working_plane_z)) or not math.isfinite(float(plane_clearance_m)):
        raise ValueError('plane parameters must be finite')
    if plane_clearance_m < 0.0:
        raise ValueError('plane_clearance_m must be nonnegative')
    return float(working_plane_z) + float(plane_clearance_m) - lowest_corner_z(local_corners, quaternion)


def assign_split(scene_group_id, split_seed, train_ratio=0.70, val_ratio=0.20, test_ratio=0.10):
    ratios = tuple(float(value) for value in (train_ratio, val_ratio, test_ratio))
    if any(not math.isfinite(value) or value < 0.0 for value in ratios) or abs(sum(ratios) - 1.0) > 1e-9:
        raise ValueError('split ratios must be nonnegative and sum to one')
    digest = hashlib.sha256('{0}:{1}'.format(int(split_seed), scene_group_id).encode('utf-8')).digest()
    unit_value = int.from_bytes(digest[:8], 'big') / float(1 << 64)
    if unit_value < ratios[0]:
        return 'train'
    if unit_value < ratios[0] + ratios[1]:
        return 'val'
    return 'test'

@dataclass(frozen=True)
class PoseModeConfig:
    """Angular perturbation limits for named MCB pose families."""

    upright_tilt_deg: float = 12.0
    sideways_jitter_deg: float = 6.0
    inverted_jitter_deg: float = 6.0


def sample_pose_mode(config, mode_config, pose_mode, seed):
    """Sample a deterministic position and orientation for one named pose mode."""

    randomizer = random.Random(int(seed))

    x = randomizer.uniform(
        config.pickup_center_x - config.position_x_half_range_m,
        config.pickup_center_x + config.position_x_half_range_m,
    )
    y = randomizer.uniform(
        config.pickup_center_y - config.position_y_half_range_m,
        config.pickup_center_y + config.position_y_half_range_m,
    )
    yaw = randomizer.uniform(
        config.yaw_min_rad,
        config.yaw_max_rad,
    )

    if pose_mode == "upright":
        tilt = math.radians(float(mode_config.upright_tilt_deg))
        roll = randomizer.uniform(-tilt, tilt)
        pitch = randomizer.uniform(-tilt, tilt)

    elif pose_mode == "sideways":
        jitter = math.radians(
            float(mode_config.sideways_jitter_deg)
        )
        sign = randomizer.choice((-1.0, 1.0))
        if randomizer.randrange(2) == 0:
            roll = (
                sign * math.pi / 2.0
                + randomizer.uniform(-jitter, jitter)
            )
            pitch = randomizer.uniform(-jitter, jitter)
        else:
            roll = randomizer.uniform(-jitter, jitter)
            pitch = (
                sign * math.pi / 2.0
                + randomizer.uniform(-jitter, jitter)
            )

    elif pose_mode == "inverted":
        jitter = math.radians(
            float(mode_config.inverted_jitter_deg)
        )
        sign = randomizer.choice((-1.0, 1.0))
        if randomizer.randrange(2) == 0:
            roll = (
                sign * math.pi
                + randomizer.uniform(-jitter, jitter)
            )
            pitch = randomizer.uniform(-jitter, jitter)
        else:
            roll = randomizer.uniform(-jitter, jitter)
            pitch = (
                sign * math.pi
                + randomizer.uniform(-jitter, jitter)
            )

    else:
        raise ValueError(
            "unsupported pose_mode: {0}".format(pose_mode)
        )

    return ScenePose.from_rpy(
        (x, y, 0.0),
        roll,
        pitch,
        yaw,
    )
