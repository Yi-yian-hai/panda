"""Deterministic exact-quota planning for the three-class Pilot30."""

from dataclasses import asdict, dataclass
import hashlib
import random


PILOT_BINDINGS = (
    ("chint_nxb63_2p", 0, "mcb", "dg_real_chint_nxb63_2p"),
    ("chint_cjx2", 1, "contactor", "dg_real_chint_cjx2"),
    ("chint_sak25", 2, "terminal", "dg_real_chint_sak25"),
)


@dataclass(frozen=True)
class PilotSamplePlan:
    sample_index: int
    sample_id: str
    split: str
    workpiece_id: str
    class_id: int
    class_name: str
    pose_mode: str
    plan_seed: int
    scene_seed: int
    augmentation_seed: int


def _seed(root_seed, namespace, index=0):
    value = f"{int(root_seed)}:{namespace}:{int(index)}".encode()
    return int.from_bytes(hashlib.sha256(value).digest()[:8], "big")


def _validate_bindings(catalog):
    for workpiece_id, class_id, class_name, gazebo_model in PILOT_BINDINGS:
        try:
            profile = catalog.get(workpiece_id)
        except KeyError as exc:
            raise ValueError(f"PILOT_PROFILE_INCOMPATIBLE: {workpiece_id}") from exc
        if not (profile.profile_role == "physical_product"
                and profile.class_id == class_id and profile.class_name == class_name
                and profile.gazebo.model == gazebo_model):
            raise ValueError(f"PILOT_PROFILE_INCOMPATIBLE: {workpiece_id}")


def build_pilot30_plans(root_seed, catalog):
    _validate_bindings(catalog)
    rows = []
    modes = ("upright", "tilt_x", "tilt_y")
    for workpiece_id, class_id, class_name, _ in PILOT_BINDINGS:
        splits = ["train"] * 8 + ["val", "test"]
        random.Random(_seed(root_seed, f"split:{workpiece_id}")).shuffle(splits)
        rows.extend((workpiece_id, class_id, class_name, split, modes[i % 3])
                    for i, split in enumerate(splits))
    random.Random(_seed(root_seed, "global-order")).shuffle(rows)
    return tuple(PilotSamplePlan(
        sample_index=i, sample_id=f"mwv1_{i:06d}", split=row[3],
        workpiece_id=row[0], class_id=row[1], class_name=row[2], pose_mode=row[4],
        plan_seed=_seed(root_seed, "plan", i), scene_seed=_seed(root_seed, "scene", i),
        augmentation_seed=_seed(root_seed, "augmentation", i))
        for i, row in enumerate(rows))


def pilot_plan_for_index(plans, index):
    index = int(index)
    if index < 0 or index >= len(plans):
        raise IndexError(f"sample_index outside plan: {index}")
    return plans[index]


def plan_to_metadata(plan):
    return asdict(plan)
