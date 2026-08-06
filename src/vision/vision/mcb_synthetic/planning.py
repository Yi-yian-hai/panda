"""Deterministic exact-quota plans for the MCB V3 dataset."""

from dataclasses import dataclass
import hashlib
import random


@dataclass(frozen=True)
class SamplePlan:
    """Immutable semantic assignment for one dataset slot."""

    sample_index: int
    sample_id: str
    split: str
    sample_kind: str
    pose_mode: str | None
    negative_kind: str | None
    similar_object_source: str | None
    model_slot: int | None
    plan_seed: int
    scene_seed: int
    augmentation_seed: int


TRIAL_BUCKETS = {
    "train": (
        ("positive", "upright", 336),
        ("positive", "sideways", 120),
        ("positive", "inverted", 24),
        ("hard_negative", "empty_scene", 64),
        ("hard_negative", "industrial_clutter", 48),
        ("hard_negative", "similar_object", 32),
        ("hard_negative", "extreme_occlusion", 16),
    ),
    "val": (
        ("positive", "upright", 42),
        ("positive", "sideways", 15),
        ("positive", "inverted", 3),
        ("hard_negative", "empty_scene", 8),
        ("hard_negative", "industrial_clutter", 6),
        ("hard_negative", "similar_object", 4),
        ("hard_negative", "extreme_occlusion", 2),
    ),
    "test": (
        ("positive", "upright", 42),
        ("positive", "sideways", 15),
        ("positive", "inverted", 3),
        ("hard_negative", "empty_scene", 8),
        ("hard_negative", "industrial_clutter", 6),
        ("hard_negative", "similar_object", 4),
        ("hard_negative", "extreme_occlusion", 2),
    ),
}


def _derive_seed(random_seed, namespace, index=0):
    raw = f"{int(random_seed)}:{namespace}:{int(index)}".encode("utf-8")
    return int.from_bytes(hashlib.sha256(raw).digest()[:8], "big")


def build_trial_plans(random_seed):
    """Build the immutable 800-slot trial plan for one root seed."""

    rows = []
    for split, buckets in TRIAL_BUCKETS.items():
        split_rows = []
        for sample_kind, subtype, count in buckets:
            split_rows.extend(
                (sample_kind, subtype, ordinal)
                for ordinal in range(count)
            )
        random.Random(
            _derive_seed(random_seed, f"split:{split}")
        ).shuffle(split_rows)
        rows.extend((split, *row) for row in split_rows)

    random.Random(
        _derive_seed(random_seed, "global-order")
    ).shuffle(rows)

    source_counts = {
        "geometry": 0,
        "industrial_model": 0,
    }
    plans = []

    for index, (split, sample_kind, subtype, ordinal) in enumerate(rows):
        pose_mode = subtype if sample_kind == "positive" else None
        negative_kind = (
            subtype if sample_kind == "hard_negative" else None
        )

        similar_object_source = None
        model_slot = None
        if negative_kind == "similar_object":
            similar_object_source = (
                "geometry"
                if ordinal % 2 == 0
                else "industrial_model"
            )
            model_slot = source_counts[similar_object_source]
            source_counts[similar_object_source] += 1

        plans.append(
            SamplePlan(
                sample_index=index,
                sample_id=f"mcb_{index:06d}",
                split=split,
                sample_kind=sample_kind,
                pose_mode=pose_mode,
                negative_kind=negative_kind,
                similar_object_source=similar_object_source,
                model_slot=model_slot,
                plan_seed=_derive_seed(random_seed, "plan", index),
                scene_seed=_derive_seed(random_seed, "scene", index),
                augmentation_seed=_derive_seed(
                    random_seed,
                    "augmentation",
                    index,
                ),
            )
        )

    if len(plans) != 800:
        raise ValueError(
            f"invalid trial plan length: {len(plans)}"
        )

    sample_ids = {plan.sample_id for plan in plans}
    if len(sample_ids) != 800:
        raise ValueError("trial plan contains duplicate sample IDs")

    if source_counts != {
        "geometry": 20,
        "industrial_model": 20,
    }:
        raise ValueError(
            f"invalid similar-object source quotas: {source_counts}"
        )

    return tuple(plans)


def plan_for_index(plans, sample_index):
    """Return one plan without permitting Python negative indexing."""

    index = int(sample_index)
    if index < 0 or index >= len(plans):
        raise IndexError(
            f"sample_index outside plan: {index}"
        )
    return plans[index]


def plan_to_metadata(plan):
    """Serialize semantic plan fields for sample metadata."""

    return {
        "sample_index": plan.sample_index,
        "sample_kind": plan.sample_kind,
        "pose_mode": plan.pose_mode,
        "negative_kind": plan.negative_kind,
        "similar_object_source": plan.similar_object_source,
        "model_slot": plan.model_slot,
        "plan_seed": plan.plan_seed,
        "scene_seed": plan.scene_seed,
        "augmentation_seed": plan.augmentation_seed,
    }
