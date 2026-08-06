"""Deterministic Matrix80 selection and immutable profile helpers."""

from collections import Counter


MATRIX80_ROOT_SEED = 20260805

MATRIX80_SPLIT_QUOTAS = {
    "train": {
        "upright": 34,
        "sideways": 12,
        "inverted": 2,
        "empty_scene": 7,
        "industrial_clutter": 5,
        "similar_object:geometry": 2,
        "similar_object:industrial_model": 1,
        "extreme_occlusion": 1,
    },
    "val": {
        "upright": 4,
        "sideways": 1,
        "inverted": 1,
        "empty_scene": 1,
        "industrial_clutter": 0,
        "similar_object:geometry": 0,
        "similar_object:industrial_model": 1,
        "extreme_occlusion": 0,
    },
    "test": {
        "upright": 4,
        "sideways": 2,
        "inverted": 0,
        "empty_scene": 0,
        "industrial_clutter": 1,
        "similar_object:geometry": 0,
        "similar_object:industrial_model": 0,
        "extreme_occlusion": 1,
    },
}


def matrix80_bucket_key(plan):
    """Return the exact split/subtype quota bucket for one sample plan."""

    if plan.sample_kind == "positive":
        return plan.split, plan.pose_mode

    if plan.negative_kind == "similar_object":
        return (
            plan.split,
            "similar_object:{0}".format(
                plan.similar_object_source
            ),
        )

    return plan.split, plan.negative_kind


def _required_bucket_counts():
    return {
        (split, subtype): int(count)
        for split, quotas in MATRIX80_SPLIT_QUOTAS.items()
        for subtype, count in quotas.items()
    }


def select_matrix80_plans(plans):
    """Select the first required plan from every bucket deterministically."""

    required = _required_bucket_counts()
    counts = Counter()
    selected = []

    for plan in sorted(
        tuple(plans),
        key=lambda item: int(item.sample_index),
    ):
        key = matrix80_bucket_key(plan)
        required_count = required.get(key)

        if required_count is None:
            continue

        if counts[key] >= required_count:
            continue

        selected.append(plan)
        counts[key] += 1

    missing = {
        "{0}:{1}".format(split, subtype):
            required_count - counts[(split, subtype)]
        for (split, subtype), required_count in required.items()
        if counts[(split, subtype)] != required_count
    }

    if missing:
        detail = ", ".join(
            "{0}={1}".format(key, missing[key])
            for key in sorted(missing)
        )
        raise ValueError(
            "MATRIX80_BUCKET_UNDERSUPPLIED: {0}".format(
                detail
            )
        )

    selected.sort(
        key=lambda item: int(item.sample_index)
    )

    indices = [
        int(plan.sample_index)
        for plan in selected
    ]
    sample_ids = [
        str(plan.sample_id)
        for plan in selected
    ]

    if (
        len(indices) != 80
        or len(set(indices)) != 80
        or len(set(sample_ids)) != 80
    ):
        raise ValueError(
            "MATRIX80_SELECTION_DUPLICATE"
        )

    return tuple(selected)


def _profile_sample(plan):
    return {
        "sample_index": int(plan.sample_index),
        "sample_id": str(plan.sample_id),
        "split": str(plan.split),
        "sample_kind": str(plan.sample_kind),
        "pose_mode": (
            None
            if plan.pose_mode is None
            else str(plan.pose_mode)
        ),
        "negative_kind": (
            None
            if plan.negative_kind is None
            else str(plan.negative_kind)
        ),
        "similar_object_source": (
            None
            if plan.similar_object_source is None
            else str(plan.similar_object_source)
        ),
    }


def _expected_summary(selected):
    return {
        "total": len(selected),
        "split_counts": dict(
            Counter(plan.split for plan in selected)
        ),
        "positive": sum(
            plan.sample_kind == "positive"
            for plan in selected
        ),
        "hard_negative": sum(
            plan.sample_kind == "hard_negative"
            for plan in selected
        ),
        "pose_counts": dict(
            Counter(
                plan.pose_mode
                for plan in selected
                if plan.sample_kind == "positive"
            )
        ),
        "negative_counts": dict(
            Counter(
                plan.negative_kind
                for plan in selected
                if plan.sample_kind == "hard_negative"
            )
        ),
        "similar_source_counts": dict(
            Counter(
                plan.similar_object_source
                for plan in selected
                if plan.negative_kind
                == "similar_object"
            )
        ),
        "split_subtype_counts": {
            split: dict(quotas)
            for split, quotas
            in MATRIX80_SPLIT_QUOTAS.items()
        },
    }


def matrix80_profile_dict(
    plans,
    seed=MATRIX80_ROOT_SEED,
):
    """Build the exact serializable Matrix80 profile."""

    selected = select_matrix80_plans(plans)

    return {
        "profile_name": "mcb_v3_matrix80",
        "plan_profile": "trial_800",
        "random_seed": int(seed),
        "batch_size": 10,
        "batch_count": 8,
        "samples": [
            _profile_sample(plan)
            for plan in selected
        ],
        "expected": _expected_summary(selected),
    }


def validate_matrix80_profile(profile, plans):
    """Reject any profile that differs from the immutable selection."""

    expected = matrix80_profile_dict(
        plans,
        seed=MATRIX80_ROOT_SEED,
    )

    if profile != expected:
        raise ValueError(
            "MATRIX80_PROFILE_MISMATCH"
        )

    return None
