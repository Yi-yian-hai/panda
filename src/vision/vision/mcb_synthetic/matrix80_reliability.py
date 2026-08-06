"""Matrix80 runtime event logging and reliability metrics."""

from collections import Counter, defaultdict
from datetime import datetime
import json
from pathlib import Path
import re


_REJECTION_PATTERN = re.compile(
    r"样本\s+(?P<sample_id>mcb_\d+)\s+"
    r"第(?P<attempt>\d+)次尝试拒绝:\s*"
    r"(?P<reason>[A-Za-z0-9_:\-.]+)"
)

_GENERATED_PATTERN = re.compile(
    r"已生成(?:正样本|硬负样本)?\s*"
    r"(?P<sample_id>mcb_\d+)"
)


def parse_generator_log(text):
    """Parse one generator invocation's textual result."""

    raw_text = "" if text is None else str(text)
    rejection_counts = Counter()
    attempts = []
    sample_ids = []

    for match in _REJECTION_PATTERN.finditer(raw_text):
        attempts.append(int(match.group("attempt")))
        sample_ids.append(match.group("sample_id"))
        rejection_counts[match.group("reason")] += 1

    generated_match = _GENERATED_PATTERN.search(raw_text)
    generated = generated_match is not None

    if generated_match is not None:
        sample_ids.append(generated_match.group("sample_id"))

    sample_id = sample_ids[-1] if sample_ids else None

    if generated:
        attempt_count = (
            max(attempts) + 1
            if attempts
            else 1
        )
    else:
        attempt_count = max(attempts) if attempts else 0

    return {
        "sample_id": sample_id,
        "attempt_count": attempt_count,
        "rejection_counts": dict(
            sorted(rejection_counts.items())
        ),
        "generated": generated,
    }


def append_runtime_event(path, event):
    """Append one JSON object to a runtime JSONL event log."""

    if not isinstance(event, dict):
        raise TypeError("RUNTIME_EVENT_NOT_MAPPING")

    event_path = Path(path).expanduser().resolve()
    event_path.parent.mkdir(parents=True, exist_ok=True)

    with event_path.open("a", encoding="utf-8") as stream:
        stream.write(
            json.dumps(
                event,
                ensure_ascii=False,
                allow_nan=False,
                sort_keys=True,
            )
            + "\n"
        )


def load_runtime_events(path):
    """Load runtime JSONL events with stable parse errors."""

    event_path = Path(path).expanduser().resolve()

    if not event_path.exists():
        return []

    events = []

    for line_number, line in enumerate(
        event_path.read_text(encoding="utf-8").splitlines(),
        1,
    ):
        if not line.strip():
            continue

        try:
            event = json.loads(line)
        except json.JSONDecodeError as exc:
            raise ValueError(
                "RUNTIME_EVENT_INVALID: line {0}: {1}".format(
                    line_number,
                    exc,
                )
            ) from exc

        if not isinstance(event, dict):
            raise ValueError(
                "RUNTIME_EVENT_INVALID: line {0}: "
                "event must be an object".format(line_number)
            )

        events.append(event)

    return events


def _parse_time(value):
    if value is None:
        return None

    if isinstance(value, datetime):
        return value

    text = str(value).strip().replace("Z", "+00:00")

    try:
        return datetime.fromisoformat(text)
    except ValueError as exc:
        raise ValueError(
            "RELIABILITY_TIME_INVALID: {0}".format(value)
        ) from exc


def _sample_category(sample):
    if sample.get("sample_kind") == "positive":
        return str(sample.get("pose_mode"))

    negative_kind = sample.get("negative_kind")

    if negative_kind == "similar_object":
        return "similar_object:{0}".format(
            sample.get("similar_object_source")
        )

    return str(negative_kind)


def _attempt_summary(sample_ids, attempts_by_sample):
    values = [
        int(attempts_by_sample[sample_id])
        for sample_id in sample_ids
        if int(attempts_by_sample.get(sample_id, 0)) > 0
    ]

    if not values:
        return {
            "sample_count": 0,
            "total_attempts": 0,
            "mean_attempt_count": 0.0,
            "maximum_attempt_count": 0,
        }

    return {
        "sample_count": len(values),
        "total_attempts": sum(values),
        "mean_attempt_count": (
            sum(values) / float(len(values))
        ),
        "maximum_attempt_count": max(values),
    }


def build_reliability_report(
    profile,
    events,
    started_at,
    finished_at,
):
    """Aggregate deterministic Matrix80 runtime reliability metrics."""

    if not isinstance(profile, dict):
        raise TypeError("RELIABILITY_PROFILE_NOT_MAPPING")

    event_list = list(events)
    profile_samples = profile.get("samples", [])
    expected_by_id = {
        str(sample["sample_id"]): sample
        for sample in profile_samples
    }

    generated_ids = set()
    skipped_ids = set()
    failed_events = 0
    runner_starts = 0
    explicit_restarts = 0
    rejection_counts = Counter()
    attempts_by_sample = defaultdict(int)
    camera_gate_failures = 0
    gazebo_service_failures = 0
    generator_nonzero_exits = 0
    manual_sample_surgery = False

    for event in event_list:
        if not isinstance(event, dict):
            raise TypeError("RELIABILITY_EVENT_NOT_MAPPING")

        event_type = str(event.get("event_type", ""))
        sample_id = event.get("sample_id")

        if sample_id is not None:
            sample_id = str(sample_id)

        if event_type == "runner_started":
            runner_starts += 1
        elif event_type == "runner_restart":
            explicit_restarts += 1
        elif event_type == "sample_generated":
            if sample_id:
                generated_ids.add(sample_id)
        elif event_type == "sample_skipped":
            if sample_id:
                skipped_ids.add(sample_id)
        elif event_type == "sample_failed":
            failed_events += 1
        elif event_type == "camera_gate_failure":
            camera_gate_failures += 1
        elif event_type == "gazebo_service_failure":
            gazebo_service_failures += 1
        elif (
            event_type == "generator_exit"
            and int(event.get("exit_code", 0)) != 0
        ):
            generator_nonzero_exits += 1
        elif event_type == "manual_sample_surgery":
            manual_sample_surgery = True

        if bool(event.get("manual_sample_surgery", False)):
            manual_sample_surgery = True

        if (
            sample_id
            and event_type in {
                "sample_generated",
                "sample_failed",
            }
        ):
            attempts_by_sample[sample_id] += max(
                0,
                int(event.get("attempt_count", 0)),
            )

        event_rejections = event.get(
            "rejection_counts",
            {},
        )

        if isinstance(event_rejections, dict):
            for reason, count in event_rejections.items():
                rejection_counts[str(reason)] += int(count)

    runner_restart_count = max(
        explicit_restarts,
        max(runner_starts - 1, 0),
    )

    attempted_ids = sorted(
        sample_id
        for sample_id, count in attempts_by_sample.items()
        if count > 0
    )
    attempt_values = [
        attempts_by_sample[sample_id]
        for sample_id in attempted_ids
    ]

    category_ids = defaultdict(list)

    for sample_id, sample in expected_by_id.items():
        category_ids[_sample_category(sample)].append(
            sample_id
        )

    category_attempts = {
        category: _attempt_summary(
            sample_ids,
            attempts_by_sample,
        )
        for category, sample_ids in sorted(
            category_ids.items()
        )
    }

    extreme_ids = [
        sample_id
        for sample_id, sample in expected_by_id.items()
        if sample.get("negative_kind")
        == "extreme_occlusion"
    ]

    started = _parse_time(started_at)
    finished = _parse_time(finished_at)

    duration_seconds = None

    if started is not None and finished is not None:
        duration_seconds = (
            finished - started
        ).total_seconds()

        if duration_seconds < 0:
            raise ValueError(
                "RELIABILITY_TIME_ORDER_INVALID"
            )

    return {
        "profile_name": profile.get("profile_name"),
        "started_at": (
            started.isoformat()
            if started is not None
            else None
        ),
        "finished_at": (
            finished.isoformat()
            if finished is not None
            else None
        ),
        "total_duration_seconds": duration_seconds,
        "event_count": len(event_list),
        "generated_count": len(generated_ids),
        "skipped_count": len(skipped_ids),
        "failed_count": failed_events,
        "runner_restart_count": runner_restart_count,
        "total_rejections": sum(
            rejection_counts.values()
        ),
        "rejection_counts": dict(
            sorted(rejection_counts.items())
        ),
        "maximum_attempt_count": (
            max(attempt_values)
            if attempt_values
            else 0
        ),
        "mean_attempt_count": (
            sum(attempt_values)
            / float(len(attempt_values))
            if attempt_values
            else 0.0
        ),
        "attempts_by_sample": {
            sample_id: attempts_by_sample[sample_id]
            for sample_id in attempted_ids
        },
        "category_attempts": category_attempts,
        "extreme_occlusion_attempts": (
            _attempt_summary(
                extreme_ids,
                attempts_by_sample,
            )
        ),
        "camera_gate_failures": camera_gate_failures,
        "gazebo_service_failures": gazebo_service_failures,
        "generator_nonzero_exits": generator_nonzero_exits,
        "manual_sample_surgery": manual_sample_surgery,
    }
