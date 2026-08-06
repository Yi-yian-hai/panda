"""Deterministic generated boxes and fixed industrial model catalog."""

from dataclasses import dataclass
import math
from pathlib import Path
import random
from xml.sax.saxutils import escape

import yaml


GENERATED_FAMILIES = (
    ("dark_gray_module", (0.16, 0.18, 0.20, 1.0)),
    ("blue_enclosure", (0.08, 0.22, 0.55, 1.0)),
    ("white_terminal", (0.82, 0.82, 0.78, 1.0)),
    ("black_flat_controller", (0.03, 0.03, 0.04, 1.0)),
)


@dataclass(frozen=True)
class GeneratedBoxDescriptor:
    family: str
    size_m: tuple[float, float, float]
    rgba: tuple[float, float, float, float]


@dataclass(frozen=True)
class IndustrialModelDescriptor:
    model_id: str
    model_sdf: Path


def _positive_size(size_m):
    if len(size_m) != 3:
        raise ValueError("mcb_size_m must contain exactly three values")
    values = tuple(float(value) for value in size_m)
    if any(
        not math.isfinite(value) or value <= 0.0
        for value in values
    ):
        raise ValueError("mcb_size_m values must be finite and positive")
    return values


def sample_generated_box(seed, mcb_size_m):
    """Sample one generated box using the approved MCB-relative ranges."""

    mcb_x, mcb_y, mcb_z = _positive_size(mcb_size_m)
    rng = random.Random(int(seed))
    family, rgba = GENERATED_FAMILIES[
        rng.randrange(len(GENERATED_FAMILIES))
    ]

    return GeneratedBoxDescriptor(
        family=family,
        size_m=(
            mcb_x * rng.uniform(0.65, 1.35),
            mcb_y * rng.uniform(0.65, 1.35),
            mcb_z * rng.uniform(0.45, 1.20),
        ),
        rgba=rgba,
    )


def _number(value):
    return format(float(value), ".12g")


def build_box_sdf(entity_name, descriptor):
    """Create a static collision/visual box suitable for Gazebo spawning."""

    name = str(entity_name).strip()
    if not name:
        raise ValueError("entity_name must not be empty")

    size = _positive_size(descriptor.size_m)
    if len(descriptor.rgba) != 4:
        raise ValueError("rgba must contain exactly four values")
    rgba = tuple(float(value) for value in descriptor.rgba)
    if any(not math.isfinite(value) for value in rgba):
        raise ValueError("rgba values must be finite")

    size_text = " ".join(_number(value) for value in size)
    rgba_text = " ".join(_number(value) for value in rgba)
    escaped_name = escape(name, {'"': "&quot;"})

    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{escaped_name}">
    <static>true</static>
    <link name="body">
      <collision name="collision">
        <geometry>
          <box>
            <size>{size_text}</size>
          </box>
        </geometry>
      </collision>
      <visual name="visual">
        <geometry>
          <box>
            <size>{size_text}</size>
          </box>
        </geometry>
        <material>
          <ambient>{rgba_text}</ambient>
          <diffuse>{rgba_text}</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""


def load_industrial_whitelist(path, workspace_root):
    """Load only explicitly listed model SDFs; directory scanning is forbidden."""

    config_path = Path(path).expanduser().resolve()
    root = Path(workspace_root).expanduser().resolve()

    if not config_path.is_file():
        raise ValueError(
            "industrial whitelist does not exist: {0}".format(
                config_path
            )
        )

    data = yaml.safe_load(
        config_path.read_text(encoding="utf-8")
    )
    records = data.get("models") if isinstance(data, dict) else None
    if not isinstance(records, list) or not records:
        raise ValueError(
            "industrial whitelist must contain a nonempty models list"
        )

    seen = set()
    models = []
    for index, record in enumerate(records):
        if not isinstance(record, dict):
            raise ValueError(
                "industrial model record must be a mapping at index {0}".format(
                    index
                )
            )

        model_id = str(record.get("id", "")).strip()
        if not model_id:
            raise ValueError(
                "industrial model id must not be empty"
            )
        if model_id in seen:
            raise ValueError(
                "duplicate industrial model id: {0}".format(model_id)
            )
        seen.add(model_id)

        raw_path = str(record.get("model_sdf", "")).strip()
        if not raw_path:
            raise ValueError(
                "industrial model_sdf must not be empty: {0}".format(
                    model_id
                )
            )

        candidate = Path(raw_path).expanduser()
        if not candidate.is_absolute():
            candidate = root / candidate
        candidate = candidate.resolve()

        if not candidate.is_file():
            raise ValueError(
                "industrial model SDF does not exist: {0}".format(
                    candidate
                )
            )

        models.append(
            IndustrialModelDescriptor(
                model_id=model_id,
                model_sdf=candidate,
            )
        )

    return tuple(models)


def select_industrial_model(models, model_slot, attempt):
    """Rotate retries inside the fixed whitelist without geometry fallback."""

    available = tuple(models)
    if not available:
        raise ValueError("industrial whitelist is empty")

    slot = int(model_slot)
    retry = int(attempt)
    if slot < 0:
        raise ValueError("model_slot must be nonnegative")
    if retry < 0:
        raise ValueError("attempt must be nonnegative")

    return available[(slot + retry) % len(available)]
