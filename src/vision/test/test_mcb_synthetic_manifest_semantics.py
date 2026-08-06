import json

from vision.mcb_synthetic.dataset_writer import (
    DatasetWriter,
    SamplePayload,
)


def test_manifest_preserves_similar_object_source_from_metadata(
    tmp_path,
):
    writer = DatasetWriter(tmp_path)

    payload = SamplePayload(
        sample_id="mcb_000082",
        split="train",
        seed=15868126568085699946,
        scene_group_id="scene-000082",
        rgb_png=b"rgb",
        depth_npy=b"depth",
        label_line="",
        metadata={
            "schema_version": 2,
            "sample_id": "mcb_000082",
            "split": "train",
            "sample_kind": "hard_negative",
            "pose_mode": None,
            "negative_kind": "similar_object",
            "similar_object_source": "industrial_model",
        },
        preview_png=b"preview",
        sample_kind="hard_negative",
        pose_mode=None,
        negative_kind="similar_object",
    )

    writer.write_sample(payload)

    records = [
        json.loads(line)
        for line in writer.manifest_path.read_text(
            encoding="utf-8"
        ).splitlines()
        if line.strip()
    ]

    assert len(records) == 1
    assert (
        records[0]["similar_object_source"]
        == "industrial_model"
    )
