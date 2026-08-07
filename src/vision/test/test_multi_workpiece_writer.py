import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.multi_workpiece_synthetic.writer import MultiWorkpieceDatasetWriter, PilotSamplePayload


def payload(sample_id="mwv1_000000", split="train", label="1 0.2 0.2 0.4 0.2 0.4 0.4 0.2 0.4"):
    return PilotSamplePayload(sample_id,split,9,"scene-0",b"rgb",b"depth",label,
        {"schema_version":2,"sample_id":sample_id,"class_id":1,"workpiece_id":"chint_cjx2"},b"preview")


def test_writer_commits_five_artifacts_and_three_class_yaml(tmp_path):
    writer=MultiWorkpieceDatasetWriter(tmp_path); paths=writer.write_sample(payload())
    assert all(path.is_file() for path in paths.values())
    assert (tmp_path/"data.yaml").read_text().endswith("  2: terminal\n")
    record=json.loads((tmp_path/"manifests/samples.jsonl").read_text())
    assert record["sample_id"]=="mwv1_000000" and set(record["files"])=={"image","label","depth","metadata","preview"}


def test_writer_rejects_bad_id_duplicate_and_not_exactly_one_label(tmp_path):
    writer=MultiWorkpieceDatasetWriter(tmp_path)
    with pytest.raises(ValueError,match="invalid sample_id"): writer.write_sample(payload("mcb_000000"))
    with pytest.raises(ValueError,match="exactly one"): writer.write_sample(payload(label="\n"))
    with pytest.raises(ValueError,match="exactly one"): writer.write_sample(payload(label=payload().label_line+"\n"+payload().label_line))
    writer.write_sample(payload())
    with pytest.raises(FileExistsError): writer.write_sample(payload())


def test_writer_rejects_label_class_metadata_mismatch(tmp_path):
    with pytest.raises(ValueError,match="LABEL_CLASS_MISMATCH"):
        MultiWorkpieceDatasetWriter(tmp_path).write_sample(payload(label="0 0.2 0.2 0.4 0.2 0.4 0.4 0.2 0.4"))
