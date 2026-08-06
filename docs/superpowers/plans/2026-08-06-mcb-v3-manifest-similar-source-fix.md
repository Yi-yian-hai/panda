# MCB V3 Manifest Similar-Object Source Fix Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Preserve `similar_object_source` in every committed dataset manifest record by copying the already-validated semantic value from sample metadata.

**Architecture:** `build_v3_identity()` remains the semantic source of truth. `DatasetWriter.write_sample()` continues to create the compact manifest record, but now copies `metadata["similar_object_source"]` into that record. No generator dispatch, seed, quota, or dataset-path behavior changes.

**Tech Stack:** Python 3.10, pytest, ROS 2 Humble, colcon.

## Global Constraints

- Use root plan seed `20260805`; do not change seed derivation.
- Do not edit existing dataset manifests by hand.
- Do not touch committed Matrix80 samples until code and regression verification pass.
- Preserve existing manifest-as-commit atomicity.
- Implement only `similar_object_source`; do not broaden the manifest schema in this fix.

---

### Task 1: Preserve Similar-Object Source in Manifest

**Files:**
- Modify: `src/vision/vision/mcb_synthetic/dataset_writer.py`
- Create: `src/vision/test/test_mcb_synthetic_manifest_semantics.py`

**Interfaces:**
- Consumes: `SamplePayload.metadata: dict`
- Produces: manifest field `similar_object_source: str | None`

- [ ] Write a failing test that commits a hard-negative similar-object payload whose metadata source is `industrial_model`.
- [ ] Run the test and verify RED because the manifest record omits `similar_object_source`.
- [ ] Add one manifest mapping from `payload.metadata.get("similar_object_source")`.
- [ ] Run the focused test and verify GREEN.
- [ ] Run dataset writer, Matrix80 checker/runner, Matrix16 runner, full MCB synthetic tests, Python compilation, `vision` build, and `git diff --check`.
- [ ] Commit only after all verification commands return zero.
