# MCB V3 Required Scene Entity Gate Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Refuse every synthetic sample attempt unless all five production-line baseline entities exist in Gazebo.

**Architecture:** Add a pure validation helper that queries required entity names and raises the stable `SCENE_INCOMPLETE` reason with the complete missing-name list. The ROS node exposes the five names through the `required_scene_entities` string-array parameter and invokes the helper before every scene handler attempt. A missing baseline entity is fatal for the current generator process, so no RGB, depth, label, metadata, preview, or manifest record is committed.

**Tech Stack:** Python 3.10, ROS 2 Humble, Gazebo Classic 11, pytest/unittest, colcon.

## Global Constraints

- Preserve root plan seed `20260805` and all derived seeds.
- Do not modify planning quotas, selected Matrix80 indices, or scene handlers.
- Do not mutate the existing Matrix80 dataset in this task.
- Preserve manifest-as-commit semantics.
- Required baseline entities are exactly:
  - `dg_transfer_conveyor_infeed`
  - `dg_transfer_conveyor_buffer`
  - `dg_transfer_conveyor_outfeed`
  - `dg_shared_assembly_station`
  - `dg_robot3_overhead_rgbd_camera`
- Empty required-entity configuration fails closed.
- `SCENE_INCOMPLETE` is non-retryable inside one generator process.

---

### Task 1: Add Required Scene Entity Gate

**Files:**
- Modify: `src/vision/vision/mcb_synthetic/generator_node.py`
- Create: `src/vision/test/test_mcb_synthetic_scene_entity_gate.py`

**Interfaces:**
- Consumes: `required_scene_entities: Sequence[str]`, `query(entity_name) -> response`
- Produces: ordered tuple of confirmed entity names, or `GenerationError("SCENE_INCOMPLETE", detail)`

- [ ] Write a failing pure-Python test for accepted, missing, empty, and generator-wiring behavior.
- [ ] Run the focused test and verify RED because the helper is absent.
- [ ] Add `DEFAULT_REQUIRED_SCENE_ENTITIES`.
- [ ] Add `validate_required_scene_entities(required_entities, query)`.
- [ ] Declare the `required_scene_entities` ROS string-array parameter.
- [ ] Invoke the gate before every handler attempt.
- [ ] Re-raise `SCENE_INCOMPLETE` after recording one rejection so it is not retried ten times.
- [ ] Run focused GREEN, generator tests, runner tests, all MCB synthetic tests, Python compilation, `git diff --check`, and the `vision` build.
- [ ] Commit only after every verification command returns zero.
