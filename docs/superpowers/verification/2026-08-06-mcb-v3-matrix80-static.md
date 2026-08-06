# MCB V3 Matrix80 Static Verification

- Verified at: 2026-08-06T21:59:33+08:00
- Baseline commit: `83238aff230c07c2e6c1f502295f612e0745e01d`
- Baseline subject: `feat: add resumable Matrix80 runner`
- Gazebo used: `false`
- Dataset generation performed: `false`

## Commands

```bash
python3 src/vision/test/test_mcb_v3_matrix80_selection.py
```

```bash
python3 src/vision/test/test_mcb_v3_matrix80_checker.py
```

```bash
python3 src/vision/test/test_mcb_v3_matrix80_reliability.py
```

```bash
python3 src/vision/test/test_mcb_v3_matrix80_runner.py
```

```bash
python3 -m unittest discover -s src/vision/test -p 'test_mcb_synthetic*.py'
```

```bash
bash -n src/vision/scripts/run_mcb_v3_matrix80.sh
```

```bash
python3 -m py_compile src/vision/vision/mcb_synthetic/matrix80_profile.py src/vision/vision/mcb_synthetic/matrix80_check.py src/vision/vision/mcb_synthetic/matrix80_reliability.py src/vision/scripts/write_mcb_v3_matrix80_config.py src/vision/scripts/check_mcb_v3_matrix80.py
```

```bash
python3 src/vision/scripts/write_mcb_v3_matrix80_config.py /tmp/mcb_synthetic_matrix80.generated.yaml
```

```bash
cmp /tmp/mcb_synthetic_matrix80.generated.yaml src/vision/config/mcb_synthetic_matrix80.yaml
```

```bash
source /opt/ros/humble/setup.bash
```

```bash
colcon build --symlink-install --packages-select vision
```

```bash
git --no-pager diff --check
```

```bash
git status -sb
```

## Test Results

| Test group | Tests | Exit code | Result |
|---|---:|---:|---|
| Matrix80 deterministic selection | 6 | 0 | PASS |
| Matrix80 dataset checker | 14 | 0 | PASS |
| Matrix80 reliability metrics | 10 | 0 | PASS |
| Matrix80 resumable runner | 8 | 0 | PASS |
| MCB synthetic regression | 143 | 0 | PASS |

## Syntax and Configuration

- Shell syntax exit code: `0`
- Python compile exit code: `0`
- Matrix80 config generation exit code: `0`
- Byte-for-byte config comparison exit code: `0`

## Build and Git

- Vision build: `success`
- Vision build exit code: `0`
- Git diff check exit code: `0`

## Acceptance

All Task 6 static verification commands completed with exit code 0.
The Matrix80 implementation is ready for the later headless Gazebo trial.
