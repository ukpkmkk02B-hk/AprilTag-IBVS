# AprilTag IBVS Wrench Codegen Tasks

## Goal

Build an AprilTag-based IBVS-inspired TRACK pipeline that uses front-camera image feedback and outputs a normalized six-degree-of-freedom generalized force/moment command:

```text
image -> AprilTag features -> image error -> PID / IBVS-inspired controller
-> Wrench6D(Fx, Fy, Fz, Mx, My, Mz) -> MAVLink RC override -> ROV
```

The controller does not output velocity commands. It outputs normalized force/moment intent for open-loop thruster execution under visual feedback.

## Stage 0: Control Interface Upgrade

Files:

- Modify `ardusub_test_env/test_runner.py`.
- Test `ardusub_test_env/tests/test_wrench6d_mapping.py`.

Tasks:

- Add `Wrench6D(fx, fy, fz, mx, my, mz)`.
- Clamp all normalized commands to `[-1.0, 1.0]`.
- Map all six components to RC channels:
  - `Ch1 <- Fy`
  - `Ch2 <- Fx`
  - `Ch3 <- Fz`
  - `Ch4 <- Mz`
  - `Ch5 <- Mx`
  - `Ch6 <- My`
- Add a send method that dispatches the mapped PWM values through `RC_CHANNELS_OVERRIDE`.
- Add a keepalive stream method for fixed `Wrench6D` commands.
- Verify mapping with a no-hardware unit test.

Status:

- Implemented in the current first pass.

## Stage 1: AprilTag Feature Extraction

Files to create later:

- `ardusub_test_env/vision_apriltag.py`
- `ardusub_test_env/tests/test_apriltag_features.py`

Tasks:

- Capture frames from a camera or video file.
- Detect AprilTag.
- Output:
  - tag ID
  - center pixel `(u, v)`
  - four corners
  - pixel area
  - image-plane rotation angle
  - timestamp
  - detection confidence if available
- Keep this stage dry-run only.

Status:

- Implemented with lazy imports for `opencv-python` and `pupil-apriltags`.

## Stage 2: Image Error and Wrench Control

Files to create later:

- `ardusub_test_env/ibvs_wrench_controller.py`
- `ardusub_test_env/tests/test_ibvs_wrench_controller.py`

Tasks:

- Define image feature error:
  - `ex`: horizontal center error
  - `ey`: vertical center error
  - `e_area`: apparent-size / distance error
  - `e_angle`: in-plane tag angle error
- Implement PID terms for all six wrench outputs.
- First coupled mapping:
  - `Mz` mainly from `ex`
  - `Fz` mainly from `ey`
  - `Fx` mainly from `e_area`
  - `Fy` from lateral image/pose error when available
  - `Mx` from roll-related image/pose error when available
  - `My` from pitch-related image/pose error when available
- Clamp every output before sending.

Status:

- Implemented with pure unit tests for feature error, six-axis output, and lost-target decay.

## Stage 3: TRACK Runner

Files to create later:

- `ardusub_test_env/track_runner.py`
- `ardusub_test_env/config/track_config.json`

Tasks:

- Run camera capture, tag detection, error calculation, control, and MAVLink output in one loop.
- Default to dry-run.
- Require an explicit flag before sending real control.
- Log image features, errors, `Wrench6D`, mapped PWM, and target visibility.

Status:

- Implemented as a dry-run-first CLI. Real MAVLink output requires `--enable-output`.

## Stage 4: Target Loss Behavior

Tasks:

- `TRACKING`: tag visible, normal visual feedback.
- `PREDICTING`: tag lost briefly, decay previous wrench command.
- `RECOVERING`: tag lost too long, neutralize forward force and use bounded search behavior.
- Never continue strong forward `Fx` after target loss.

Status:

- Implemented basic `DETECTING / TRACKING / PREDICTING / RECOVERING` state transitions.

## Stage 5: Hardware Validation

Validation order:

1. Unit tests only.
2. Camera dry-run, no MAVLink output.
3. MAVLink dry-run or SITL.
4. Single-axis pool test for `Mz`.
5. Single-axis pool test for `Fx`.
6. Single-axis pool test for `Fz`.
7. Verify `Fy`, `Mx`, `My` only after confirming RC channel and mixer behavior.
8. Enable coupled TRACK behavior at low gain.

## Safety Defaults

- All outputs start neutral.
- All normalized commands are clamped.
- Real thruster output must be explicit.
- Ch5/Ch6 roll/pitch behavior must be verified on the actual ArduSub setup before use.
