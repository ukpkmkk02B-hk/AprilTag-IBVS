# ArUco/PnP TRACK Wrench Codegen Tasks

## Goal

Build an ArUco/PnP TRACK pipeline that uses the ROV front camera to estimate target pose and output a normalized six-degree-of-freedom generalized force/moment command:

```text
image -> OpenCV ArUco -> PnP pose (u, v, x, y, z, yaw)
-> pose/image error -> Wrench6D(Fx, Fy, Fz, Mx, My, Mz)
-> RC_CHANNELS_OVERRIDE -> ROV
```

The controller does not output velocity commands. It outputs normalized force/moment intent for open-loop thruster execution under visual feedback.

`ardusub_test_env/` is the main runtime project. `rov_vision_calib-main/` is the reference vision project whose reusable detection, calibration, and PnP pose modules should be migrated or fused into the main project.

## Current Vision Reference

Use the validated configuration from `rov_vision_calib-main`:

- Dictionary: `DICT_4X4_50`.
- Marker ID: `20`.
- Marker size: `0.04 m`.
- Camera resolution: `1920 x 1080`.
- Calibration file: `rov_vision_calib-main/config/calib_underwater_20_50cm_1080p.yaml`.
- Desired following distance: `0.40 m`.
- Initial control rate: `10 Hz`.

Reference modules:

- `rov_vision_calib-main/src/perception/aruco_detector.py`
- `rov_vision_calib-main/src/perception/pose_estimator.py`
- `rov_vision_calib-main/src/camera/camera_params.py`
- `rov_vision_calib-main/src/camera/uvc_camera.py`
- `rov_vision_calib-main/src/control/visual_servo_p.py`

These are reference files, not final competition runtime files. The main TRACK runner should live under `ardusub_test_env/`.

## Stage 0: Control Interface Upgrade

Files:

- Main interface: `ardusub_test_env/test_runner.py`.
- Wrench mapping: `ardusub_test_env/wrench.py`.
- Test: `ardusub_test_env/tests/test_wrench6d_mapping.py`.

Tasks:

- Add or keep `Wrench6D(fx, fy, fz, mx, my, mz)`.
- Clamp all normalized commands to `[-1.0, 1.0]`.
- Map all six components to RC channels:
  - `Ch1 <- Fy`
  - `Ch2 <- Fx`
  - `Ch3 <- Fz`
  - `Ch4 <- Mz`
  - `Ch5 <- Mx`
  - `Ch6 <- My`
- Send the mapped PWM values through `RC_CHANNELS_OVERRIDE`.
- Keep a stream method for fixed `Wrench6D` commands.
- Verify mapping with a no-hardware unit test.

Status:

- Implemented in the current first pass.

## Stage 1: OpenCV ArUco Detection and PnP Pose

Main-project target:

- Migrate reusable detection and pose estimation logic into `ardusub_test_env/`.
- Keep `rov_vision_calib-main` as the reference source for camera calibration and validation results.

Tasks:

- Capture frames from the configured front camera.
- Detect OpenCV ArUco `DICT_4X4_50`, `marker_id=20`.
- Estimate pose using marker size `0.04 m`, camera matrix, and distortion coefficients.
- Output:
  - marker ID
  - center pixel `(u, v)`
  - four corners
  - PnP translation `(x, y, z)` in meters
  - yaw in degrees or radians with a documented convention
  - timestamp
  - target visibility
- Keep this stage dry-run capable and testable without Pixhawk hardware.

Status:

- Reference implementation exists in `rov_vision_calib-main`.
- Main-project fusion is still pending.

## Stage 2: Pose/Image Error and Wrench Control

Files:

- Main controller: `ardusub_test_env/ibvs_wrench_controller.py`.
- Tests: `ardusub_test_env/tests/test_ibvs_wrench_controller.py`.

Tasks:

- Define control error from measured pose and desired target:
  - horizontal image error from `u - desired_u`
  - vertical image error from `v - desired_v`
  - distance error from `z - 0.40 m`
  - yaw error from measured yaw and desired yaw
- Prefer pose distance `z` over apparent pixel area for `Fx` once PnP pose is available.
- Initial coupled mapping:
  - `Fx` mainly from distance error
  - `Fy` from lateral image or pose error
  - `Fz` from vertical image error
  - `Mz` from horizontal image/yaw alignment
  - `Mx` and `My` remain low-gain or disabled until roll/pitch channel behavior is verified
- Clamp every output before sending.

Status:

- Current first pass supports image-feature control.
- Update needed to use ArUco/PnP pose data as the primary control input.

## Stage 3: TRACK Runner Fusion

Files:

- Main runner: `ardusub_test_env/track_runner.py`.
- Main config: `ardusub_test_env/config/track_config.json`.

Tasks:

- Run camera capture, ArUco detection, PnP pose estimation, error calculation, control, and optional MAVLink output in one loop.
- Default to dry-run.
- Require both `--connect` and `--enable-output` before sending real control.
- Log pose data, image errors, pose errors, `Wrench6D`, mapped PWM, and target visibility.
- Use `rov_vision_calib-main` only as the reference source during migration; final competition runtime should not depend on numbered experiment scripts.

Status:

- Current TRACK runner is dry-run-first and already requires `--enable-output` for real MAVLink output.
- Update needed to use the ArUco/PnP pipeline and the validated marker configuration.

## Stage 4: Target Loss Behavior

Tasks:

- `DETECTING`: no valid marker has been seen yet; command neutral wrench.
- `TRACKING`: marker visible; normal visual feedback.
- `PREDICTING`: marker lost briefly; decay previous wrench command.
- `RECOVERING`: marker lost too long; neutralize forward force and use bounded search behavior.
- Never continue strong forward `Fx` after target loss.

Status:

- Basic `DETECTING / TRACKING / PREDICTING / RECOVERING` transitions are implemented.
- Verify recovery behavior again after pose-based control is fused.

## Stage 5: Hardware Validation

Validation order:

1. Unit tests only.
2. Camera dry-run with ArUco/PnP pose, no MAVLink output.
3. Wrench and mapped PWM dry-run.
4. MAVLink dry-run or SITL/no-thruster check.
5. Single-axis pool test for `Mz`.
6. Single-axis pool test for `Fx`.
7. Single-axis pool test for `Fz`.
8. Verify `Fy`, `Mx`, `My` only after confirming RC channel and mixer behavior.
9. Enable coupled TRACK behavior at low gain and target distance `0.40 m`.

## Safety Defaults

- All outputs start neutral.
- All normalized commands are clamped.
- Real thruster output must be explicit.
- Ch5/Ch6 roll/pitch behavior must be verified on the actual ArduSub setup before use.
- Reference-project RC channel settings must not override the main `Wrench6D` mapping.
