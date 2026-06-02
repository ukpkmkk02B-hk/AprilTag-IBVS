# AGENTS.md

## Project Rules

- Read `skill.md` before generating code.
- Read `ardusub_test_env/test_runner.py` before changing ROV control behavior.
- Treat `ardusub_test_env/test_runner.py` as the current ArduSub MAVLink control interface and open-loop thrust verification script.
- Keep changes small and directly tied to the requested TRACK / IBVS-inspired force-control work.
- Do not delete existing test flow unless explicitly requested.
- Do not send real thruster commands from new code by default. Real output must require an explicit operator action or command-line flag.

## Main Files vs Reference Files

- `ardusub_test_env/` is the main runtime project for the competition ROV.
- `rov_vision_calib-main/` is the reference vision project. Use it as the source of truth for camera calibration, marker identity, pose validation results, and initial visual-servo parameters.
- Future work should migrate or fuse the reusable vision parts from `rov_vision_calib-main/src/` into `ardusub_test_env/` instead of making the competition runner depend on ad-hoc script paths.
- Keep experiment capture scripts, reports, raw data, and validation notes in `rov_vision_calib-main/` as reference material unless the user explicitly asks to move them.
- Do not copy the RC channel table from `rov_vision_calib-main/config/servo_config.yaml` into ROV control code. The main project must keep the `Wrench6D` and ArduSub RC mapping defined below.

## Current Vision Source of Truth

Use the validated OpenCV ArUco configuration from `rov_vision_calib-main`:

- Dictionary: `DICT_4X4_50`.
- Marker ID: `20`.
- Marker size: `0.04 m`.
- Front camera resolution: `1920 x 1080`.
- Current calibration file: `rov_vision_calib-main/config/calib_underwater_20_50cm_1080p.yaml`.
- Recommended TRACK following distance: `0.40 m`.
- Best validated working range for the current 40 mm marker is roughly `0.30-0.50 m`; use the reports under `rov_vision_calib-main/data/aruco_validation/` as validation references.

The fused main pipeline should output both pose data and a ROV body-frame normalized wrench:

```text
image -> OpenCV ArUco -> PnP pose (u, v, x, y, z, yaw)
-> pose/image error -> Wrench6D -> RC_CHANNELS_OVERRIDE -> ROV
```

## 6-DOF Wrench Convention

Use the ROV body-frame normalized wrench:

- `Fx`: surge force, positive forward.
- `Fy`: sway force, positive right.
- `Fz`: heave force, positive down.
- `Mx`: roll moment, positive right-roll command.
- `My`: pitch moment, positive pitch-down command.
- `Mz`: yaw moment, positive right-yaw command.

All six values must be clamped to `[-1.0, 1.0]` before mapping to PWM or MAVLink commands.

## Current MAVLink Mapping

The main project enables all six wrench components through `RC_CHANNELS_OVERRIDE`:

- `Ch1 <- Fy`
- `Ch2 <- Fx`
- `Ch3 <- Fz`
- `Ch4 <- Mz`
- `Ch5 <- Mx`
- `Ch6 <- My`

Channels 5 and 6 require ArduSub parameter mapping or a custom mixer to actually act as roll/pitch moments. Code may send them, but hardware behavior must be verified before pool testing.

## Testing Rules

- Add tests before behavior changes when practical.
- Prefer pure logic tests for mapping, limits, perception conversion, and control laws so they can run without Pixhawk hardware.
- Run the relevant test command before claiming the change works.
- For real ROV tests, verify one axis at a time before enabling coupled control.
- For TRACK testing, use this order: marker detection and pose dry-run, Wrench6D dry-run, MAVLink/SITL or no-thruster check, single-axis pool tests, then low-gain coupled tracking.
