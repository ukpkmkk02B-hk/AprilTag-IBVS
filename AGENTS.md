# AGENTS.md

## Project Rules

- Read `skill.md` before generating code.
- Read `ardusub_test_env/README.md` and `ardusub_test_env/test_runner.py` before changing ROV control behavior.
- Treat `ardusub_test_env/test_runner.py` as the current ArduSub MAVLink control interface and open-loop thrust verification script.
- Keep changes small and directly tied to the requested TRACK / IBVS-inspired force-control work.
- Do not delete existing test flow unless explicitly requested.
- Do not send real thruster commands from new code by default. Real output must require an explicit operator action or command-line flag.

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

The first version enables all six wrench components through `RC_CHANNELS_OVERRIDE`:

- `Ch1 <- Fy`
- `Ch2 <- Fx`
- `Ch3 <- Fz`
- `Ch4 <- Mz`
- `Ch5 <- Mx`
- `Ch6 <- My`

Channels 5 and 6 require ArduSub parameter mapping or a custom mixer to actually act as roll/pitch moments. Code may send them, but hardware behavior must be verified before pool testing.

## Testing Rules

- Add tests before behavior changes when practical.
- Prefer pure logic tests for mapping, limits, and control laws so they can run without Pixhawk hardware.
- Run the relevant test command before claiming the change works.
- For real ROV tests, verify one axis at a time before enabling coupled control.
