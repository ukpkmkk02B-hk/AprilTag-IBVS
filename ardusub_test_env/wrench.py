from dataclasses import dataclass


@dataclass(frozen=True)
class Wrench6D:
    """
    Normalized ROV body-frame generalized force/moment command.

    Convention:
    - fx: surge force, positive forward
    - fy: sway force, positive right
    - fz: heave force, positive down
    - mx: roll moment, positive right-roll command
    - my: pitch moment, positive pitch-down command
    - mz: yaw moment, positive right-yaw command

    Values are normalized to [-1.0, 1.0] before mapping to RC PWM.
    """

    fx: float = 0.0
    fy: float = 0.0
    fz: float = 0.0
    mx: float = 0.0
    my: float = 0.0
    mz: float = 0.0

    def scaled(self, factor: float) -> "Wrench6D":
        return Wrench6D(
            fx=self.fx * factor,
            fy=self.fy * factor,
            fz=self.fz * factor,
            mx=self.mx * factor,
            my=self.my * factor,
            mz=self.mz * factor,
        )


def clamp_normalized(value: float) -> float:
    """Clamp a normalized force/moment command to [-1.0, 1.0]."""
    return max(-1.0, min(1.0, float(value)))


def clamp_wrench(wrench: Wrench6D) -> Wrench6D:
    return Wrench6D(
        fx=clamp_normalized(wrench.fx),
        fy=clamp_normalized(wrench.fy),
        fz=clamp_normalized(wrench.fz),
        mx=clamp_normalized(wrench.mx),
        my=clamp_normalized(wrench.my),
        mz=clamp_normalized(wrench.mz),
    )


def normalized_to_pwm(value: float, center_pwm: int = 1500,
                      channel_span: int = 400) -> int:
    """
    Convert a normalized command in [-1, 1] to PWM.

    With the default span, -1 -> 1100, 0 -> 1500, 1 -> 1900.
    """
    return int(round(center_pwm + clamp_normalized(value) * channel_span))


def wrench6d_to_rc_channels(wrench: Wrench6D, channel_span: int = 400):
    """
    Map a normalized 6-DOF wrench to RC_CHANNELS_OVERRIDE channels 1-8.

    Default mapping:
    - Ch1: fy / sway, positive right
    - Ch2: fx / surge, positive forward
    - Ch3: fz / heave, positive down
    - Ch4: mz / yaw, positive right yaw
    - Ch5: mx / roll, positive right roll
    - Ch6: my / pitch, positive pitch down
    - Ch7-Ch8: not overridden
    """
    return (
        normalized_to_pwm(wrench.fy, channel_span=channel_span),
        normalized_to_pwm(wrench.fx, channel_span=channel_span),
        normalized_to_pwm(wrench.fz, channel_span=channel_span),
        normalized_to_pwm(wrench.mz, channel_span=channel_span),
        normalized_to_pwm(wrench.mx, channel_span=channel_span),
        normalized_to_pwm(wrench.my, channel_span=channel_span),
        0,
        0,
    )
