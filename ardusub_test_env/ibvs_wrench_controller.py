import math
from dataclasses import dataclass
from typing import Optional

try:
    from ardusub_test_env.vision_apriltag import TagMeasurement
    from ardusub_test_env.wrench import Wrench6D, clamp_wrench
except ImportError:
    from vision_apriltag import TagMeasurement
    from wrench import Wrench6D, clamp_wrench


@dataclass(frozen=True)
class TargetFeatures:
    center_u: float
    center_v: float
    area_ratio: float
    angle_rad: float = 0.0


@dataclass(frozen=True)
class FeatureError:
    ex: float
    ey: float
    e_area: float
    e_angle: float
    visible: bool = True

    def as_lost(self) -> "FeatureError":
        return FeatureError(
            ex=self.ex,
            ey=self.ey,
            e_area=self.e_area,
            e_angle=self.e_angle,
            visible=False,
        )


@dataclass(frozen=True)
class IBVSWrenchGains:
    fx_kp: float = 0.2
    fy_kp: float = 0.1
    fz_kp: float = 0.2
    mx_kp: float = 0.1
    my_kp: float = 0.1
    mz_kp: float = 0.4
    fx_kd: float = 0.0
    fy_kd: float = 0.0
    fz_kd: float = 0.0
    mx_kd: float = 0.0
    my_kd: float = 0.0
    mz_kd: float = 0.0
    lost_decay: float = 0.8


def compute_feature_error(measurement: TagMeasurement,
                          target: TargetFeatures,
                          image_width: int,
                          image_height: int) -> FeatureError:
    half_width = image_width * 0.5
    half_height = image_height * 0.5
    ex = (measurement.center_u - target.center_u) / half_width
    ey = (measurement.center_v - target.center_v) / half_height

    image_area = float(image_width * image_height)
    current_area_ratio = measurement.area_px / image_area if image_area > 0 else 0.0
    if current_area_ratio > 0.0 and target.area_ratio > 0.0:
        e_area = math.log(target.area_ratio / current_area_ratio)
    else:
        e_area = 0.0

    return FeatureError(
        ex=ex,
        ey=ey,
        e_area=e_area,
        e_angle=measurement.angle_rad - target.angle_rad,
        visible=True,
    )


class IBVSWrenchController:
    """
    PID-style image-error controller that outputs normalized Wrench6D.

    This is IBVS-inspired effort control: it closes the loop on image features
    and outputs normalized force/moment intent instead of velocity commands.
    """

    def __init__(self, gains: Optional[IBVSWrenchGains] = None):
        self.gains = gains or IBVSWrenchGains()
        self.previous_error: Optional[FeatureError] = None
        self.previous_wrench = Wrench6D()

    def update(self, error: FeatureError, dt: float) -> Wrench6D:
        if not error.visible:
            self.previous_wrench = clamp_wrench(
                self.previous_wrench.scaled(self.gains.lost_decay)
            )
            return self.previous_wrench

        derivative = self._derivative(error, dt)
        wrench = Wrench6D(
            fx=self.gains.fx_kp * error.e_area + self.gains.fx_kd * derivative.e_area,
            fy=self.gains.fy_kp * error.ex + self.gains.fy_kd * derivative.ex,
            fz=self.gains.fz_kp * error.ey + self.gains.fz_kd * derivative.ey,
            mx=self.gains.mx_kp * error.e_angle + self.gains.mx_kd * derivative.e_angle,
            my=self.gains.my_kp * error.ey + self.gains.my_kd * derivative.ey,
            mz=self.gains.mz_kp * error.ex + self.gains.mz_kd * derivative.ex,
        )
        self.previous_error = error
        self.previous_wrench = clamp_wrench(wrench)
        return self.previous_wrench

    def reset(self):
        self.previous_error = None
        self.previous_wrench = Wrench6D()

    def _derivative(self, error: FeatureError, dt: float) -> FeatureError:
        if self.previous_error is None or dt <= 0.0:
            return FeatureError(0.0, 0.0, 0.0, 0.0)

        return FeatureError(
            ex=(error.ex - self.previous_error.ex) / dt,
            ey=(error.ey - self.previous_error.ey) / dt,
            e_area=(error.e_area - self.previous_error.e_area) / dt,
            e_angle=(error.e_angle - self.previous_error.e_angle) / dt,
        )
