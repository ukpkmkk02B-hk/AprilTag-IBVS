import argparse
import csv
import json
import time
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Optional

try:
    from ardusub_test_env.ibvs_wrench_controller import (
        IBVSWrenchController,
        IBVSWrenchGains,
        TargetFeatures,
        compute_feature_error,
    )
    from ardusub_test_env.vision_apriltag import AprilTagCamera
    from ardusub_test_env.wrench import Wrench6D
except ImportError:
    from ibvs_wrench_controller import (
        IBVSWrenchController,
        IBVSWrenchGains,
        TargetFeatures,
        compute_feature_error,
    )
    from vision_apriltag import AprilTagCamera
    from wrench import Wrench6D


class TrackStatus(str, Enum):
    DETECTING = "DETECTING"
    TRACKING = "TRACKING"
    PREDICTING = "PREDICTING"
    RECOVERING = "RECOVERING"


@dataclass
class TrackRuntimeState:
    predict_timeout_s: float
    recover_timeout_s: float
    last_seen_s: Optional[float] = None
    status: TrackStatus = TrackStatus.DETECTING

    def update(self, visible: bool, now_s: float) -> TrackStatus:
        if visible:
            self.last_seen_s = now_s
            self.status = TrackStatus.TRACKING
            return self.status

        if self.last_seen_s is None:
            self.status = TrackStatus.DETECTING
            return self.status

        lost_duration = now_s - self.last_seen_s
        if lost_duration <= self.predict_timeout_s:
            self.status = TrackStatus.PREDICTING
        else:
            self.status = TrackStatus.RECOVERING
        return self.status


@dataclass(frozen=True)
class TrackConfig:
    camera_index: int
    tag_id: Optional[int]
    tag_family: str
    image_width: int
    image_height: int
    target: TargetFeatures
    gains: IBVSWrenchGains
    predict_timeout_s: float
    recover_timeout_s: float
    recover_yaw: float
    channel_span: int
    rate_hz: float
    log_path: Optional[str]


def load_config(path: str) -> TrackConfig:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    target_data = data["target"]
    gains_data = data.get("gains", {})
    lost_data = data.get("target_loss", {})
    mavlink_data = data.get("mavlink", {})

    return TrackConfig(
        camera_index=int(data.get("camera_index", 0)),
        tag_id=data.get("tag_id"),
        tag_family=data.get("tag_family", "tag36h11"),
        image_width=int(data["image_width"]),
        image_height=int(data["image_height"]),
        target=TargetFeatures(
            center_u=float(target_data["center_u"]),
            center_v=float(target_data["center_v"]),
            area_ratio=float(target_data["area_ratio"]),
            angle_rad=float(target_data.get("angle_rad", 0.0)),
        ),
        gains=IBVSWrenchGains(**gains_data),
        predict_timeout_s=float(lost_data.get("predict_timeout_s", 0.5)),
        recover_timeout_s=float(lost_data.get("recover_timeout_s", 2.0)),
        recover_yaw=float(lost_data.get("recover_yaw", 0.15)),
        channel_span=int(mavlink_data.get("channel_span", 400)),
        rate_hz=float(data.get("rate_hz", 10.0)),
        log_path=data.get("log_path"),
    )


def _open_log(path: Optional[str]):
    if not path:
        return None, None
    log_file = Path(path)
    log_file.parent.mkdir(parents=True, exist_ok=True)
    handle = log_file.open("w", newline="", encoding="utf-8")
    writer = csv.DictWriter(
        handle,
        fieldnames=[
            "timestamp", "status", "visible", "tag_id",
            "ex", "ey", "e_area", "e_angle",
            "fx", "fy", "fz", "mx", "my", "mz",
        ],
    )
    writer.writeheader()
    return handle, writer


def _write_log(writer, timestamp, status, measurement, error, wrench):
    if writer is None:
        return
    writer.writerow({
        "timestamp": f"{timestamp:.3f}",
        "status": status.value,
        "visible": bool(measurement),
        "tag_id": measurement.tag_id if measurement else "",
        "ex": f"{error.ex:.6f}",
        "ey": f"{error.ey:.6f}",
        "e_area": f"{error.e_area:.6f}",
        "e_angle": f"{error.e_angle:.6f}",
        "fx": f"{wrench.fx:.6f}",
        "fy": f"{wrench.fy:.6f}",
        "fz": f"{wrench.fz:.6f}",
        "mx": f"{wrench.mx:.6f}",
        "my": f"{wrench.my:.6f}",
        "mz": f"{wrench.mz:.6f}",
    })


def _load_vehicle(connection_string: str):
    try:
        from .test_runner import ArduSubTestRunner
    except ImportError:
        from test_runner import ArduSubTestRunner
    return ArduSubTestRunner(connection_string)


def run_track_loop(config: TrackConfig, connection_string: Optional[str],
                   enable_output: bool, max_frames: Optional[int] = None):
    if enable_output and not connection_string:
        raise ValueError("--enable-output requires --connect")

    camera = AprilTagCamera(config.camera_index, config.tag_family)
    controller = IBVSWrenchController(config.gains)
    state = TrackRuntimeState(config.predict_timeout_s, config.recover_timeout_s)
    vehicle = _load_vehicle(connection_string) if enable_output else None
    log_handle, log_writer = _open_log(config.log_path)

    frame_count = 0
    last_time = time.monotonic()
    interval = 1.0 / config.rate_hz if config.rate_hz > 0 else 0.0

    try:
        while max_frames is None or frame_count < max_frames:
            loop_start = time.monotonic()
            _frame, measurement = camera.read(target_tag_id=config.tag_id)
            now_s = time.monotonic()
            dt = max(now_s - last_time, 1e-3)
            last_time = now_s
            status = state.update(visible=measurement is not None, now_s=now_s)

            if measurement is not None:
                error = compute_feature_error(
                    measurement,
                    config.target,
                    config.image_width,
                    config.image_height,
                )
                wrench = controller.update(error, dt=dt)
            else:
                error = controller.previous_error.as_lost() if controller.previous_error else None
                if error is None:
                    error = _lost_error()
                wrench = controller.update(error, dt=dt)
                if status == TrackStatus.RECOVERING:
                    wrench = Wrench6D(mz=config.recover_yaw)
                    controller.previous_wrench = wrench

            if enable_output:
                vehicle.send_wrench6d(wrench, channel_span=config.channel_span)

            print(
                f"[{status.value}] Wrench6D("
                f"fx={wrench.fx:.3f}, fy={wrench.fy:.3f}, fz={wrench.fz:.3f}, "
                f"mx={wrench.mx:.3f}, my={wrench.my:.3f}, mz={wrench.mz:.3f})"
            )
            _write_log(log_writer, time.time(), status, measurement, error, wrench)

            frame_count += 1
            elapsed = time.monotonic() - loop_start
            if interval > elapsed:
                time.sleep(interval - elapsed)
    finally:
        if vehicle is not None:
            vehicle.send_neutral_wrench6d(channel_span=config.channel_span)
            vehicle.close()
        camera.release()
        if log_handle is not None:
            log_handle.close()


def _lost_error():
    try:
        from ardusub_test_env.ibvs_wrench_controller import FeatureError
    except ImportError:
        from ibvs_wrench_controller import FeatureError
    return FeatureError(0.0, 0.0, 0.0, 0.0, visible=False)


def parse_args():
    parser = argparse.ArgumentParser(description="AprilTag IBVS-inspired Wrench6D TRACK runner")
    parser.add_argument("--config", default="config/track_config.json")
    parser.add_argument("--connect", default=None)
    parser.add_argument("--enable-output", action="store_true")
    parser.add_argument("--max-frames", type=int, default=None)
    return parser.parse_args()


def main():
    args = parse_args()
    config = load_config(args.config)
    run_track_loop(
        config=config,
        connection_string=args.connect,
        enable_output=args.enable_output,
        max_frames=args.max_frames,
    )


if __name__ == "__main__":
    main()
