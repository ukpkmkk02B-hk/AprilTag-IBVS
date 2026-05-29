#!/usr/bin/env python3
"""
ArduSub MAVLink 测试工具 — MANUAL 模式全轴开环推力验证

流程 (全部在 MANUAL 模式，不经混控矩阵，PWM 直出):
  1. MANUAL 模式 + Arm → ROV 漂浮静止
  2. 用户按 Enter → Z 轴下潜（开环垂直推力）
  3. 用户按 Enter → X 轴前进（开环水平推力）
  4. 用户按 Enter → Y 轴横移（开环横向推力）
  5. 用户按 Enter → R 轴偏航（开环转向推力）
  6. Disarm

目标: 验证 6-DOF 自研 ROV 每个轴的推进器方向是否与预期一致。
      不验证闭环控制，只验证 PWM 直出到电机的方向。

针对 ArduSub 4.5.7:
- GCS_Mavlink.cpp: MANUAL_CONTROL → set_rc_channel_override
- joystick.cpp:     Set joystick inputs from MAVLink or RC
- MANUAL 模式:     所有轴开环 PPM 直通推进器，不经过位置/姿态控制器

全程保活 MANUAL_CONTROL 流，防止 failsafe 自动上锁。
"""

import sys
import time
import signal
import threading
from dataclasses import dataclass
from pymavlink import mavutil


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


def clamp_normalized(value: float) -> float:
    """Clamp a normalized force/moment command to [-1.0, 1.0]."""
    return max(-1.0, min(1.0, float(value)))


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

    Ch5/Ch6 require the ArduSub RC parameter mapping or custom mixer to
    actually interpret them as roll/pitch moments.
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


class ArduSubTestRunner:
    """
    连接 Pixhawk 并持续收集遥测数据，提供模式切换/解锁/手动控制发送接口。
    """

    # ------------------------------------------------------------------
    # ArduSub 4.5.7 模式编码 (ardusub/defines.h - control_mode_t)
    # ------------------------------------------------------------------
    MODE_MAP = {
        0:  "STABILIZE",
        1:  "ACRO",
        2:  "ALT_HOLD",
        3:  "AUTO",
        4:  "GUIDED",
        7:  "CIRCLE",
        9:  "SURFACE",
        16: "POSHOLD",
        19: "MANUAL",
    }

    def __init__(self, connection_string: str):
        """
        初始化 MAVLink 连接并启动遥测线程。

        Args:
            connection_string: pymavlink 连接串，如 '/dev/ttl_pixhawk,115200'
        """
        print(f"[-] Connecting to {connection_string}...")
        self.mav = mavutil.mavlink_connection(connection_string)
        self.mav.wait_heartbeat()
        print(
            f"[+] Heartbeat received. "
            f"System ID: {self.mav.target_system}, "
            f"Component ID: {self.mav.target_component}"
        )

        # --- 遥测缓存 ---
        self.telemetry = {
            "mode":          "UNKNOWN",
            "armed":         False,
            "depth":         0.0,       # GLOBAL_POSITION_INT.relative_alt (mm→m, 解锁后归零)
            "heading":       0.0,       # VFR_HUD.heading
            "roll_rate":     0.0,       # ATTITUDE.rollspeed (rad/s)
            "pitch_rate":    0.0,       # ATTITUDE.pitchspeed (rad/s)
            "yaw_rate":      0.0,       # ATTITUDE.yawspeed (rad/s)
            "pressure_pa":   0.0,       # SCALED_PRESSURE2.press_abs (hPa)
            "pwm_servo_raw": [0] * 8,   # Servo 1-8 输出 PWM (µs)
            "rc_chan_raw":   [0] * 16,  # 物理 RC 接收机原始值
        }

        # --- 后台持续发送 MANUAL_CONTROL 的流线程 ---
        self._stream_stop_event = threading.Event()
        self._stream_thread = None
        self._stream_params = (0, 0, 500, 0)  # 当前流参数 (x, y, z, r)

        self._run_monitor = True
        self._monitor_thread = threading.Thread(
            target=self._telemetry_monitor_loop, daemon=True
        )
        self._monitor_thread.start()

    # ==================================================================
    # 遥测监控线程
    # ==================================================================

    def _telemetry_monitor_loop(self):
        """后台线程：持续监听关键 MAVLink 消息"""
        _WATCHED = {
            "HEARTBEAT", "VFR_HUD", "GLOBAL_POSITION_INT",
            "SERVO_OUTPUT_RAW", "RC_CHANNELS",
            "ATTITUDE", "SCALED_PRESSURE2",
        }

        while self._run_monitor:
            msg = self.mav.recv_match(blocking=True, timeout=0.1)
            if not msg:
                continue

            msg_type = msg.get_type()
            if msg_type not in _WATCHED:
                continue

            if msg_type == "HEARTBEAT":
                self.telemetry["armed"] = (
                    (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
                )
                self.telemetry["mode"] = self._custom_mode_to_name(msg.custom_mode)

            elif msg_type == "VFR_HUD":
                if self.telemetry["depth"] == 0.0:
                    self.telemetry["depth"] = -msg.alt
                self.telemetry["heading"] = msg.heading

            elif msg_type == "GLOBAL_POSITION_INT":
                # ArduSub 4.5.7: relative_alt mm，解锁时归零，向下为负
                self.telemetry["depth"] = -msg.relative_alt / 1000.0

            elif msg_type == "ATTITUDE":
                self.telemetry["roll_rate"] = msg.rollspeed
                self.telemetry["pitch_rate"] = msg.pitchspeed
                self.telemetry["yaw_rate"] = msg.yawspeed

            elif msg_type == "SCALED_PRESSURE2":
                # 原始压力 (hPa)，用于判断深度控制器是否在修正
                self.telemetry["pressure_pa"] = msg.press_abs

            elif msg_type == "SERVO_OUTPUT_RAW":
                servos = [
                    "servo1_raw", "servo2_raw", "servo3_raw", "servo4_raw",
                    "servo5_raw", "servo6_raw", "servo7_raw", "servo8_raw",
                ]
                for i, name in enumerate(servos):
                    pwm = getattr(msg, name, 0)
                    self.telemetry["pwm_servo_raw"][i] = 0 if pwm == 65535 else pwm

            elif msg_type == "RC_CHANNELS":
                for i in range(min(16, msg.chancount)):
                    self.telemetry["rc_chan_raw"][i] = getattr(msg, f"chan{i + 1}_raw", 0)

    @staticmethod
    def _custom_mode_to_name(custom_mode: int) -> str:
        return ArduSubTestRunner.MODE_MAP.get(custom_mode, f"UNKNOWN({custom_mode})")

    # ==================================================================
    # 控制接口
    # ==================================================================

    def set_mode(self, mode_name: str, timeout: float = 5.0):
        """切换飞行模式并等待确认。"""
        print(f"[-] Setting mode to {mode_name}...")
        self.mav.set_mode(mode_name)

        start = time.time()
        while time.time() - start < timeout:
            if self.telemetry["mode"] == mode_name:
                print(f"[+] Mode confirmed: {mode_name}")
                return
            time.sleep(0.1)
        print(f"[!] Warning: Mode switch timed out. Current mode: {self.telemetry['mode']}")

    def arm_vehicle(self):
        """发送解锁指令。"""
        if self.telemetry["armed"]:
            print("[+] Already armed.")
            return
        print("[-] Sending arm command...")
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,  # confirmation
            1,  # param1: 1 = arm
            0, 0, 0, 0, 0, 0,
        )

    def disarm_vehicle(self):
        """发送上锁指令"""
        print("[-] Sending disarm command...")
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,  # confirmation
            0,  # param1: 0 = disarm
            0, 0, 0, 0, 0, 0,
        )

    def send_manual_control(self, x: int = 0, y: int = 0, z: int = 500,
                            r: int = 0, buttons: int = 0):
        """
        发送 MANUAL_CONTROL (#69) 消息。

        ArduSub 4.5.7 映射 (joystick.cpp):
        - x → 前进/后退推力  (-1000 后退, +1000 前进)
        - y → 横向推力       (-1000 左,   +1000 右)
        - z → 深度/爬升      (0-1000, 500=中性, >500 下潜, <500 上升)
        - r → 偏航           (-1000 左偏航, +1000 右偏航)

        ⚠️  MANUAL 模式下 ArduSub 忽略了 Z 轴！X/Y/R 正常。
            垂直推力需改用 send_rc_channels_override() 发通道 3。
        """
        self.mav.mav.manual_control_send(
            self.mav.target_system,
            x, y, z, r, buttons,
        )

    def send_rc_channels_override(self, chan1: int = 0, chan2: int = 0,
                                   chan3: int = 0, chan4: int = 0,
                                   chan5: int = 0, chan6: int = 0,
                                   chan7: int = 0, chan8: int = 0):
        """
        发送 RC_CHANNELS_OVERRIDE (#70)，直接覆盖 RC 输入通道。

        ArduSub RC 通道映射（默认，取决于 RCx_OPTION 参数）:
        - Ch1: X 横向   (PWM 1100~1900, 1500=中性)
        - Ch2: Y 前后   (PWM 1100~1900, 1500=中性)
        - Ch3: Z 垂直   (PWM 1100~1900, 1500=中性, >1500 下潜)
        - Ch4: R 偏航   (PWM 1100~1900, 1500=中性)
        - Ch5: Mx 横滚力矩 (需确认 RC 参数/混控是否支持)
        - Ch6: My 俯仰力矩 (需确认 RC 参数/混控是否支持)
        - Ch7-Ch8: 预留

        与 MANUAL_CONTROL 不同，RC_CHANNELS_OVERRIDE 直接写入
        RC_Channels 层，绕过 joystick.cpp 的 MANUAL 模式 Z 轴过滤。

        Args:
            chan1~chan8: PWM μs 值 (0=不覆盖, 1000~2000 范围)
        """
        self.mav.mav.rc_channels_override_send(
            self.mav.target_system,
            self.mav.target_component,
            chan1, chan2, chan3, chan4, chan5, chan6, chan7, chan8,
        )

    def send_wrench6d(self, wrench: Wrench6D, channel_span: int = 400):
        """
        Send a normalized 6-DOF generalized force/moment command.

        This uses RC_CHANNELS_OVERRIDE for all executable axes instead of
        MANUAL_CONTROL, because MANUAL mode ignores MANUAL_CONTROL.z.
        See wrench6d_to_rc_channels() for the channel convention.
        """
        channels = wrench6d_to_rc_channels(wrench, channel_span=channel_span)
        self.send_rc_channels_override(*channels)
        return channels

    def send_wrench6d_values(self, fx: float = 0.0, fy: float = 0.0,
                              fz: float = 0.0, mx: float = 0.0,
                              my: float = 0.0, mz: float = 0.0,
                              channel_span: int = 400):
        """Convenience wrapper for send_wrench6d()."""
        return self.send_wrench6d(
            Wrench6D(fx=fx, fy=fy, fz=fz, mx=mx, my=my, mz=mz),
            channel_span=channel_span,
        )

    def send_neutral_wrench6d(self, channel_span: int = 400):
        """Send neutral 6-DOF RC overrides on channels 1-6."""
        return self.send_wrench6d(Wrench6D(), channel_span=channel_span)

    # ==================================================================
    # 后台持续发送 MANUAL_CONTROL（防 failsafe 自动上锁）
    # ==================================================================

    def start_manual_control_stream(self, x: int = 0, y: int = 0, z: int = 500,
                                     r: int = 0, rate_hz: float = 20.0):
        """启动后台线程，以 rate_hz 频率持续发送 MANUAL_CONTROL。"""
        if self._stream_thread and self._stream_thread.is_alive():
            print("[!] Stream already running. Stopping first...")
            self.stop_manual_control_stream()

        self._stream_params = (x, y, z, r)
        self._stream_stop_event.clear()
        self._stream_thread = threading.Thread(
            target=self._manual_control_stream_loop,
            args=(x, y, z, r, 1.0 / rate_hz),
            daemon=True,
        )
        self._stream_thread.start()
        print(f"[+] MANUAL_CONTROL stream started (x={x}, y={y}, z={z}, r={r}, {rate_hz} Hz)")

    def stop_manual_control_stream(self):
        """停止后台 MANUAL_CONTROL 流线程。"""
        if not self._stream_thread or not self._stream_thread.is_alive():
            return
        self._stream_stop_event.set()
        self._stream_thread.join(timeout=3)
        print("[+] MANUAL_CONTROL stream stopped.")

    def _manual_control_stream_loop(self, x: int, y: int, z: int, r: int, interval: float):
        """后台线程：持续发送 MANUAL_CONTROL 直到 stop_event 被设置。"""
        while not self._stream_stop_event.is_set():
            self.send_manual_control(x=x, y=y, z=z, r=r)
            time.sleep(interval)

    def start_wrench6d_stream(self, wrench: Wrench6D = None,
                              rate_hz: float = 20.0,
                              channel_span: int = 400):
        """Start a failsafe keepalive stream for 6-DOF wrench commands."""
        if self._stream_thread and self._stream_thread.is_alive():
            print("[!] Stream already running. Stopping first...")
            self.stop_manual_control_stream()

        if wrench is None:
            wrench = Wrench6D()

        self._stream_params = wrench
        self._stream_stop_event.clear()
        self._stream_thread = threading.Thread(
            target=self._wrench6d_stream_loop,
            args=(wrench, 1.0 / rate_hz, channel_span),
            daemon=True,
        )
        self._stream_thread.start()
        print(f"[+] Wrench6D stream started ({wrench}, {rate_hz} Hz)")

    def _wrench6d_stream_loop(self, wrench: Wrench6D, interval: float,
                              channel_span: int):
        """Background thread: keep sending Wrench6D until stop_event is set."""
        while not self._stream_stop_event.is_set():
            self.send_wrench6d(wrench, channel_span=channel_span)
            time.sleep(interval)

    # ==================================================================
    # 显示
    # ==================================================================

    def print_current_status(self):
        """打印当前遥测快照"""
        tel = self.telemetry
        armed_str = "\033[1;32mARMED\033[0m" if tel["armed"] else "\033[1;31mDISARMED\033[0m"
        pwm_str = " ".join(
            f"{i + 1}:{tel['pwm_servo_raw'][i]}" for i in range(8)
        )
        print("-" * 60)
        print(f"[STATUS] Mode: {tel['mode']}, State: {armed_str}")
        print(f"[TELE] Depth: {tel['depth']:.2f} m, Heading: {tel['heading']:.1f}°, "
              f"Press: {tel['pressure_pa']:.1f} hPa")
        print(f"[ATT]  RollRate: {tel['roll_rate']:.3f}, PitchRate: {tel['pitch_rate']:.3f}, "
              f"YawRate: {tel['yaw_rate']:.3f} rad/s")
        print(f"[RC IN (Physical Rx)] Ch1-8: {tel['rc_chan_raw'][:8]}")
        print(f"[MOTOR PWM OUT] {pwm_str}")

    def close(self):
        """关闭连接和遥测线程"""
        print("[-] Closing connection...")
        self._run_monitor = False
        self._monitor_thread.join(timeout=2)
        self.mav.close()


# ======================================================================
# 交互式测试主流程 — 全 MANUAL 模式
# ======================================================================

# ── 测试参数配置（按需修改） ──
TEST_PARAMS = {
    "z_descend": 700,        # Z 轴下潜 (500=中性, >500 下潜, PWM=1660µs)
                             #   500=浮力补偿←刚好悬停; 700=悬停+200推力
    "z_ascend":  400,        # Z 轴上升 (<500 上升)
    "x_forward": 500,        # X 轴前进 (0=中性, >0 前进)
    "y_left":    -500,       # Y 轴左移 (<0 左)
    "y_right":   500,        # Y 轴右移 (>0 右)
    "r_left":    -500,       # R 轴左偏航 (<0)
    "r_right":   500,        # R 轴右偏航 (>0)
    "duration":  3,          # 每轴测试持续时间 (秒)
    "print_interval": 0.3,   # 状态打印间隔 (秒)
    "stream_rate_hz": 20,    # MANUAL_CONTROL 保活流频率
}


def _run_single_axis_test(runner, axis_name, axis_key, value, duration, print_interval, **extra_kwargs):
    """
    运行单轴开环推力测试。

    Z 轴特殊处理:
      ArduSub 4.5.7 在 MANUAL 模式下忽略 MANUAL_CONTROL 的 Z 轴
      (joystick.cpp 只处理 x/y/r，跳过 z)。
      改用 RC_CHANNELS_OVERRIDE 直接覆盖通道 3（油门/垂直推力）。

    X/Y/R 轴:
      用 MANUAL_CONTROL (#69)，开环 PPM 直通推进器。

    Args:
        runner: ArduSubTestRunner 实例
        axis_name: 轴名称 (如 "Z descend")
        axis_key:  轴参数字典键 (如 "z", "x", "y", "r")
        value:     推力值
        duration:  持续时间 (秒)
        print_interval: 打印间隔
        extra_kwargs: 额外轴参数
    """
    print()
    print("=" * 60)
    if axis_key == "z":
        # Z 轴: MANUAL_CONTROL 值 → PWM μs
        # 500 → 1500 μs (中性),  580 → 1564 μs (下潜),  400 → 1420 μs (上升)
        # 转换公式: pwm = 1500 + (z_value - 500) * 0.8
        pwm_z = int(1500 + (value - 500) * 0.8)
        print(f"[Test] {axis_name} — RC_CHANNELS_OVERRIDE Ch3 (PWM)")
        print(f"  MANUAL_CONTROL z={value} → PWM Ch3={pwm_z} μs")
        print(f"  (MANUAL mode ignores MANUAL_CONTROL.z, using override)")
    else:
        print(f"[Test] {axis_name} — MANUAL_CONTROL (open-loop PWM)")
        print(f"  Command: {axis_key}={value}")
    print(f"  Duration: {duration}s  |  Interval: {print_interval}s")
    print("=" * 60)

    # 停止保活流，主线程接管
    runner.stop_manual_control_stream()

    start = time.time()
    while time.time() - start < duration:
        if axis_key == "z":
            # 垂直推力: RC_CHANNELS_OVERRIDE Ch3
            # 其他通道保持中性 (水平推进器不动)
            runner.send_rc_channels_override(
                chan3=pwm_z,
                # 其他通道不覆盖 (0 = 不覆盖，由 MANUAL_CONTROL 控制)
            )
        else:
            # 水平推力: MANUAL_CONTROL
            mc_params = {"x": 0, "y": 0, "z": 500, "r": 0}
            mc_params[axis_key] = value
            mc_params.update(extra_kwargs)
            runner.send_manual_control(**mc_params)

        runner.print_current_status()
        time.sleep(print_interval)

    # 回到中性
    print(f"[-] Returning {axis_key} to neutral...")
    if axis_key == "z":
        runner.send_rc_channels_override(chan3=1500)  # 中性 PWM
    else:
        runner.send_manual_control(x=0, y=0, z=500, r=0)
    time.sleep(0.5)
    runner.print_current_status()

    # 恢复保活流（MANUAL_CONTROL 流继续防止 failsafe）
    runner.start_manual_control_stream(x=0, y=0, z=500, r=0, rate_hz=TEST_PARAMS["stream_rate_hz"])


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 test_runner.py <connection_string>")
        print("Examples:")
        print("  Pixhawk serial:  /dev/ttl_pixhawk,115200")
        print("  Pixhawk USB:     /dev/ttyACM0,115200")
        print("  SITL UDP:        udpin:localhost:14550")
        return

    connection_string = sys.argv[1]
    runner = None

    # ── Ctrl+C 安全上锁 ──
    def _sighandler(sig, frame):
        print("\n[!] Ctrl+C caught. Attempting emergency disarm...")
        if runner and runner.telemetry.get("armed"):
            try:
                runner.disarm_vehicle()
                print("[!] Disarm command sent.")
            except Exception as e:
                print(f"[!] Disarm failed: {e}")
        sys.exit(0)

    signal.signal(signal.SIGINT, _sighandler)

    tp = TEST_PARAMS

    # ── 主流程 ──
    try:
        runner = ArduSubTestRunner(connection_string)

        print()
        print("╔══════════════════════════════════════════════════════════╗")
        print("║  ArduSub MANUAL Mode — Open-Loop Thrust Verification    ║")
        print("║  Flow: MANUAL → ARM → Z → X → Y → R → Disarm          ║")
        print("║  All axes are open-loop PWM, no closed-loop control.   ║")
        print("╚══════════════════════════════════════════════════════════╝")

        # =============================================================
        # Test 1: 初始状态
        # =============================================================
        input("\n[Test 1] Press Enter to print current status...")
        time.sleep(0.5)
        runner.print_current_status()

        # =============================================================
        # Test 2: MANUAL 模式 + 解锁
        # =============================================================
        input("\n[Test 2] Press Enter to switch to MANUAL mode and ARM...")
        runner.set_mode("MANUAL", timeout=5)

        # 先启动 MANUAL_CONTROL 保活流（防止 pre-arm failsafe）
        runner.start_manual_control_stream(
            x=0, y=0, z=500, r=0, rate_hz=tp["stream_rate_hz"]
        )
        time.sleep(0.8)

        runner.arm_vehicle()
        time.sleep(2)
        if not runner.telemetry["armed"]:
            print("[!] Vehicle failed to arm. Check failsafe / pre-arm checks.")
            return

        print("[+] Vehicle ARMED in MANUAL mode — thrusters should stay still.")
        print("    All motor PWM outputs should be ~1500 (neutral).")
        time.sleep(1.5)
        runner.print_current_status()

        # ⚠️ ARMED 检查
        if not runner.telemetry["armed"]:
            print("[!] Vehicle DISARMED after arm. Check failsafe.")
            return

        # =============================================================
        # Test 3: Z 轴下潜（开环垂直推力）
        # =============================================================
        input("\n[Test 3] Press Enter to test Z-axis DESCEND...")
        _run_single_axis_test(
            runner,
            axis_name="Z DESCEND (open-loop)",
            axis_key="z",
            value=tp["z_descend"],
            duration=tp["duration"],
            print_interval=tp["print_interval"],
        )

        if not runner.telemetry["armed"]:
            print("[!] Vehicle DISARMED during Test 3.")
            return

        # =============================================================
        # Test 4: X 轴前进
        # =============================================================
        input("\n[Test 4] Press Enter to test X-axis FORWARD...")
        _run_single_axis_test(
            runner,
            axis_name="X FORWARD (open-loop)",
            axis_key="x",
            value=tp["x_forward"],
            duration=tp["duration"],
            print_interval=tp["print_interval"],
        )

        if not runner.telemetry["armed"]:
            print("[!] Vehicle DISARMED during Test 4.")
            return

        # =============================================================
        # Test 5: Y 轴左移 → 右移
        # =============================================================
        input("\n[Test 5] Press Enter to test Y-axis LEFT...")
        _run_single_axis_test(
            runner,
            axis_name="Y LEFT (open-loop)",
            axis_key="y",
            value=tp["y_left"],
            duration=tp["duration"],
            print_interval=tp["print_interval"],
        )

        if not runner.telemetry["armed"]:
            print("[!] Vehicle DISARMED during Test 5 (left).")
            return

        input("\n[Test 5b] Press Enter to test Y-axis RIGHT...")
        _run_single_axis_test(
            runner,
            axis_name="Y RIGHT (open-loop)",
            axis_key="y",
            value=tp["y_right"],
            duration=tp["duration"],
            print_interval=tp["print_interval"],
        )

        if not runner.telemetry["armed"]:
            print("[!] Vehicle DISARMED during Test 5b (right).")
            return

        # =============================================================
        # Test 6: R 轴偏航
        # =============================================================
        input("\n[Test 6] Press Enter to test R-axis YAW LEFT...")
        _run_single_axis_test(
            runner,
            axis_name="R YAW LEFT (open-loop)",
            axis_key="r",
            value=tp["r_left"],
            duration=tp["duration"],
            print_interval=tp["print_interval"],
        )

        if not runner.telemetry["armed"]:
            print("[!] Vehicle DISARMED during Test 6 (left).")
            return

        input("\n[Test 6b] Press Enter to test R-axis YAW RIGHT...")
        _run_single_axis_test(
            runner,
            axis_name="R YAW RIGHT (open-loop)",
            axis_key="r",
            value=tp["r_right"],
            duration=tp["duration"],
            print_interval=tp["print_interval"],
        )

        if not runner.telemetry["armed"]:
            print("[!] Vehicle DISARMED during Test 6b (right).")
            return

        # =============================================================
        # Test 7: 上锁
        # =============================================================
        input("\n[Test 7] Press Enter to disarm and exit...")
        runner.stop_manual_control_stream()
        runner.disarm_vehicle()
        time.sleep(2)
        runner.print_current_status()

    except Exception as e:
        print(f"\n[!] Error during test: {e}")
        import traceback
        traceback.print_exc()

    finally:
        if runner:
            runner.stop_manual_control_stream()
            runner.close()
        print("\n[!] Test runner finished.")


if __name__ == "__main__":
    main()
