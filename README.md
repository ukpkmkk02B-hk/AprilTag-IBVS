# ROV ArUco TRACK 控制项目说明

本项目用于水下机器人竞赛中的 ROV 视觉跟随任务。ROV 通过前视相机识别仿生鱼上的 ArUco 标记，输出目标相对位姿数据，并在显式启用时通过 MAVLink RC 覆盖控制 ROV 跟随移动。

当前主线是：

```text
image -> OpenCV ArUco -> PnP pose (u, v, x, y, z, yaw)
-> pose/image error -> Wrench6D(Fx, Fy, Fz, Mx, My, Mz)
-> RC_CHANNELS_OVERRIDE -> ROV
```

真实推进器输出默认关闭。任何新控制入口都必须先支持 dry-run，真实 RC 输出必须由操作员显式加命令行开关启用。

## 目录说明

- `ardusub_test_env/`：主运行项目。包含 ArduSub MAVLink/RC 接口、`Wrench6D` 映射、TRACK runner、控制律和无硬件单元测试。
- `rov_vision_calib-main/`：视觉参考项目。包含相机标定、ArUco 识别码配置、位姿验证数据、视觉伺服 dry-run 参数和实验报告。
- `apriltag-ibvs-wrench-codegen.md`：历史任务计划文件，当前内容应按 ArUco/PnP TRACK Wrench 路线维护。
- `AGENTS.md`：项目级开发规则，定义主文件、参考文件、安全默认值和 RC 映射约定。

后续迁移方向是把 `rov_vision_calib-main/src/` 中可复用的视觉检测、PnP 位姿估计和标定读取逻辑融合进 `ardusub_test_env/`，使 `ardusub_test_env` 成为比赛时唯一主运行入口。

## 当前视觉参数

以 `rov_vision_calib-main` 的配置和验证报告为准：

- 相机：Sony IMX291 USB/UVC 前视相机。
- 分辨率：`1920 x 1080`。
- 标定模型：水下等效针孔模型。
- 标定文件：`rov_vision_calib-main/config/calib_underwater_20_50cm_1080p.yaml`。
- 识别码：OpenCV ArUco `DICT_4X4_50`。
- Marker ID：`20`。
- Marker 边长：`0.04 m`。
- 推荐 TRACK 跟随距离：`0.40 m`。
- 当前 40 mm 码的推荐稳定工作区间：约 `0.30-0.50 m`。

## 主控制接口

`ardusub_test_env/test_runner.py` 是当前 ArduSub MAVLink 控制接口和开环推力验证脚本。主项目使用 ROV body-frame normalized wrench：

- `Fx`：surge，正值向前。
- `Fy`：sway，正值向右。
- `Fz`：heave，正值向下。
- `Mx`：roll moment，正值右滚。
- `My`：pitch moment，正值低头。
- `Mz`：yaw moment，正值右偏航。

所有值在映射到 PWM 或 MAVLink 前必须限制到 `[-1.0, 1.0]`。

当前 `RC_CHANNELS_OVERRIDE` 映射：

- `Ch1 <- Fy`
- `Ch2 <- Fx`
- `Ch3 <- Fz`
- `Ch4 <- Mz`
- `Ch5 <- Mx`
- `Ch6 <- My`

注意：`rov_vision_calib-main/config/servo_config.yaml` 中的 RC 通道配置只用于该参考项目的 dry-run 伺服实验，不能直接作为主 ROV 控制映射。

## 环境和运行

主项目依赖在 `ardusub_test_env/requirements.txt`：

```bash
cd ardusub_test_env
python -m pip install -r requirements.txt
```

常用入口：

```bash
# 单元测试，不需要 Pixhawk
python -m unittest discover -s ardusub_test_env/tests

# 开环轴向验证，需要连接 Pixhawk
python ardusub_test_env/test_runner.py <connection_string>

# TRACK dry-run，默认只打印和记录位姿/误差/wrench，不发送真实 RC
python ardusub_test_env/track_runner.py --config ardusub_test_env/config/track_config.json

# 真实输出必须显式启用，并提供 MAVLink 连接串
python ardusub_test_env/track_runner.py --config ardusub_test_env/config/track_config.json --connect <connection_string> --enable-output
```

连接串示例：

- SITL UDP：`udpin:localhost:14550`
- Linux 串口：`/dev/ttyACM0,115200`
- WSL2 串口：`/dev/ttyS*,115200`

## 验证顺序

1. 使用 `rov_vision_calib-main` 的标定和识别验证脚本确认相机、标定文件、码族、ID、码尺寸正确。
2. 在主项目中进行 TRACK dry-run，只输出位姿、误差、`Wrench6D` 和映射 PWM 日志。
3. 在 SITL 或无推进器条件下确认 MAVLink/RC 输出方向和限幅。
4. 按单轴顺序做水池测试：`Mz`、`Fx`、`Fz`，再验证 `Fy`、`Mx`、`My`。
5. 低增益启用耦合 TRACK，先保持 `0.40 m` 跟随距离，再逐步接近后续对接任务。

## 安全注意事项

- 新代码不得默认发送真实推进器命令。
- 丢失 marker 时不得继续保持强前向 `Fx`。
- 首次实测必须限制 PWM 偏移并保留人工急停能力。
- Ch5/Ch6 是否能实际作为 roll/pitch moment 工作，必须结合 ArduSub 参数或自定义混控在硬件上验证。
