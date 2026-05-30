# ArduSub 测试脚本中文说明

本目录提供一个基于 `pymavlink` 的 ArduSub 手动控制测试脚本：`test_runner.py`。  
目标是验证 **ALT_HOLD（深度保持）模式** 下各控制轴的行为，尤其是：

- `Z` 轴（深度/升沉）是闭环控制；
- `X/Y` 轴（前后/横移）在无定位约束时主要表现为开环推力输出。

---

## 1. 环境检查与依赖安装

本目录已使用 `.venv` 作为虚拟环境。

```bash
cd ardusub_test_env
python3 -m venv .venv          # 若已存在可跳过
source .venv/bin/activate
pip install -r requirements.txt
```

当前依赖：

- `pymavlink`
- （由其自动安装）`lxml`、`fastcrc`

快速校验：

```bash
.venv/bin/python -c "import pymavlink, lxml, fastcrc; print('imports ok')"
```

---

## 2. 如何运行

```bash
cd ardusub_test_env
.venv/bin/python test_runner.py <connection_string>
```

示例：

- SITL UDP：`udpin:localhost:14550`
- Linux 串口：`/dev/ttyACM0,115200`
- WSL2 串口：`/dev/ttyS*,115200`

---

## 3. 代码结构与工作原理（中文解读）

`ArduSubTestRunner` 主要分 4 部分：

1. **连接与心跳同步（`__init__`）**  
   - 通过 `mavutil.mavlink_connection(...)` 建立 MAVLink 链路；
   - `wait_heartbeat()` 确认飞控在线；
   - 初始化 `telemetry` 状态字典并启动后台监控线程。

2. **遥测监控线程（`_telemetry_monitor_loop`）**  
   循环接收并解析 4 类消息：
   - `HEARTBEAT`：解析模式与解锁状态；
   - `VFR_HUD`：读取深度（以 `-alt` 近似）和航向；
   - `SERVO_OUTPUT_RAW`：读取 1~8 路电机/舵机 PWM；
   - `RC_CHANNELS`：读取 RC 通道并归一化得到 `pilot_x/pilot_y`。

3. **控制命令发送**
   - `set_mode(mode_name)`：请求切换模式（如 `ALT_HOLD`）；
   - `arm_vehicle(force=False)`：发送解锁命令；
   - `send_manual_control_input(...)`：发送 `MANUAL_CONTROL`，范围：
     - `x/y/r`: `-1000 ~ 1000`
     - `z`: `0 ~ 1000`（500 通常为中位）
   - 关键点：脚本按约 `10Hz` 持续发送控制量，以避免 GCS failsafe。

4. **测试流程（`main()`）**
   - Test 1：打印当前状态；
   - Test 2：切到 `ALT_HOLD` 并解锁；
   - Test 3：发送 `Z=300`，观察深度/油门相关反馈；
   - Test 4：发送 `X=500`，观察前向推力 PWM 变化；
   - Test 5：发送上锁（disarm）命令并结束。

---

## 4. 控制逻辑要点（为什么这么测）

从脚本设计可以看出，它在验证以下工程假设：

- **深度保持（Z 轴）**：由深度相关控制器参与闭环，输入 `Z` 会影响深度目标或升沉响应；
- **前后/横移（X/Y）**：在未引入速度/位置闭环（如 GPS/视觉定位）的场景下，更多体现为推力开环输出；
- 因此脚本同时观察：
  - `RC_CHANNELS`（输入是否到达）；
  - `SERVO_OUTPUT_RAW`（输出是否变化）；
  - 深度与航向（状态是否符合预期）。

---

## 5. 注意事项

- 真机测试前请确认推进器周边安全空间；
- 首次解锁失败通常与参数、传感器健康状态或 failsafe 相关；
- 若链路质量不稳定，建议先在 SITL 中验证流程；
- `test_runner.py` 末尾包含一段信号处理包装代码，当前实际执行入口仍是直接调用 `main()`。
