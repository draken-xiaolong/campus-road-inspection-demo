# 校园巡检小车 · 基础控制（开源演示版）

用手机或电脑浏览器，通过局域网控制小车：

- **底盘**：前进 / 后退 / 左转 / 右转，按住行驶、松手即停
- **相机云台**：两个总线舵机组成二自由度云台，水平方向 **360° 旋转**，俯仰 ±60°；一键「环视一圈」

> 本仓库只包含小车的基础运动控制部分。

## 硬件

| 部分 | 器件 | 连接 |
|---|---|---|
| 车载电脑 | 任意 Linux / macOS 电脑（我们用 Intel NUC） | 连 Wi-Fi，手机 / 电脑在同一网络 |
| 底盘 | 双轮差速底盘，STM32 电机驱动板（hoverboard 协议） | USB 转 TTL（CH340），115200 8N1 |
| 云台水平 | 飞特 ST3215 总线舵机 ×1（ID 1） | 总线舵机驱动板（USB，1 Mbps），舵机 12 V 供电 |
| 云台俯仰 | 飞特 ST3215 总线舵机 ×1（ID 2） | 与水平舵机串在同一条总线上 |
| 相机 | 装在俯仰舵机支架上 | — |

```
手机 / 电脑浏览器 ──Wi-Fi/HTTP──> 车载电脑 server.py ──USB 串口──> 底盘驱动板 ──> 左右电机
                                                    └─USB 串口──> 舵机驱动板 ──> ID1 水平 ─> ID2 俯仰 ─> 相机
```

## 运行

```bash
pip install -r requirements.txt

# 没有硬件，先看网页（模拟模式）
python3 -m car_demo.server --mock

# 真车
python3 -m car_demo.server --chassis /dev/ttyUSB0 --gimbal /dev/ttyACM0 --max-rpm 30
```

浏览器打开 `http://<车载电脑 IP>:8000`。键盘 W/A/S/D 或方向键开车，空格急停。

常用参数：

- `--max-rpm`：底盘速度上限（默认 30 RPM，首次请架空轮子测试）
- `--pan-center` / `--tilt-center`：云台朝正前方时舵机的原始位置（0~4095，默认 2048）
- `--pan-invert` / `--tilt-invert`：舵机方向装反时加上
- 环境变量 `DEMO_TOKEN=xxx`：设置访问口令（急停不需要口令）

## 实现原理

### 底盘前进 / 后退 / 转向

车载电脑每 50 ms 通过串口给驱动板发一帧 8 字节指令（小端）：

| 字段 | 类型 | 含义 |
|---|---|---|
| start | uint16 | 固定 `0xABCD` |
| steer | int16 | 左轮 − 右轮（RPM） |
| speed | int16 | (左轮 + 右轮) / 2（RPM） |
| checksum | uint16 | 前三个字段按 uint16 异或 |

- 前进 / 后退：`speed = ±v, steer = 0`
- 原地左转 / 右转：`speed = 0, steer = ∓v`（左右轮反向）
- **死人开关**：网页按住按钮时每 150 ms 续一次命，服务器 0.4 s 没收到就自动发零速度——网络断了、手机锁屏，车都会自己停。

代码：[`car_demo/chassis.py`](car_demo/chassis.py)

### 相机 360° 旋转

两个飞特 ST3215 总线舵机组成「水平 + 俯仰」二自由度云台：

- 舵机位置 0~4095 对应一整圈 360°，分辨率约 0.088°
- 水平舵机（ID 1）负责 360° 旋转，俯仰舵机（ID 2）负责抬头低头
- 两个舵机串在同一条总线上，靠 ID 区分；用飞特 SCS/STS 协议写「目标位置 + 速度 + 加速度」寄存器，读「当前位置」寄存器回显角度

```
发：FF FF ID LEN INSTR 参数… CHK     CHK = ~(ID + LEN + INSTR + 参数和) & 0xFF
```

代码：[`car_demo/gimbal.py`](car_demo/gimbal.py)。出厂舵机 ID 都是 1，俯仰舵机先单独接上运行 `python3 tools/set_id.py /dev/ttyACM0 1 2`。

### 网页总控台

[`car_demo/server.py`](car_demo/server.py) 只用 Python 标准库 `http.server`，提供 JSON 接口；[`car_demo/static/index.html`](car_demo/static/index.html) 是单页网页，手机、电脑都能用。

| 接口 | 作用 |
|---|---|
| `GET /api/state` | 底盘、云台状态 |
| `POST /api/drive {fwd, turn}` | 行驶（RPM，左转为正），需持续调用 |
| `POST /api/stop` | 急停（底盘 + 云台） |
| `POST /api/gimbal/goto {pan, tilt}` | 云台转到指定角度 |
| `POST /api/gimbal/nudge {dpan, dtilt}` | 在当前角度上微调 |
| `POST /api/gimbal/sweep` | 环视一圈 360° |
| `POST /api/gimbal/home` | 回正前方 |

## 测试

```bash
python3 -m unittest discover tests
```

## 安全

- 首次上车请把轮子架空，急停在手边。
- 驱动板自身没有通信超时保护，务必保留死人开关逻辑。

## License

MIT
