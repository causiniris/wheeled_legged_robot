# ESP32 轮腿机器人

[English overview](./README.en.md)

固定腿双轮平衡固件。两台 2804 采用 SimpleFOC 电压模式、MT6701 编码反馈和 MPU6050 姿态反馈。四个舵机需固定在测试姿态。默认 PD 版本启动平衡后速度外环持续工作，默认 Kp=0.20、Ki=0，未按前进或后退时目标轮速为零。

## 固定腿 LQR 控制固件

在 `lqr-control` 分支使用 PlatformIO Core 编译。Windows PowerShell 下在项目根目录执行，主机测试另需支持 C++17 的 MinGW-w64 g++。

```powershell
$env:PLATFORMIO_BUILD_DIR = '.pio/lqr-build'
pio run -e balance_car_lqr
& .\tests\run_firmware_tests.ps1
```

成功时生成 `.pio/lqr-build/balance_car_lqr/firmware.bin`。主机测试覆盖反馈符号、限幅、启动拒绝、急停和倾角越界。需要部署时，先支撑车身、架空双轮，关闭串口监视器，再使用 `pio run -e balance_car_lqr -t upload`。上电对齐会转动电机。

串口波特率 115200，发送 `?` 确认显示 `LQR zero speed`。当前 X 轴配置与历史 Z 轴记录有差异，闭环前需核对安装方向、轮向和 Trim。约 2° 初倾平衡的实车记录来自 PD，LQR 增益待实车验证。详见[控制律与串口命令](docs/LQR.md)。

## Wi-Fi 版 LQR

在项目根目录执行 `pio run -e balance_car_lqr_wifi`。该环境复用 Wi-Fi 网页和驱动，用三状态 LQR 直接计算平衡电压。浏览器连接热点后打开 [遥控面板](http://192.168.4.1/)，核对标题 **Wi-Fi · LQR**。详见[操作及零速排查](docs/WIFI_REMOTE.md)。

## 默认 PD 固件构建与调试

在工程根目录执行。编译默认选择平衡固件，烧录时建议显式指定环境。

    pio run
    pio run -e balance_car_new -t upload
    python -m pip install pyserial matplotlib
    python tools/balance_viewer.py --port COM10

把 COM10 换成实车端口，关闭占用该端口的监视器。复位前支撑车体并架空双轮，启动时 FOC 对齐会转动车轮。进入 Viewer 后用 C 校准姿态，架空用 L/R 核对方向。确认后使车轮接地、车身接近直立，再发 A 启动平衡。X 停机。详见[接线](./WIRING_I2C_new.md)、[平衡调试](./README_balance_new.md)和[上位机说明](./BALANCE_VIEWER_TUNING.md)。

| PlatformIO 环境 | 用途 |
| --- | --- |
| balance_car_new | 双轮平衡，默认构建 |
| balance_car_lqr | 固定腿、零速 LQR 实验固件，串口控制 |
| balance_car_lqr_wifi | Wi-Fi 遥控，三状态 LQR 平衡 |
| balance_car_wifi | 原 Wi-Fi 速度 PI 和直立 PID，供对照 |
| sensor_viewer | 双 MT6701 和 IMU 只读诊断 |
| dual_motor_test_new | 双轮驱动独立验证 |
| driver_calibration | 断开电机后测量占空比和输出电压 |
| identification_step / b_coastdown | 左轮 MT6701 台架阶跃和滑行数据采集 |

MT6701 实车诊断见[传感器查看器](./SENSOR_VIEWER.md)。辨识台架的命令与工况见[电驱测试](./README_new.md)。

## 代码布局

| 目录 | 职责 |
| --- | --- |
| [firmware/include/robot_balance](./firmware/include/robot_balance) | 接线和控制配置、类型、模块接口 |
| [firmware/src/balance](./firmware/src/balance) | ESP32 入口、运行状态、FOC 接入、姿态估计、串级控制和串口 |
| [firmware/src/diagnostics](./firmware/src/diagnostics) | 独立的传感器和双电机验证 |
| [firmware/src/experiments](./firmware/src/experiments) | 标定和辨识采集 |
| [tools](./tools) | Python 上位机、串口协议解析和调参 |
| [analysis](./analysis) | 辨识、控制器分析和仿真 |
| [tests](./tests) | C++ 主机测试和 Python 回归 |

LQR 反馈系数见 [balance_controller.cpp](firmware/src/balance/balance_controller.cpp)。修改 PD 增益、限幅、控制周期或接线从 [config.hpp](./firmware/include/robot_balance/config.hpp) 入手。新增控制算法从 [BalanceController](./firmware/include/robot_balance/balance_controller.hpp) 的输入和输出边界接入。ESP32 主体使用 C++，PC 端运行 Python 和仿真工具。

## 回归验证

    .\tests\run_firmware_tests.ps1
    python -m unittest discover -s tests -q
    pio run -e balance_car_new -e sensor_viewer -e dual_motor_test_new

其他工具见[依赖](./DEPENDENCIES.md)。硬件问题见[故障排查](./TROUBLESHOOTING.md)。
