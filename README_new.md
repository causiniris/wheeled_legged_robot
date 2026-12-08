# 电驱诊断与辨识采集

双轮平衡入口见[平衡调试](./README_balance_new.md)，无驱动的传感器诊断见[查看器](./SENSOR_VIEWER.md)。电压阶跃和滑行程序使用左侧 MT6701（0x06，SDA21/SCL22，100 kHz），只驱动左电机。采用左轮架空或固定台架，再开始采集。

## 双电机同时转动测试

`dual_motor_test_new` 是独立的双轮测试程序，不初始化或读取 MPU6050。左 MT6701 接 SDA21/SCL22，右 MT6701 接 SDA17/SCL16；左驱动接 IN1/IN2/IN3/EN 为 32/33/25/12，右驱动为 14/27/26/13。编码器供电接 3.3 V，所有设备共地。

首次运行必须支撑车体并架空两个车轮。程序先读取左右 MT6701 的 I²C 角度，再依次执行左右电机 FOC 对齐；对齐过程本身会使车轮转动。两路均成功后，程序自动以 0.5 V q 轴电压让两个轮子按车辆前进方向持续转动。

- FOC 对齐期间也会监听串口；发送 `X` 或 `x` 会关闭两路输出和 EN。本次上电不能重新启动，需复位 ESP32。
- MT6701 默认 I²C 地址为 `0x06`。本程序检查通信，不检查磁场强弱；必须确认磁铁位置和角度反馈可靠。I²C 失败会锁定停机。
- 无效转速或超过 30 rad/s 时也会锁定停机。
- 0.5 V 是电压指令，不是电流限制。运行前仍需核对 7 极对、12 V 电源、相线和实际转向。

```text
pio run -e dual_motor_test_new
pio run -e dual_motor_test_new -t upload
pio device monitor -e dual_motor_test_new -b 115200
```

## 电机模型辨识

`driver_calibration` 用于作业 4.1。测试时必须断开电机，通过 `D0.1` 至 `D0.8` 命令让 M1 相对 M2 输出固定占空比 PWM，记录实测母线电压和 M1-M2 平均电压。

把数据填入 `analysis/driver_calibration_template.csv` 后运行：

```matlab
result = fit_driver_calibration("analysis/driver_calibration_template.csv");
```

`identification_step` 用于作业 4.2 和 4.3。它在无速度环的 FOC 电压转矩模式下自动施加 0.25、0.30、0.35、0.38 V 四档 q 轴电压阶跃，以 921600 baud 输出 1 ms CSV。上电时先做转子对齐，完成后停在待机。开始保存串口日志，再发送 `S`；`X` 中止。

新数据包含原始时间戳和采样间隔。若有丢样或时间间隔超出采集要求，检查总线和串口负载。采集后在 MATLAB 中运行：

```matlab
addpath("analysis")
results = identify_motor_second_order("motor_id.csv");
```

要进一步计算 J 和 B，必须把实测相电阻、q 轴电感以及单位一致的 Ke、Kt 传入函数。供应商标称值只能作为复核，不应替代实测值。

滑行辨识使用 b_coastdown 环境，串口为 921600 baud。采集前拆下轮子或外载以测量电机本身，并核对实际方向和固定状态。
