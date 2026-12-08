# 可升降轮腿机器人仿真

这是用于验证低姿态起身、升降、纵向行驶和边走边升降的模型，默认显示原 STEP 的零件几何。仿真使用本目录下的 MuJoCo 3.3.7 虚拟环境。双击 [Open-Wheel-Legged.cmd](Open-Wheel-Legged.cmd) 后自动运行联合工况，结束时保留画面和状态。

首次使用或虚拟环境丢失时，在仓库根目录用 Python 3.10 创建环境并安装依赖。

```powershell
python -m venv simulation/wheel_legged/.venv
$py = '.\simulation\wheel_legged\.venv\Scripts\python.exe'
& $py -m pip install -r simulation/wheel_legged/requirements.txt
& $py -m simulation.wheel_legged.run --viewer
```

| 按键 | 操作 |
| --- | --- |
| `1` | 从两轮接地的低腿姿起身，轮电机保持平衡 |
| `2` | 原地升降 |
| `3` | 纵向前进、后退和减速停车 |
| `4` | 一边行驶换向，一边升降 |
| `W / S` | 手动增减速度目标，每次 0.04 m/s |
| `R / F` | 手动升降车身，每次 10 mm |
| `X` | 速度目标回零 |
| `P` | 暂停或继续 |

界面实时显示车体高度、俯仰、目标和实际速度、左右轮接地、两侧 Uq 和舵机力矩。手动目标经过限速。车体倾角达到 35° 后停机并保留现场，按数字键重新开始。

## 图形性能

窗口使用 MuJoCo 的 OpenGL 渲染，标题和启动日志显示实际显卡。默认上限 30 FPS，保留完整 STEP 网格，关闭阴影渲染。暂停、播放结束或最小化后等待窗口事件。鼠标左键拖动旋转视角，右键拖动平移，滚轮缩放。帧率选项只改变画面更新频率，物理步仍为 1 ms，轮控周期仍为 5 ms。

```powershell
& .\simulation\wheel_legged\.venv\Scripts\python.exe -m simulation.wheel_legged.run --viewer --fps 15
```

2026-12-02 性能测试使用 RTX 5060 Laptop GPU。活动阶段实测约占用 0.17 个 CPU 核，旧窗口约 1.34 个核。暂停或播完后，测试窗口内 CPU 用量接近零。CPU 占用指进程 CPU 时间与经过时间的比值。2026-12-08 修复启动后的窗口复测使用 AMD Radeon 610M。实际渲染设备以窗口标题和启动日志为准。单台机器人继续用 MuJoCo 的 CPU 物理求解，窗口的硬件加速由 OpenGL 提供。[MuJoCo Warp 对吞吐与延迟的说明](https://mujoco.readthedocs.io/en/latest/mjwarp/)

## 物理和控制

- 车体使用自由六自由度关节。每侧依据 STEP 中的安装位置配置两个主动髋关节、两个被动膝关节和轮端连接约束。轮电机定子随前侧小腿，转子、联轴器和轮胎随轮轴。轮中心距约 315.32 mm，完整胎面外径约 85 mm，保留左右各约 0.5° 的轴线镜像倾角。每侧各转轴平行和两支链在轮端闭合仍是建模假设。
- MuJoCo 用 `−9.81 m/s²` 重力、刚体动力学、轮地法向接触和切向摩擦求解运动。车架外壳、腿板和轮胎的 CAD 网格参与地面接触，接触求解采用碰撞网格的凸包。默认滑动摩擦系数 0.60，可以用 `--friction` 更改。内部零件随各自装配刚体运动，未建齿轮啮合和零件间碰撞。膝轴阻尼、干摩擦、舵机力矩上限和惯量沿用暂定值。
- 轮速反馈用相对轴速、腿关节角速率及 IMU 估计车体纵向速度，补偿升降时轮端相对车架的运动。速度 PI 输出俯仰目标，俯仰 PD 输出 Uq。Uq 经 [电机模型](motor.py) 转为轮轴力矩。速度真值只用于显示和验收。实时控制步为 5 ms，物理步为 1 ms。当前仿真关节反馈为理想值，尚未加入舵机通信和编码器噪声。

## STEP 来源与重建

[装配体1.step](../../../装配体1.step) 中的 235 个实体实例全部保留。OpenCascade 用 0.10 mm 线性偏差和 0.25 rad 角度偏差将曲面转为三角形，30 个网格只按刚体、配色和接触用途打包。资产中的 `metadata.json` 记录源文件哈希、零件路径、归属刚体、包围盒和每件三角面数。导出保留零件装配位置，显示颜色用于区分部件。电池来自用户提供的质量与篮尺寸，膝部实体转轴在原 STEP 中缺失，转动关系由仿真关节提供。

现有 `cad_geometry.zip` 可直接运行。仅重新导入 STEP 时需要安装 OpenCascade。

```powershell
$py = '.\simulation\wheel_legged\.venv\Scripts\python.exe'
& $py -m pip install -r simulation/wheel_legged/requirements-cad.txt
& $py -m simulation.wheel_legged.export_step 'C:/Users/29316/Desktop/装配体1.step'
```

## 批量复验

```powershell
$py = '.\simulation\wheel_legged\.venv\Scripts\python.exe'
& $py -m simulation.wheel_legged.run --case stand
& $py -m simulation.wheel_legged.run --case lift
& $py -m simulation.wheel_legged.run --case drive
& $py -m simulation.wheel_legged.run --case combined
& $py -m simulation.wheel_legged.run --case drive --friction 0.02 --pitch-deg 0 --seconds 4 --output simulation/wheel_legged/output/low-friction.csv
& $py -m unittest discover -s simulation/wheel_legged -v
```

默认摩擦下四个工况均运行 11 s。起身工况抬升约 18 mm。联合工况升降行程 45.5 mm，最高绝对俯仰 2.82°，速度跟踪 RMSE 0.0253 m/s（剔除首秒），两轮同时接地占采样帧 99.91%。低摩擦对照在 2.58 s 倾倒。输出默认在 `output/`，记录倾角、速度、高度、接触、关节状态、Uq、力矩和闭链误差。该结果适用于当前已声明的仿真构型。实车验证仍需确认轮端连接、各关节保持和标定参数，并对照实际接地日志。
