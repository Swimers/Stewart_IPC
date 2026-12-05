# RWCONTROL Qt 上位机

这是基于 `RWCONTROL通信协议文档V1.0.5.pdf` 重新设计的 Qt/C++ 上位机项目。界面使用独立 `.ui` 文件，协议、通信、采集保存都拆在独立模块中。

## Windows 发行版 0.2.0

解压整个 ZIP，在解压目录启动 `RWCONTROL_QtHost.exe`。模型位于 `config/fnn`，脚本和运动预设位于 `config/motion`。可在终端执行 `.\RWCONTROL_QtHost.exe --selftest`，退出码 0 表示模型参考样本和正解自检通过。

下平台曲线页显示腿长增量、电机原始通道转矩、正解位姿及目标与实测绝对腿长。位姿需要开启正解，绝对腿长需要归零。发送到当前下平台的可解释运动指令提供目标曲线。默认腿长和位姿文件保存到当前用户的文档目录，界面可指定其他路径。

## 项目结构

| 目录 | 职责 |
|---|---|
| `src/protocol`、`src/device` | RWCONTROL 帧编解码、UDP 和四路 IMU 串口 |
| `src/geometry`、`src/kinematics`、`src/compensation` | Stewart 几何、正解、位姿补偿 |
| `src/data` | 编码器归零、腿长换算、脚本步序、目标状态、有界顺序写盘 |
| `src/chart`、`src/viz3d` | 四类曲线、指令轨迹和三维显示 |
| `ui`、`src/MainWindow*.cpp` | Qt 窗口布局、命令发送、脚本交互、设备和采集会话编排 |
| `config`、`tests_realtime`、`Test` | 模型及运动预设、自动化测试和 UDP 模拟器 |

## 已实现功能

- UDP 打开/关闭、目标 IP/端口配置
- 基础控制：
  - 查询信息 `0x00`
  - 复位 `0x77`
  - 到中位 `0x78`
  - 到顶 `0x79`
  - 停止 `0x80`
  - 安全光栅使能/失能 `0x81`
- 点动控制：
  - 轴点动 `0x10`
  - 位姿点动 `0x11`
- 随动控制：
  - 三轴随动 `0x17/0x18/0x19`
  - 六轴随动 `0x20/0x21`
- 六轴位姿开环补偿：
  - 加载 AQPSO-SOFNN JSON 模型并自动执行 MATLAB 参考样本自检
  - 输入顺序为 `X/Y/Z/Roll/Pitch/Yaw`，自动转换为控制协议的 `Z/A/B/C/X/Y`
  - 显示六轴预测残差和最终发送指令，可开关补偿
  - 带补偿发送时阻止训练范围外的模型外推
- 自定义十六进制报文发送
- 命令反馈和周期反馈解析
- 6 路电机位置、6 路电机转矩显示
- 6 条腿长实时换算和 CSV 连续采集

## 腿长采集逻辑

周期反馈报文里包含两组数据：

```text
电机位置：P1-P6，每个 INT32，小端序
电机转矩：T1-T6，每个 INT32，小端序
```

下平台腿长以 695 mm 归位姿态为基准。先发送下平台零位指令，等平台停稳，
在「腿长采集」页点击「采样归零」。上位机在 2 秒内收集下平台无故障的有效反馈，
至少收到 5 帧时才采用各编码器的均值作为归位计数。日志按原始通道顺序显示 P1 至 P6 的均值。

```text
ΔL_i = k * σ * (P_m(i) - P_m(i),0) * D / (S * N)
L_i  = L_i,0 + ΔL_i
```

几何腿 L1 至 L6 依次对应电机 P4、P5、P6、P1、P2、P3。
`L_i,0` 由固定铰点几何和初始高度逐腿计算，约为 853.103408 mm。
默认使用 D = 10 mm/圈、S = 1、N = 262144、k = 1、σ = +1。

下平台 CSV 的 P、T 字段使用控制板原始通道顺序。`L1_mm` 至 `L6_mm` 为归零后的增量，
`L1_abs_mm` 至 `L6_abs_mm` 为绝对腿长，两组均按几何腿顺序。归零前两组长度列留空。
关闭 UDP、变更下平台反馈来源或退出程序后应重新采样归零。
上平台增量仍使用 `P / N / S * D - offset`，界面默认偏移为 10 mm。

### 下平台正解

在「腿长采集」页可用「编辑铰点坐标」调整底座和动平台的六对 XYZ 坐标（mm），
也可恢复标称坐标。修改用于本次会话的正解模型，实测绝对腿长仍以标称零位计算。
正解运行时锁定铰点配置，每组几何参数可单独采集一份位姿文件。

完成下平台编码器归零后，勾选「启用正解并保存位姿 CSV」。程序用六条实测绝对腿长与
几何腿长的残差迭代求位姿，姿态采用 ZYX 顺序。界面显示 XYZ（mm）、Roll/Pitch/Yaw（度）
以及收敛状态、残差范数和迭代次数。Z 为绝对高度，CSV 同时保存相对 695 mm 零位的 Z。

正解 CSV 由复选框独立启停。未收敛的行保留诊断字段，位姿字段留空。
腿长 CSV 中的旧位姿列仅保留列名和位置，位姿结果写入独立文件。

## 采集数据保存

接入 master_IMU 时，在「IMU」页选择「ANO DT V8.10 原始数据」，使用默认的 921600 baud、8N1、无流控。界面显示 SCH16T 三轴加速度和角速度，以及 ADXL355 H1/H2/H4/H3 三轴加速度。数据在收到校验通过的 F8 状态帧后按轮更新。

在「IMU」页打开串口后，可用该通道的「开始保存」和「停止保存」独立录制。每次在 `output/imu` 创建一份按通道和时间命名的 CSV。HWT6033 和旧版 ANO DT 每个测量帧保存一行，`frame_id` 标明该行更新的帧类型，其余字段沿用最近已收到的值。ANO V8.10 每个校验通过的 F8 轮次保存一行，缺失字段填 0。关闭串口或切换协议会结束该通道本次录制。

「腿长采集」会在每条腿长反馈对应的 CSV 行中写入各 IMU 通道的最新有效快照。原 IMU 加速度（g）和角速度（°/s）列保存 SCH16T 数据，新增 `imuN_ano_v8_*` 列保存原始角速度（rad/s）、四路 ADXL355 加速度（g）和 F8 轮次、MCU 时间及掩码。有效掩码以十进制保存，并与本轮通过校验的传感器帧取交集。缺失的 IMU 数值填 0。V8 连续 200 ms 未提交新轮次时，后续行的该通道字段填 0。V8 报文只提供原始传感器数据，原姿态列填 0。

所有采集 CSV 保存在主程序可执行文件旁的 `output` 目录，按类型自动创建子目录。

| 子目录 | 数据 |
| --- | --- |
| `output/leg_length_lower` | 下平台腿长采集 |
| `output/leg_length_upper` | 上平台腿长采集 |
| `output/pose_lower` | 下平台连续正解位姿 |
| `output/script_static` | 脚本静态点，含可选 IMU 姿态 |
| `output/imu` | IMU1–IMU4 独立录制文件 |

在界面填写文件名，或留空使用带时间戳的文件名。已有文件会保留，点击“打开保存目录”可查看对应数据。

## 构建

要求：

- Windows 发行包使用 Qt 5.12.2 / MSVC 2017 x64
- CMake 3.17.1+
- MSVC 或 MinGW

在 Qt Creator 中直接打开 `CMakeLists.txt` 最简单。

运行时模型位于可执行文件旁的 `config/fnn/pose_compensation_model.json`。更新 MATLAB
模型后，可使用 `tools/export_pose_compensation_model.py` 将 v7.3 MAT 模型参数和一条
验证结果导出为同一 JSON 格式；此工具仅用于离线部署，程序运行不依赖 MATLAB/Python。

补偿页会扫描 `config/fnn/*compensation*.json` 并加入模型配置列表。运动脚本及简谐预设位于 `config/motion/`。兼容旧版 6 输入/3 输出
姿态模型时，可用 `tools/import_legacy_attitude_compensation_model.py` 校验并转换；该模型
只补偿 Roll/Pitch/Yaw，X/Y/Z 指令保持不变。

命令行示例：

```powershell
cmake -S . -B build -DCMAKE_PREFIX_PATH="$env:QT_ROOT"
cmake --build build --config Release
```

在已设置所选 Qt 工具链的环境中，用 `ctest --test-dir build -C Release --output-on-failure` 执行测试。仅构建算法库、轨迹和记录会话测试时，在配置命令中添加 `-DBUILD_DESKTOP=OFF`。

Windows MSVC 发行包可从 Release 构建目录重建。将 `QT_ROOT` 指向该构建使用的 Qt 安装目录，`VC_CRT_DIR` 指向相同架构的 MSVC 可再发行 CRT DLL 目录，`QT_LICENSES` 指向 Qt 安装中的 Licenses 目录。

```powershell
.\tools\package_windows.ps1 -BuildDir build -QtBin "$env:QT_ROOT\bin" -CrtDir "$env:VC_CRT_DIR" -QtLicenses "$env:QT_LICENSES" -OutputZip "dist\RWCONTROL_QtHost-0.2.0-windows-x64.zip"
```

## 设计约束

- `.ui` 只描述界面，不放业务逻辑。
- `RwProtocol` 不依赖 UI，可以单独做协议测试。
- `UdpClient` 不解析协议，只负责 UDP 收发。
- `CsvRecorder` 不关心界面，只负责持续写入采样数据。
- 腿长和位姿 CSV 分别由后台顺序写入。队列满或写入失败时，界面显示采集错误。

## 已知注意点

- 文档反馈帧头写的是 `A5 55`，原 C# demo 检查的是 `AA 55`，当前解析兼容两种。
- `CMD=0x18` 示例 payload 正确，但示例 CRC 与同文档 CRC16-MODBUS 算法不一致；当前代码统一按 CRC16-MODBUS 生成。
- `0x12/0x13` 实时控制在文档中存在文字表述不一致，界面中的实时指令按协议层定义发送，使用前应与控制器固件核对。
