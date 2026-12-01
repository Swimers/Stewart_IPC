# RWCONTROL Qt 上位机

这是基于 `RWCONTROL通信协议文档V1.0.5.pdf` 重新设计的 Qt/C++ 上位机项目。界面使用独立 `.ui` 文件，协议、通信、采集保存都拆在独立模块中。

## 项目结构

```text
RWCONTROL_QtHost
├─ CMakeLists.txt
├─ ui
│  └─ MainWindow.ui              # 纯界面布局
└─ src
   ├─ main.cpp
   ├─ MainWindow.h/.cpp          # 界面绑定和交互编排
   ├─ protocol
   │  └─ RwProtocol.h/.cpp       # 组包、拆包、CRC、反馈解析
   ├─ device
   │  └─ UdpClient.h/.cpp        # QUdpSocket 封装
   └─ data
      ├─ LegLengthCalculator.*   # 电机位置 -> 腿长
      └─ CsvRecorder.*           # 持续采集落 CSV
```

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

正解 CSV 由复选框独立启停。路径留空时在程序目录新建 `pose_lower_*.csv`，
指定路径时请选择新文件。未收敛的行保留诊断字段，位姿字段留空。
腿长 CSV 中的旧位姿列仅保留列名和位置，位姿结果写入独立文件。

## 构建

要求：

- Qt 5.15+ 或 Qt 6.x
- CMake 3.20+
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
cd E:\WeChat\xwechat_files\wxid_i0khs8iit1mf22_a60c\msg\file\2026-05\万里_stewart\RWCONTROL_QtHost
cmake -S . -B build -DCMAKE_PREFIX_PATH="C:\Qt\6.7.0\msvc2019_64"
cmake --build build --config Release
```

如果 Qt 已经在环境变量中，通常不需要 `CMAKE_PREFIX_PATH`。

## 设计约束

- `.ui` 只描述界面，不放业务逻辑。
- `RwProtocol` 不依赖 UI，可以单独做协议测试。
- `UdpClient` 不解析协议，只负责 UDP 收发。
- `CsvRecorder` 不关心界面，只负责持续写入采样数据。
- `MainWindow` 只负责把界面事件转成业务调用。

## 已知注意点

- 文档反馈帧头写的是 `A5 55`，原 C# demo 检查的是 `AA 55`，当前解析兼容两种。
- `CMD=0x18` 示例 payload 正确，但示例 CRC 与同文档 CRC16-MODBUS 算法不一致；当前代码统一按 CRC16-MODBUS 生成。
- `0x12/0x13` 实时控制在文档中存在文字表述不一致，协议层已预留函数，但界面暂未开放，建议实机确认后再放入正式控制页。
