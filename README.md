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

腿长由电机位置换算：

```text
L = P / N / S * D - offset
```

默认参数：

```text
D      = 5
S      = 1.5
N      = 262144
offset = 10
```

## 构建

要求：

- Qt 5.15+ 或 Qt 6.x
- CMake 3.20+
- MSVC 或 MinGW

在 Qt Creator 中直接打开 `CMakeLists.txt` 最简单。

运行时模型位于可执行文件旁的 `config/pose_compensation_model.json`。更新 MATLAB
模型后，可使用 `tools/export_pose_compensation_model.py` 将 v7.3 MAT 模型参数和一条
验证结果导出为同一 JSON 格式；此工具仅用于离线部署，程序运行不依赖 MATLAB/Python。

补偿页会扫描 `config/*compensation*.json` 并加入模型配置列表。兼容旧版 6 输入/3 输出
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
