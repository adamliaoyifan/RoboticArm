# 华沿 SDK 可读数据

Python 接口以 `third_party/huayan/python_sdk/CPS.py` 为准，字段和单位以
`third_party/huayan/sdk_samples/HuayanRobot_Library_Python_V1.1.1.1.pdf` 为准。C++ 头文件
`third_party/huayan/sdk_samples/CppLinux_SDK/sdk/include/HRSDK/HR_Pro.h` 和
`third_party/huayan/sdk_samples/HuayanRobot_Library_C++_V1.0.15.0.pdf` 用来核对同名接口。

六轴机使用不带 `_nJ` 的接口。`_nJ` 是扩展轴版本，关节段长度从 6 变成轴数 `n`，后面的笛卡尔段仍是 6 个数。

## 调用约定

每个 `HRIF_*` 返回 `nRet`。`nRet == 0` 表示调用成功，`nRet > 0` 是错误码，可用 `HRIF_GetErrorCodeStr` 取文字。

Python 的 `result` 必须传入空列表。列表元素是字符串，数值要用 `float()` 或 `int()` 转换。默认 `boxID = 0`，`rbtID = 0`。

关节坐标记为 ACS，单位 °。笛卡尔位姿记为 X、Y、Z、Rx、Ry、Rz，平移单位 mm，姿态单位 °。

## 读不到的量

控制器没有“读取实际关节力矩”的接口，也没有读取实时关节加速度的接口。关节最大加速度、最大加加速度是配置上限，不是当前加速度。

`HRIF_GetInverseDynamics` 用调用者给出的关节位置（°）、速度（°/s）、加速度（°/s²）计算六个关节扭矩，单位 N·m。这是逆动力学计算值。

## 实时位置、速度、电流

### 一次读取当前位置

`HRIF_ReadActPos` 返回 24 个数。

| 下标 | 内容 | 单位 |
|---|---|---|
| 0–5 | J1–J6 实际关节角 | ° |
| 6–11 | 当前笛卡尔位姿 X Y Z Rx Ry Rz | mm、° |
| 12–17 | 当前工具坐标 TCP | mm、° |
| 18–23 | 当前用户坐标 UCS | mm、° |

`HRIF_ReadActTcpPos` 取上面的 6–11，即实际 TCP 位姿。

C++ `HRIF_ReadActPos` 的参数顺序是笛卡尔位姿、关节角、TCP、UCS。Python 列表顺序是关节角在前。两边数量相同，下标不能混用。

### 关节与 TCP

| 接口 | 下标 | 定义 | 单位 |
|---|---|---|---|
| `HRIF_ReadActJointPos` | 0–5 | J1–J6 实际关节角 | ° |
| `HRIF_ReadCmdJointPos` | 0–5 | J1–J6 命令关节角 | ° |
| `HRIF_ReadCmdJointPos` | 6–11 | 命令笛卡尔位姿 X Y Z Rx Ry Rz | mm、° |
| `HRIF_ReadActJointVel` | 0–5 | J1–J6 实际关节速度 | °/s |
| `HRIF_ReadCmdJointVel` | 0–5 | J1–J6 命令关节速度 | °/s |
| `HRIF_ReadActJointCur` | 0–5 | J1–J6 实际关节电流 | A |
| `HRIF_ReadCmdJointCur` | 0–5 | J1–J6 命令关节电流 | A |
| `HRIF_ReadActTcpVel` | 0–5 | TCP 实际速度 Vx Vy Vz Vrx Vry Vrz | mm/s、°/s |
| `HRIF_ReadCmdTcpVel` | 0–5 | TCP 命令速度，分量与实际速度相同 | mm/s、°/s |
| `HRIF_ReadTcpVelocity` | 0 | TCP 合成命令速度 | mm/s |
| `HRIF_ReadTcpVelocity` | 1 | TCP 合成实际速度 | mm/s |

`HRIF_ReadCmdTcpPos` 的手册定义是六个 TCP 命令位姿（mm、°）。`CPS.py` 对同一条 `ReadCmdPos` 报文连续删除下标 6，删掉的是笛卡尔段，留下的是关节命令角。要命令笛卡尔位姿时，读 `HRIF_ReadCmdJointPos` 的 6–11。

### 命名点与指定坐标系

`HRIF_ReadPointByName` 按点名返回四段，每段 6 个数：关节角（°）、点位姿（mm、°）、该点 TCP（mm、°）、该点 UCS（mm、°）。

`HRIF_ReadActCoord` 按给定 TCP 名和 UCS 名返回当前关节角，以及该坐标系下的笛卡尔位姿。

`HRIF_ReadCurTCP`、`HRIF_ReadTCPByName` 返回工具坐标六个值，平移 mm、姿态 °。`HRIF_ReadCurUCS`、`HRIF_ReadUCSByName` 对用户坐标同样。`HRIF_ReadTCPList`、`HRIF_ReadUCSList`、`HRIF_ReadPointList` 返回名称列表。

## 末端力传感器

力传感器有两套读数，都是六个分量，没有单独的枚举码。前三个是沿轴的力，后三个是绕轴的力矩。

| 下标 | 原始数据 `HRIF_ReadForceData` | 标定后 `HRIF_ReadFTCabData` | 标定后单位 |
|---|---|---|---|
| 0 | X 方向原始力 | X 方向力 | N |
| 1 | Y 方向原始力 | Y 方向力 | N |
| 2 | Z 方向原始力 | Z 方向力 | N |
| 3 | RX 方向原始数据 | 绕 Rx 的力矩 | N·m |
| 4 | RY 方向原始数据 | 绕 Ry 的力矩 | N·m |
| 5 | RZ 方向原始数据 | 绕 Rz 的力矩 | N·m |

原始数据手册只写了方向名，没有写单位。标定后手册写明力为 N、力矩为 N·m。两个读数接口都没有写坐标系和正方向。

`HRIF_ReadFTData` 发送的命令也是 `ReadForceData`，得到的是原始数据。

和力传感器相关、但不是这六个实时分量的设置：

| 接口 | 定义 |
|---|---|
| `HRIF_ReadForceControlState` | 0 关闭，1 力控探寻，2 探寻完成，3 力控自由驱动 |
| `HRIF_ReadFTMotionFreedom` | 六个 0/1，X Y Z Rx Ry Rz 是否开放力控拖动 |
| `HRIF_ReadFTFreeDriveSpeedMode` | 0 正常，1 慢速精准，2 快速流畅，3 焊接 |
| `HRIF_ReadFTUCS` | 力控用户坐标系位姿，六个值 |
| `HRIF_SetForceToolCoordinateMotion` | 写入接口。`mode=1` 把力控坐标系设为 Tool 方向，`mode=0` 关闭 |

`HRIF_GetLastCalibParams` 返回标定参数，不是实时受力：

| 下标 | 定义 |
|---|---|
| 0–2 | 标定力 Fx Fy Fz |
| 3–5 | 标定力矩 Mx My Mz |
| 6 | 重力 |
| 7–9 | 重心偏移 X Y Z |
| 10 | 机座安装角 |

## 机器人状态

`HRIF_ReadRobotState` 的 13 个标志：

| 下标 | 名称 | 0 | 1 |
|---|---|---|---|
| 0 | 运动中 | 不在运动 | 运动中 |
| 1 | 使能 | 未使能 | 已使能 |
| 2 | 错误 | 无错误 | 有错误 |
| 3 | 错误码 | 数值，0 表示无错误码 | |
| 4 | 错误轴 ID | 0–5 | |
| 5 | 抱闸 | 抱闸 | 松闸 |
| 6 | 暂停 | 未暂停 | 已暂停 |
| 7 | 急停 | 未急停 | 已急停 |
| 8 | 安全光幕 | 未处于安全光幕 | 已处于安全光幕 |
| 9 | 上电 | 未上电 | 已上电 |
| 10 | 电箱连接 | 未连接 | 已连接 |
| 11 | 路点运动 | 路点运动中 | 路点运动完成 |
| 12 | 到位 | 实际位置尚未到达命令位置 | 命令与实际位置基本无误差 |

`HRIF_IsMotionDone` 在 Python 里返回布尔值：路点已完成且当前不在运动中时为真，也就是状态 11 为 `"1"` 且状态 0 为 `"0"`。`HRIF_IsBlendingDone` 只看路点队列是否排空，机器人此时仍可能在动。

`HRIF_ReadCurWaypointID` 返回当前路点 ID，与 `WayPoint`、`MoveJ`、`MoveL`、`MoveC` 里设置的 ID 相同。

`HRIF_ReadAxisErrorCode`：下标 0 是总错误码，下标 1–6 是 J1–J6 的轴错误码，无错误为 0。

`HRIF_ReadEmergencyInfo`：

| 下标 | 定义 |
|---|---|
| 0 | 两路急停信号不一致时报错 |
| 1 | 急停时切断机器人 48 V 输出 |
| 2 | 两路安全光幕信号不一致时报错 |
| 3 | 安全光幕触发时停止运动，不切断电源 |

`HRIF_ReadRobotFlags` 使用同一条 `ReadRobotState` 报文，只保留前 8 项。读状态用 `HRIF_ReadRobotState`。

### 状态机

`HRIF_ReadCurFSM`：下标 0 是状态机编号，下标 1 是控制器返回的描述。编号与 `CPS.py` 里的 `dic_FSM` 一致。`HRIF_ReadCurFSMFromCPS` 发同一条命令，再由 Python 按这个表补一段英文名。

| 编号 | 名称 |
|---|---|
| 0 | PreInitialize |
| 1 | Initialize |
| 2 | ElectricBoxDisconnect |
| 3 | ElectricBoxConnecting |
| 4 | EmergencyStopHandling |
| 5 | EmergencyStop |
| 6 | Blackouting48V |
| 7 | Blackout48V |
| 8 | Electrifying48V |
| 9 | SafetyGuardErrorHandling |
| 10 | SafetyGuardError |
| 11 | SafetyGuardHandling |
| 12 | SafetyGuard |
| 13 | ControllerDisconnecting |
| 14 | ControllerDisconnect |
| 15 | ControllerConnecting |
| 16 | ControllerVersionError |
| 17 | EtherCATError |
| 18 | ControllerChecking |
| 19 | Reseting |
| 20 | RobotOutofSafeSpace |
| 21 | RobotCollisionStop |
| 22 | Error |
| 23 | Enabling |
| 24 | Disable |
| 25 | Moving |
| 26 | LongJogMoving |
| 27 | RobotStopping |
| 28 | Disabling |
| 29 | RobotOpeningFreeDriver |
| 30 | RobotClosingFreeDriver |
| 31 | FreeDriver |
| 32 | RobotHolding |
| 33 | StandBy |
| 34 | ScriptRunning |
| 35 | ScriptHoldHandling |
| 36 | ScriptHolding |
| 37 | ScriptStopping |
| 38 | ScriptStopped |
| 39 | HRAppDisconnected |
| 40 | HRAppError |
| 41 | RobotLoadIdentify |
| 42 | Braking |
| 43 | TemperatureTooLow |
| 44 | FTOpeningFreeDriver |
| 45 | FTClosingFreeDriver |
| 46 | FTFreeDriver |

Python 手册示例把编号 14 注释成“已上电”、把 24 注释成“控制器初始化成功”。`dic_FSM` 和 C++ 手册日志里，14 是 `ControllerDisconnect`，24 是 `Disable`，33 `StandBy` 才是示例里写的“已就绪”。

## 电箱与 IO

`HRIF_ReadBoxInfo`：

| 下标 | 定义 |
|---|---|
| 0 | 电箱连接状态 |
| 1 | 48 V 电压值。头文件参数名是 `n48V_ON` |
| 2 | 48 V 输出电压 |
| 3 | 48 V 输出电流 |
| 4 | 远程急停状态 |
| 5 | 三段按钮状态 |

数字量按位读取，值为 0 或 1。整组读取返回全部位。

| 接口 | 定义 |
|---|---|
| `HRIF_ReadBoxCI` / `HRIF_ReadAllBoxCI` | 电箱控制数字输入 |
| `HRIF_ReadBoxDI` / `HRIF_ReadAllBoxDI` | 电箱通用数字输入 |
| `HRIF_ReadBoxCO` / `HRIF_ReadAllBoxCO` | 电箱控制数字输出 |
| `HRIF_ReadBoxDO` / `HRIF_ReadAllBoxDO` | 电箱通用数字输出 |
| `HRIF_ReadEndDI` | 末端数字输入，按位 |
| `HRIF_ReadEndDO` | 末端数字输出，按位 |
| `HRIF_ReadBoxAI` | 电箱模拟输入。电流模式 4–20 mA，电压模式 0–10 V |
| `HRIF_ReadBoxAO` | 电箱模拟输出，模式与量程同模拟输入 |
| `HRIF_ReadEndAI` | 末端模拟输入 |
| `HRIF_ReadEndBTN` | 四个末端按键状态。含义随末端类型变化，头文件没有统一编码 |
| `HRIF_ReadEndHoldingRegisters` | 末端 Modbus 保持寄存器 |

`HRIF_ReadTriStageSwitch` 的注释把两项都标成 `result[0]`。按参数顺序，第一项是三段开关（0 关闭，1 打开），第二项是模式（0 自由驱动，1 使能）。

`HRIF_ReadBrakeStatus` 返回各轴抱闸状态，六个值。

## 配置、限位与版本

这些是控制器里保存的参数，不是每个控制周期的反馈。

| 接口 | 定义 | 单位或范围 |
|---|---|---|
| `HRIF_ReadPayload` | 0 质量；1–3 质心 X Y Z 偏移 | kg；mm |
| `HRIF_ReadMaxPayload` | 末端允许最大负载 | kg |
| `HRIF_ReadOverride` | 系统速度比 | 0.01–1 |
| `HRIF_ReadJointMaxVel` | J1–J6 最大速度 | °/s，手册范围 0–200 |
| `HRIF_ReadJointMaxAcc` | J1–J6 最大加速度 | °/s²，手册范围 0–720 |
| `HRIF_ReadJointMaxJerk` | J1–J6 最大加加速度 | °/s³，手册范围 0–720 |
| `HRIF_ReadLinearMaxSpeed` | 0 最大直线速度；1 最大直线加速度；2 最大直线加加速度 | mm/s，默认 500，范围 0–3000；mm/s²，默认 2500，范围 0–2500；mm/s³，默认 100000，范围 0–100000 |
| `HRIF_ReadMaxRange` | 0–5 关节上限，6–11 关节下限，12–17 笛卡尔上限，18–23 笛卡尔下限 | 该函数注释未再写单位 |
| `HRIF_ReadVersion` | 0 总版本，1 CPS，2 控制器，3 电箱，4–5 控制板固件，6 算法，7 固件 | 字符串 |
| `HRIF_ReadRobotModel` | 机器人型号 | 字符串 |
| `HRIF_ReadDefaultScript` | 当前应用脚本名 | 字符串 |
| `HRIF_GetBaseInstallingAngle` | 0 机座旋转角，1 机座倾斜角 | 注释未写单位 |
| `HRIF_IsSimulateRobot` | 是否仿真机器人 | |
| `HRIF_IsControllerStarted` | 控制器是否已启动。`"1"` 表示已启动 | |
| `HRIF_IsConnected` | 连接是否还在 | 直接返回，不走 `result` |

直线加速度、加加速度两行在手册正文里仍写成“最大直线速度”，单位和默认值按各自的行区分。

## 负载辨识

`HRIF_GetLoadIdentifyResult`：

| 下标 | 定义 |
|---|---|
| 0 | 状态码，见下表 |
| 1 | 进度 0–100 |
| 2 | 辨识质量，kg |
| 3–5 | 质心 X Y Z。该函数注释未写单位 |

| 状态码 | 定义 |
|---|---|
| 0 | 成功 |
| 1 | 第一条轨迹错误 |
| 2 | 第二条轨迹错误 |
| 3 | 第三条轨迹错误 |
| 4 | 辨识运行中 |
| 5 | 意外停止 |
| 6 | 意外退出 |
| 7 | 初始化，辨识未开始 |

## 轨迹与伺服进度

| 接口 | 定义 |
|---|---|
| `HRIF_ReadTrackProcess` | 0 为路径进度 0–1，大于 0.999999 视为运动完成；1 为已完成点序号 |
| `HRIF_ReadServoEsJState` | 0 表示允许继续推点，1 表示不允许。调用间隔要大于 20 ms |
| `HRIF_ReadMovePathJState` | 命名 MovePathJ 的状态 |
| `HRIF_ReadPathList` | 路径名称列表 |
| `HRIF_ReadPathInfo` | 指定路径的信息 |
| `HRIF_ReadPathState` | 指定路径的状态 |

安全平面用 `HRIF_ReadSafePlaneList` 和 `HRIF_ReadSafePlane` 读取。
