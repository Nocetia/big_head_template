# Auto-ID Chirp 与 DAP Mailbox

## 模块职责

`tools/auto_id` 是不依赖 ThreadX、具体控制器和 Acquisition 实现的实验运行库。它负责：

- 校验运行时 Chirp 参数并保持原有 Chirp 数学公式；
- 处理 DAP Request、实验状态和事件驱动 Status 发布；
- 在本地启动事件到达时捕获实际 Yaw 位置；
- 输出 `hold_position + excitation.offset` 的位置参考；
- 锁存 Acquisition 的半开实验区间 `[start_write_count,end_write_count)`。

它不负责电机通信、电流控制、PID/SMC、硬件限位、线程或 Ring Buffer。应用层负责把
本机的解锁事件、位置反馈和安全条件映射给 Runtime，并把返回的位置参考接入原有控制器。

文件职责：

- `excitation.hpp`：波形枚举、Chirp 配置、校验和纯数学求值；
- `auto_id.hpp/.cpp`：通用实验状态机；
- `mailbox.hpp`：跨仓库 Mailbox ABI；
- `runtime.hpp/.cpp`：Mailbox 所有权、实验生命周期、位置保持和采集区间；
- `tests/`：原版公式对比、状态机、Mailbox、启动/停止和计数回绕测试。

## 构建与固件

Auto-ID 仅由 `ENABLE_AUTO_ID` 控制，并依赖 `ENABLE_ACQUISITION`。正常固件和实验固件使用
独立 preset，互不覆盖：

```powershell
cmake --preset h723_mc02
cmake --build --preset h723_mc02

cmake --preset h723_auto_id
cmake --build --preset h723_auto_id
```

- 正常 ELF：`build/h723_mc02/embedded_framework.elf`，不包含 Acquisition 和 Auto-ID 符号；
- 实验 ELF：`build/h723_auto_id/embedded_framework.elf`，同时启用 Acquisition 和 Auto-ID。

宏关闭时不编译 `auto_id.cpp/runtime.cpp`，不导出 Mailbox，也没有周期调用开销。

## 应用接口与调用顺序

Acquisition 初始化后初始化 Runtime：

```cpp
acquisition::init();
auto_id::init(g_acq_write_count);
```

每个 1 kHz 控制周期调用一次：

```cpp
const bool preparation_ready = std::abs(pitch) <= pitch_tolerance &&
                               std::abs(gyro_pitch) <= pitch_rate_tolerance;
const auto experiment = auto_id::update({now_ms, g_acq_write_count, arm_count, total_yaw,
    configuration_allowed, run_allowed, preparation_ready});

input.yaw_reference_override = experiment.reference_override;
input.yaw_reference = experiment.reference_position;
const auto output = control.update(input);
acquisition::record({static_cast<float>(output.lower.yaw_cur), input.gyro_yaw});
```

`arm_count` 是本地遥控解锁事件的累计计数，避免单周期脉冲被 latest-value 传递漏掉。解锁后应用先
覆盖 Yaw 参考以保持启动角，并把 Pitch 闭环参考设为 0；Pitch 角度进入 0.01 rad、角速度进入
0.05 rad/s 后，Runtime 才锁存 `start_write_count` 并开始 baseline 和实验计时。准备期间 Mailbox
仍显示 `configured`，不发布尚未开始的数据区间。
`configuration_allowed` 只在控制器未解锁、输出为 Relax 且执行器命令为零时成立。
`run_allowed` 复用当前遥控、IMU、下位机和 Pitch 在线条件；任一条件失效会停止实验。

返回值含义：

- 正常/仅配置：`reference_override=false`；
- 本地解锁后的 Pitch 准备阶段：`reference_override=true`、`running=false`，保持启动 Yaw；
- Running：`reference_override=true`、`running=true`，参考为启动位置加 Chirp 偏移；
- Finished：`reference_override=true`、`running=false`，持续保持启动位置；
- Stopped/Fault：不再覆盖参考，现有控制器按自身失能和故障逻辑处理。

`big_head` 将覆盖值接在现有 Yaw 位置外环之前，最终电流仍经过原控制器、电流限幅和设备保护。
覆盖期间同时关闭摩擦轮/发射状态。历史 `smc_debug` 正弦路径保持禁用，实验固件只有一个 Yaw
激励源。

## 状态机

为兼容已经发布的状态数值，新增 `configured` 使用数值 5：

| 数值 | 状态 | 含义 |
|---:|---|---|
| 0 | `idle` | 上电且尚未配置 |
| 1 | `running` | 正在运行，包含 baseline |
| 2 | `finished` | 正常完成并保持启动位置 |
| 3 | `stopped` | 本地停止或运行许可失效 |
| 4 | `fault` | 参数以外的运行异常 |
| 5 | `configured` | 配置已 ACK，等待本地解锁，或正在等待 Pitch 归零 |

主流程为 `idle/finished/stopped/fault -> configured -> running -> finished`。Configure 不启动电机；
Running 时新 Request 返回 `busy`；Finished 后必须重新 Configure，下一次本地启动会重新捕获位置。

## Mailbox ABI 2

固件导出：

- `g_auto_id_request`：Studio 写、MCU 读，44 B；
- `g_auto_id_status`：MCU 写、Studio 读，32 B。

整数和 IEEE-754 `float` 均为 Cortex-M7 小端格式。Request 固定布局：

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 0 | `uint32_t` | `abi_version`，必须为 2 |
| 4 | `uint32_t` | `waveform`，Chirp=0 |
| 8 | `float` | `duration_s` |
| 12 | `float` | `baseline_ratio` |
| 16 | `float` | `fade_ratio` |
| 20 | `float` | `start_frequency_hz` |
| 24 | `float` | `end_frequency_hz` |
| 28 | `float` | `amplitude_limit`，rad |
| 32 | `float` | `velocity_limit`，rad/s |
| 36 | `float` | `acceleration_limit`，rad/s² |
| 40 | `uint32_t` | `request_id`，最后提交，0 表示无请求 |

`hold_position` 由 MCU 在本地启动时捕获，不在 Request 中；Auto-ID 不直接控制电流，因此没有
`command_limit`。Studio 用一次完整的 44 B `writeMemory` 提交，不重复执行相同非零 Request ID。

Status 保持 32 B：

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 0 | `uint32_t` | `publish_sequence` |
| 4 | `uint32_t` | `abi_version` |
| 8 | `uint32_t` | `ack_request_id` |
| 12 | `uint32_t` | `state` |
| 16 | `uint32_t` | `result` |
| 20 | `float` | `elapsed_s` |
| 24 | `uint32_t` | `start_write_count` |
| 28 | `uint32_t` | `end_write_count` |

Status 只在 ACK、state、result、start/end count 改变时发布。`elapsed_s` 仅是该事件的快照，不是
实时计时器。发布时先写奇数序列、写屏障和内容，最后写偶数序列；Studio 采用序列双读获得一致快照。

## Acquisition、内存与 Cache

Runtime 在本地启动周期、`acquisition::record()` 之前锁存 `start_write_count`，因此它指向第一帧
实验数据；完成或停止时在本周期记录前锁存 `end_write_count`。区间包含 baseline，不重置全局计数，
并按 `uint32_t` 模运算支持回绕。

采集仍只有一个生产者和一个 Ring Buffer，双通道保持：

- Channel 0：实际 `yaw_current_cmd`；
- Channel 1：实际 `gyro_yaw`；
- 12 B/frame，2048 frames，Ring 实际占用 24 KiB。

`.auto_id_mailbox` 与 `.acq_control` 位于现有 64 KiB `ACQ_RAM` 的 Non-cacheable、Non-bufferable
区域，Ring 的 32 KiB 预算不变。Section 为 `NOLOAD`，所以 `init()` 会清零 Request 提交字段并完整
发布初始 Status。不要修改当前 MPU 或关闭全局 D-Cache。

当前构建的地址仅用于核对，不属于 ABI：Request `0x24048020`/44 B，Status `0x24048060`/32 B；
Studio 必须始终从所选 ELF 解析符号。

## 测试与实机边界

```powershell
cmake -S tools/auto_id/tests -B build/auto_id_tests -G Ninja
cmake --build build/auto_id_tests
ctest --test-dir build/auto_id_tests --output-on-failure

cmake -S applications/big_head/tests -B build/big_head_tests -G Ninja
cmake --build build/big_head_tests
```

测试覆盖原版 Chirp 数学输出、baseline/fade/变幅、配置不启动、累计本地启动事件、位置捕获、
完成保持、重复/忙请求、非法配置、本地停止、事件驱动发布、采集边界和计数回绕。这些是主机测试；
固件构建成功也不代表 DAP、执行器运动或 CSV 完整性已经在实机重新验证。

首次实机测试必须架空或使用非发射台架，清空运动范围，保持本地急停/Relax 可用，并从很小的
幅值、速度和加速度上限开始。

## 迁移到其他工程

迁移时复制 `excitation.hpp`、`auto_id.hpp/.cpp`、`mailbox.hpp`、`runtime.hpp/.cpp`：

1. 在 CMake 中仅于 `ENABLE_AUTO_ID` 时加入 `auto_id.cpp`、`runtime.cpp` 和 include 路径；
2. 保持 Auto-ID 对 Acquisition 的构建依赖以及测试生产者互斥；
3. 把 `.auto_id_mailbox` 放入现有 Non-cacheable Acquisition 控制区并保留 linker 边界断言；
4. 在 Acquisition 初始化后调用 `auto_id::init()`；
5. 每周期映射本地累计启动事件、位置反馈、配置许可和运行许可；
6. 在目标轴的原位置参考生成点选择 Runtime 输出，并保持原控制器和保护链；
7. 在唯一的 `acquisition::record()` 前调用 Runtime；
8. 用 map/nm 核对四个 Acquisition 符号和两个 Mailbox 符号。

增加 Step 或 PRBS 时，需要同步扩展 `excitation.hpp`、`experiment_config`、Mailbox 尾部、ABI 版本、
Studio 编解码和两端测试，不能只开放枚举值。
