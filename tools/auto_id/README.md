# Auto-ID Chirp 与 DAP Mailbox

## 模块职责

`tools/auto_id` 提供与业务无关的 Chirp 数学激励和实验状态机。模块不创建线程、不访问电机、
不修改控制输出，也不重复实现高速采集。第一版应用集成只在执行器本地失能时运行纯软件模型，
尚未把 `excitation_output::offset` 接入实际执行器。

当前 Chirp 保留原版行为：实验先等待 `duration_s * baseline_ratio`，随后按指数规律从起始频率
扫到终止频率；振幅同时受位置、角速度和角加速度上限约束，扫频首尾使用半余弦渐入渐出。
达到总时长后输出归零并进入 `finished`。

## 文件与依赖

- `excitation.hpp`：波形枚举、Chirp 配置、校验和纯数学求值。
- `auto_id.hpp/.cpp`：实验配置、状态机、开始、停止、完成和异常退出。
- `mailbox.hpp`：DAP 共享内存 ABI 与两个 ELF 符号声明。
- `applications/big_head/src/auto_id_adapter.hpp/.cpp`：big_head 的本地安全仲裁、Mailbox
  处理和 Acquisition 区间管理。
- `tests/auto_id_test.cpp`：Chirp 原版公式和状态机测试。
- `applications/big_head/tests/auto_id_adapter_test.cpp`：Mailbox、重复请求、非法配置和区间测试。

依赖方向为 `big_head adapter -> auto_id + acquisition`。`tools/auto_id` 不依赖 ThreadX、
Acquisition、具体控制器或视觉协议。

## 构建

Auto-ID 使用已有的 `ENABLE_AUTO_ID`，并强制依赖 `ENABLE_ACQUISITION`。它不能与
`ENABLE_ACQUISITION_TEST` 同时开启，避免 TaskDebug 和控制线程同时写一个 Ring Buffer。

```powershell
cmake --preset h723_auto_id
cmake --build --preset h723_auto_id
```

默认 `h723_mc02` 关闭 Auto-ID 和 Acquisition。宏关闭时不编译适配器与 Auto-ID 源文件，
不导出 Mailbox，也不产生周期调用。

## 实验配置与状态机

所有 Chirp 参数都来自运行时 `mailbox_request`，无需为修改起止频率、时长、幅值、
`baseline_ratio` 或 `fade_ratio` 重新编译固件。配置校验拒绝非有限数、非正时长/频率/上限、
不在 `[0, 1)` 的 baseline 比例和不在 `[0, 0.5]` 的 fade 比例。Step 和 PRBS 仅保留枚举，
当前返回 `unsupported_waveform`。

状态数值固定如下：

| 数值 | 状态 | 含义 |
|---:|---|---|
| 0 | `idle` | 上电或成功配置后的静止状态 |
| 1 | `running` | 正在计算 Chirp，包括 baseline |
| 2 | `finished` | 达到配置总时长 |
| 3 | `stopped` | 本地停止或执行器不再失能 |
| 4 | `fault` | 设备、限位或时间异常 |

结果数值依次为：`ok=0`、`busy=1`、`invalid_state=2`、`not_configured=3`、
`invalid_config=4`、`unsupported_waveform=5`、`not_ready=6`、`not_running=7`、
`unsafe=8`、`local_stop=9`、`invalid_time=10`、`internal_error=11`。

## DAP Mailbox ABI

固件导出两个 C ELF 符号：

- `g_auto_id_request`：Studio 写、MCU 读，52 字节。
- `g_auto_id_status`：MCU 写、Studio 读，32 字节。

当前 `h723_auto_id` 构建经 `nm`/map 确认的地址分别为 `0x24048020` 和
`0x24048060`。地址是当前链接结果，不属于 ABI；Studio 仍必须每次从所加载的 ELF 解析。

ABI 版本为 1，所有整数和 IEEE-754 `float` 都按 Cortex-M7 小端格式存放。Request 的固定布局：

| 偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | `uint32_t` | `abi_version` | 必须为 1 |
| 4 | `uint32_t` | `waveform` | Chirp=0，Step=1，PRBS=2 |
| 8 | `float` | `duration_s` | 总时长，包含 baseline |
| 12 | `float` | `baseline_ratio` | 零激励等待比例 |
| 16 | `float` | `fade_ratio` | 扫频段首尾渐变比例 |
| 20 | `float` | `start_frequency_hz` | 起始频率 |
| 24 | `float` | `end_frequency_hz` | 终止频率 |
| 28 | `float` | `amplitude_limit` | 位置偏移幅值上限 |
| 32 | `float` | `velocity_limit` | 角速度上限 |
| 36 | `float` | `acceleration_limit` | 角加速度上限 |
| 40 | `float` | `hold_position_rad` | 预留给后续业务适配器的保持位置 |
| 44 | `float` | `command_limit` | 预留给后续业务适配器的命令上限 |
| 48 | `uint32_t` | `request_id` | 提交字段，0 表示无请求 |

Studio 应在一个标准 DAP `writeMemory` 中写完整 52 字节，并让 `request_id` 位于最后四字节。
每次新请求使用不同的非零 ID。相同 ID 会被视为重复请求，不重新配置或重启实验。

Status 的固定布局：

| 偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | `uint32_t` | `publish_sequence` | 奇数表示 MCU 正在发布，偶数表示稳定 |
| 4 | `uint32_t` | `abi_version` | 当前为 1 |
| 8 | `uint32_t` | `ack_request_id` | MCU 已处理的最近请求 ID |
| 12 | `uint32_t` | `state` | 上表中的状态数值 |
| 16 | `uint32_t` | `result` | 上述结果数值 |
| 20 | `float` | `elapsed_s` | 最近一次关键状态发布时的经过时间快照 |
| 24 | `uint32_t` | `start_write_count` | 实验数据首帧的 Acquisition 计数 |
| 28 | `uint32_t` | `end_write_count` | 实验数据尾后计数 |

读取 Status 时先读 `publish_sequence`，再读完整 Status，最后重读序列号；只有两次相同且为
偶数时快照才有效。序列号允许 `uint32_t` 自然回绕。正常 `running` 期间序列号保持稳定，
Studio 不需要等待 1 kHz 写入间隙。

## 请求与所有权规则

1. Studio 由 ELF 解析两个符号地址，不硬编码地址。
2. 仅在实验未运行、控制器确认执行器本地失能的准备阶段写一次 Request。
3. DAP 标准写可能短暂停核，因此禁止在实验运行期间写 Request；运行期只读取 Status 和
   Acquisition。
4. MCU 在上电初始化时把 `request_id` 清零，之后 Studio 拥有 Request，MCU 只读取。
5. MCU 拥有 Status。Studio 不写 Status，也不写 Acquisition 消费指针。
6. 新请求到达时，适配器先检查 ABI、执行器失能和配置，再由本地控制周期启动实验。
7. 运行中提交另一个 ID 会被确认并返回 `busy`，不会替换当前实验。
8. 运行期间一旦现有控制输出不再处于完整失能条件，实验进入 `stopped/local_stop`。

当前适配器的“执行器失能”同时要求：控制器未 armed、模式为 relax、pitch 电流和 yaw 电流
命令为零、摩擦轮未使能。远端字段不能伪造这些本地条件。本阶段没有激励接管，因此硬件限位
仍完全由现有控制器负责。

## 内存、Cache 与发布一致性

`g_auto_id_request` 和 `g_auto_id_status` 位于 linker 的 `.auto_id_mailbox`，处于
`ACQ_RAM`（`0x24040000`，64 KiB）的控制半区。Ring Buffer 仍只使用前 32 KiB 协议预算；
Mailbox 不占用这 32 KiB，也不改变采集帧协议。

H723 MPU 在启用 D-Cache 前把整个 ACQ_RAM 配成 Non-cacheable、Non-bufferable，因此 DAP、
MCU 和采集数据之间不需要 Cache clean/invalidate，也不影响现有 DMA 区域。两个 Mailbox
符号各自 32 字节对齐，链接脚本保留 section 并检查其末地址不越过 ACQ_RAM。该 section 为
`NOLOAD`，所以适配器显式初始化 Request 提交字段和完整 Status。

Status 采用事件驱动发布：仅当 request ACK、state、result、`start_write_count` 或
`end_write_count` 变化时更新共享内存。`experiment.update()` 仍在每个 1 kHz 控制周期执行，
但单独的 `elapsed_s` 推进不会触发发布；它只随下一次关键事件写入，因此是快照值，不是实时
计时器。

每次事件的发布顺序是：写奇数序列号、内存屏障、写内容、内存屏障、写偶数序列号。Request
不使用 CRC 或 Magic；一致性依赖“准备阶段停核运行一次完整 DAP 写、request_id 最后提交”
的约束。

## Acquisition 区间

控制线程每周期先更新适配器，随后调用现有的唯一一次 `acquisition::record()`。因此成功启动时
记录的 `start_write_count` 指向该周期即将写入的第一帧；结束时在当前周期记录之前锁存
`end_write_count`。完整实验数据为半开区间：

```text
[start_write_count, end_write_count)
```

区间包含 baseline，不重置全局 `g_acq_write_count`，计数差值按 `uint32_t` 模运算解释。
运行期间 `end_write_count` 尚未最终锁存；实验结束后才表示稳定尾后位置。如果实验未成功
启动，起止计数相等。当前双通道仍由原采集点记录
`yaw_current_cmd` 和 `gyro_yaw`；Auto-ID 没有新增生产者或修改 DWT 帧格式。

## 当前 big_head 接入边界

`app_start()` 在 `acquisition::init()` 后初始化适配器。1 kHz `control_entry` 在已有
`control.update()` 之后、Acquisition 记录之前调用适配器。适配器只计算并丢弃 Chirp 输出，
不会修改 `control_output`、电机命令、变量单位或原控制顺序。实机验证前仍须保持执行器失能。

这意味着本阶段可以验证 Mailbox、状态机、数学波形与数据区间，但不能据此声称执行器激励、
闭环安全或重构后的 DAP 性能已经实机验证。

## 测试

```powershell
cmake -S tools/auto_id/tests -B build/auto_id_tests -G Ninja
cmake --build build/auto_id_tests
ctest --test-dir build/auto_id_tests --output-on-failure

cmake -S applications/big_head/tests -B build/big_head_tests -G Ninja
cmake --build build/big_head_tests
ctest --test-dir build/big_head_tests -R auto_id_adapter_test --output-on-failure
```

测试覆盖原版 Chirp 输出对比、baseline/fade/变幅、配置与启动、重复 ID、运行中请求、非法
配置、本地失能、完成/中止和 `[start, end)` 区间，并确认稳定运行时序列号不变化、关键状态
变化时才发布。这些是主机纯软件测试，不等同实机测试。

## 迁移与后续扩展

迁移到其他工程时复制 `excitation.hpp`、`auto_id.hpp/.cpp`、`mailbox.hpp`，按目标业务重写
应用适配器；在 CMake 中加入源文件和 include 路径，声明 Auto-ID 对 Acquisition 的依赖；
在 linker 中把 `.auto_id_mailbox` 放到采集 Non-cacheable 控制区并保留边界检查；在唯一控制
周期中完成本地安全仲裁、状态更新和唯一一次采集记录。

增加 Step 或 PRBS 时，需要在 `excitation.hpp` 增加配置、校验和求值，在 `experiment_config`
与状态机中增加分派，在 `mailbox_request` 尾部扩展参数并提升 ABI 版本，同时更新 Studio、
ABI 表和确定性测试。不能只开放枚举值。
