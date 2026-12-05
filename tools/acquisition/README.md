# PNX 高速采集模块

## 模块介绍

该模块在 MCU 的周期任务内部完成同步采样，将 DWT 时间戳和多个 `float32` 通道写入
RAM Ring Buffer，再由 PNX Studio 通过现有调试会话批量执行 DAP `readMemory`。这种方式
避免了 PC 逐变量轮询造成的通道时间不一致，也不需要串口实时发送数据。

Studio 普通 CSV Recorder 面向一般变量观察，由 Studio 分别读取所选变量；本模块则由 MCU
确定采样时刻和通道组合，适合 1000 Hz 同周期数据记录。模块只负责采样存储和协议发布，
不负责控制算法、实验激励、线程调度、文件写入或 Overflow 恢复。PC 端消费与 CSV 输出由
PNX Studio 负责。

## 文件结构与依赖

- `acquisition.hpp`：编译期通道数、帧类型、容量计算、类型安全的采样类型和公共接口。
- `acquisition.cpp`：Ring Buffer、四个 ELF 符号、DWT 时间戳读取及发布顺序。
- `CMakeLists.txt`：仅在 `ENABLE_ACQUISITION=ON` 时加入源码和头文件路径。
- `README.md`：协议、接入和迁移说明。

模块不依赖 ThreadX、TaskDebug 或 big_head 控制器。当前唯一平台接口是
`bsp_dwt.hpp` 中的 `bsp::dwt::cycles32()` 和 `bsp::dwt::state.cpu_freq_hz`。头文件和协议逻辑
可直接迁移；如果目标工程没有相同的 DWT BSP，只需适配这两个调用。Linker Section 和 MPU
配置属于板级适配，不能仅复制本目录后省略。

## 使用方法

### 启用、通道数量和初始化

CMake 配置项如下：

```text
ENABLE_ACQUISITION=ON
ACQUISITION_CHANNEL_COUNT=2
```

关闭 `ENABLE_ACQUISITION` 时不编译 `acquisition.cpp`，不产生 `g_acq_*` Buffer 或控制字段，
应用中的初始化、DWT 读取和记录调用也会在预处理阶段移除。当前 Linker Script 仍为
`ACQ_RAM` 保留 64 KiB 地址空间；若正式版本需要归还这段通用 RAM，必须同时恢复 RAM_D1
长度、删除 `ACQ_RAM`/采集 Section，并移除对应 MPU 配置，避免区域重叠。

在 DWT 初始化成功后、任何生产者开始运行前调用：

```cpp
acquisition::init();
```

周期任务使用固定长度采样类型记录：

```cpp
acquisition::record({channel_0, channel_1});
```

修改记录变量只需替换调用点的值和 Studio 通道名。使用不同通道数时修改
`ACQUISITION_CHANNEL_COUNT`，重新编译 MCU 和 ELF，并让 Studio 重新读取
`g_acq_channel_count`。big_head 当前集成通过 `static_assert` 固定为两个业务通道，改变通道
数时需要同步修改该调用。

Ring Buffer 只允许一个生产者。正式模式由 `control_entry` 写入；测试模式由 TaskDebug 写入，
两者通过编译条件互斥。不能从另一个线程、ISR 或回调同时调用 `record()`。

- 正式采集：`ENABLE_ACQUISITION=ON`、`ENABLE_ACQUISITION_TEST=OFF`，TaskDebug 可独立选择。
- 测试生产者：三个 `ENABLE_ACQUISITION`、`ENABLE_TASK_DEBUG`、
  `ENABLE_ACQUISITION_TEST` 均为 `ON`；此时控制线程记录调用被编译排除。

当前 `control_entry` 在一次 `control.update(input)` 完成后记录一次：

```cpp
acquisition::record({static_cast<float>(output.lower.yaw_cur), input.gyro_yaw});
```

- Channel 0 是发送给下位机的 Yaw 控制指令 `output.lower.yaw_cur`，单位为现有协议的指令值；
  它不是测量电流，也没有在采集模块中换算为安培。
- Channel 1 是本周期 IMU 姿态快照换算得到的 Yaw 欧拉角速度 `input.gyro_yaw`，单位 `rad/s`。

控制线程周期为 1 ms，因此标称记录频率为 1000 Hz。调用位于控制线程内部，不跨线程读取
这些局部业务数据；每个控制循环最多调用一次。

## 内存与协议

每帧均为小端布局：

```text
uint32_t DWT_timestamp
float32  channels[channel_count]
```

帧内不含 sequence。容量计算为：

```text
frame_size     = 4 + 4 * channel_count
maximum_frames = floor(32768 / frame_size)
capacity       = 不大于 maximum_frames 的最大 2 的整数次幂
slot           = write_count & (capacity - 1)
```

双通道时为 12 B/frame、2048 frames，`g_acq_ring` 实际占用 24576 B；32 KiB 是 Buffer
预算，剩余空间不存放帧。控制字段固定放在预算之后。模块导出：

- `g_acq_ring`
- `g_acq_write_count`
- `g_acq_channel_count`
- `g_acq_timestamp_frequency`

Ring 和控制字段分别放在 `.acq_ring`、`.acq_control`，使用 `used` 和 Linker `KEEP` 防止
链接器 GC。当前 H723 将 `0x24040000..0x2404ffff` 配置为独立 `ACQ_RAM`；Ring 起始地址
为 `0x24040000`，控制字段从 `0x24048000` 开始。

板级启动代码在启用采集时，将整个 64 KiB 区域配置为 Normal、Non-cacheable、
Non-bufferable、Non-shareable、Execute-never，然后才开启 D-Cache。全局 D-Cache 保持开启，
现有 DMA Buffer 属性不变。迁移时必须检查 MPU Region 编号、对齐和地址冲突。

`record()` 在函数入口读取原始 `DWT->CYCCNT`，其频率通过
`g_acq_timestamp_frequency` 发布。32 位时间戳允许自然回绕，Studio 使用模 `uint32_t`
差值重建时间轴。写入顺序为：写时间戳和全部通道、执行 DMB、更新 `write_count`、再次
执行 DMB。PC 不向 MCU 写消费指针。

## PNX Studio 使用方法

保持执行器失能并加载与固件一致的 ELF，然后使用：

- Protocol Mode：`Compact float channels + DWT timestamp`
  (`float-channels-dwt-compact`，无帧内 sequence)
- Channel 0：`yaw_current_cmd`
- Channel 1：`gyro_yaw`
- Sample Rate：`1000 Hz`
- Batch Size：`1024`
- Poll Period：`10 ms`

选择四个默认 `g_acq_*` ELF 符号后开始记录。CSV 中的 `sequence` 由 Studio 的
`read_cursor` 推算，并不是 MCU 帧字段。`timestamp_cycles` 是原始 DWT 计数；`time_s` 是
Studio 根据该计数和频率重建的时间轴。

## 已有性能测试基线

以下结果来自重构前的测试，不代表本次重构后已经重新完成实机测量，也不代表 DAP 的最大
理论带宽：

- DAP 数据块读取带宽：约 23.03 KB/s。
- 16 B/frame 版本已验证的有效采集能力：约 15.97 KB/s。
- 当前 12 B/frame、1000 Hz 双通道的标称带宽需求：12 KB/s。
- 当前 Ring 实际占用：24 KiB。
- 空 Ring 到完全覆盖的理论抗阻塞时间：2.048 s。
- Phase 1 测试生产者执行耗时：约 0.256 μs。

## 迁移至 omni 或其他工程

1. 复制 `tools/acquisition/acquisition.hpp`、`acquisition.cpp` 和本 README；按目标构建系统
   接入源码和 include 路径。
2. 增加 `ENABLE_ACQUISITION` 和 `ACQUISITION_CHANNEL_COUNT` 编译定义，关闭时排除源文件和
   所有调用点。
3. 复制或等价实现 `.acq_ring`、`.acq_control`、`ACQ_RAM` 和 Linker 断言，重新检查目标
   SRAM 分区，禁止与普通 RAM、DMA 或其他 NOLOAD 区域重叠。
4. 在开启 D-Cache 前为完整采集区域配置 Non-cacheable MPU 属性，不要关闭全局 D-Cache。
5. 确保目标工程先初始化 DWT；若 BSP API 不同，适配 `acquisition.cpp` 中时间戳读取和频率
   获取两处代码。
6. 在生产者启动前调用 `acquisition::init()`，并在唯一的周期生产者中调用 `record()`。
7. 用 map、`arm-none-eabi-nm -S` 和 `objdump -h` 检查 SRAM 占用、四个符号地址、Ring 大小
   及 Section 对齐，再进行执行器失能条件下的实机 CSV 验证。

## 注意事项

- 采样时刻随生产任务调度存在抖动；以 DWT 时间戳和周期统计判断实际采样质量，不要仅依赖
  标称 1000 Hz。
- Studio 读取不及时会发生覆盖。Overflow 恢复会跳过旧样本，调试暂停超过约 2.048 s 也
  可能导致覆盖；暂停还会在 CSV 时间轴中形成真实停顿。
- DWT 和 `write_count` 都会 32 位回绕。正常回绕已支持，但相邻有效样本间隔超过半个 DWT
  周期时无法可靠判断方向。
- 不得把采集区改回 Cacheable 后仍依赖当前发布屏障；DMB 不会替代 D-Cache clean。
- 删除帧内 sequence 后，Studio 只能根据双读 `write_count`、覆盖窗口和读取游标判断完整性，
  不能再用每帧 sequence 独立识别槽内重复、乱序或错误内容。
