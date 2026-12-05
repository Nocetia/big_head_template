# TaskDebug acquisition test producer

The reusable protocol implementation is documented in `tools/acquisition/README.md`. TaskDebug is
only an optional 1 kHz test producer and scheduler diagnostic. It has priority 15 and a 1024-byte
initial stack, below the existing application and service threads. When test mode is selected it
writes `{float(write_count), -float(write_count)}` through the normal acquisition API and does not
control any actuator.

## Builds

All options default to `OFF` in the normal build:

```text
ENABLE_TASK_DEBUG
ENABLE_ACQUISITION
ENABLE_ACQUISITION_TEST
```

Formal acquisition does not require TaskDebug. The test producer requires both formal acquisition
and TaskDebug; invalid combinations fail during CMake configuration and compilation. Use the
explicit hardware-test preset to enable all three:

```sh
cmake --preset h723_acquisition_test
cmake --build --preset h723_acquisition_test
```

The formal control-loop producer build is:

```sh
cmake --preset h723_acquisition
cmake --build --preset h723_acquisition
```

The normal disabled build is:

```sh
cmake --preset h723_mc02
cmake --build --preset h723_mc02
```

Disabling TaskDebug removes its thread control block and stack. Disabling formal acquisition
removes all four `g_acq_*` symbols and all producer calls. The H723 linker script still
reserves the final 64 KiB as `ACQ_RAM` even in a disabled build. To return that capacity to general
RAM, remove `.acq_ring`, `.acq_control`, and the related assertions, remove the `ACQ_RAM` memory
entry, and restore `RAM_D1` to 320 KiB. Keep those changes together so no region overlaps.

## Memory and Cache

`ACQ_RAM` occupies `0x24040000..0x2404ffff`. The ring has a 32 KiB memory budget and aligned control metadata use
`.acq_ring` and `.acq_control`; linker `KEEP` plus source-level `used` attributes preserve their
ELF symbols. With two channels, a frame is 12 bytes and the maximum power-of-two capacity is 2048,
so `g_acq_ring` occupies 24 KiB. The control fields remain at `0x24048000`, immediately after the
fixed 32 KiB Buffer budget. When the test is enabled, MPU region 7 configures the complete 64 KiB range before
D-Cache is enabled as normal, non-cacheable, non-bufferable, non-shareable, execute-never memory.
The existing DMA buffers remain in cacheable `RAM_D1` below `0x24040000` and retain their current
driver-managed Cache handling. Global D-Cache remains enabled.

The ring is `NOLOAD`. The application initializes `g_acq_write_count`, `g_acq_channel_count`, and
`g_acq_timestamp_frequency` after DWT initialization and before starting producer threads; stale
ring contents are intentionally ignored by Studio. The existing BSP owns and initializes DWT. Each sample records the current `CYCCNT`,
writes both float channels, executes DMB, then publishes `g_acq_write_count` and executes a second
DMB.

## DAP diagnostics

Read `g_task_debug_diagnostics` while the MCU is running. It contains TaskDebug run and deadline
miss counts, minimum/maximum start intervals, maximum producer execution time, and CPU frequency.
Timing values are DWT CPU cycles; convert with `seconds = cycles / cpu_frequency_hz`. The minimum
interval remains `UINT32_MAX` until the second run. `g_acq_write_count` is the producer position.

## PNX Studio 60-second test

1. Keep all actuators disabled, build `h723_acquisition_test`, flash its ELF, and leave the MCU
   running. Do not pause, reset, flash, or write target/peripheral memory during capture.
2. Connect PNX Studio in Debug or Monitor mode and open **High-speed Acquisition**.
3. Select `g_acq_ring`, `g_acq_write_count`, `g_acq_channel_count`, and
   `g_acq_timestamp_frequency` from the same ELF. Confirm their addresses with the map or
   `arm-none-eabi-nm`; all must be inside `0x24040000..0x2404ffff`.
4. Select **Compact float channels + DWT timestamp** (`float-channels-dwt-compact`), configure
   channel names such as `sequence_float` and `negative_sequence_float`, nominal sample rate `1000`,
   batch size `1024`, and poll period `10 ms`.
5. Choose a local CSV path, start, run for at least 60 seconds, then stop.
6. Expect roughly 60,000 rows and a nominal target payload rate of 12000 B/s, allowing for manual
   start/stop timing. Studio overflow and discarded-batch counters must remain zero.
7. Independently verify consecutive CSV sequence values advance by one modulo `uint32_t`, DWT
   deltas match the expected 1 ms period, and both float channels match the sequence. CSV sequence
   is inferred by Studio from its read cursor; it is not stored in the MCU frame. Record probe, SWD
   clock, ELF identity, duration, row count, Studio counters, and `g_task_debug_diagnostics`.

A successful build and static ELF inspection are not a hardware or CSV integrity result.

## Moving to omni

Copy `tools/acquisition/acquisition.hpp/.cpp`, plus the `.acq_ring`/`.acq_control` linker sections.
Adapt the destination linker memory layout and MPU region number/base so the 64 KiB region is free,
aligned, and non-cacheable. Copy `task_debug.hpp/.cpp` if omni also uses ThreadX, then adapt only its
application config include, priority, stack size, start hook, and periodic scheduling constants.
Recreate the two CMake options/definitions and keep the compile-time dependency check. Recheck the
destination tick rate, DWT initialization, all MPU regions, DMA areas, map, and ELF symbol addresses.
