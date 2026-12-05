#include "task_debug.hpp"

#if ENABLE_TASK_DEBUG

#include "big_head_config.hpp"
#include "bsp_dwt.hpp"
#include "tx_api.h"

#if ENABLE_ACQUISITION_TEST
#include "acquisition.hpp"
#endif

#include <cstdint>

extern "C"
{
__attribute__((used)) volatile task_debug::diagnostics g_task_debug_diagnostics;
}

namespace task_debug
{
namespace
{
namespace cfg = big_head::config;

static_assert(TX_TIMER_TICKS_PER_SECOND == 1000, "TaskDebug requires a 1 kHz ThreadX tick");
static_assert(cfg::task_debug_period_ticks == 1, "TaskDebug requires a 1 ms period");
static_assert(cfg::task_debug_priority > cfg::usb_priority,
    "TaskDebug must be lower priority than the application threads");
static_assert(cfg::task_debug_priority < TX_MAX_PRIORITIES, "Invalid TaskDebug priority");
#if ENABLE_ACQUISITION_TEST
static_assert(acquisition::channel_count == 2U,
    "The acquisition test producer requires two channels");
#endif

TX_THREAD thread;
alignas(8) std::uint8_t stack[cfg::task_debug_stack_size];

void entry(ULONG)
{
    g_task_debug_diagnostics.run_count = 0;
    g_task_debug_diagnostics.deadline_miss_count = 0;
    g_task_debug_diagnostics.minimum_interval_cycles = UINT32_MAX;
    g_task_debug_diagnostics.maximum_interval_cycles = 0;
    g_task_debug_diagnostics.maximum_producer_cycles = 0;
    g_task_debug_diagnostics.cpu_frequency_hz = bsp::dwt::state.cpu_freq_hz;

    std::uint32_t previous_start = 0;
    ULONG deadline = tx_time_get();
    for (;;)
    {
        const std::uint32_t started = bsp::dwt::cycles32();
        if (g_task_debug_diagnostics.run_count != 0)
        {
            const std::uint32_t interval = started - previous_start;
            if (interval < g_task_debug_diagnostics.minimum_interval_cycles)
            {
                g_task_debug_diagnostics.minimum_interval_cycles = interval;
            }
            if (interval > g_task_debug_diagnostics.maximum_interval_cycles)
            {
                g_task_debug_diagnostics.maximum_interval_cycles = interval;
            }
        }
        previous_start = started;
        ++g_task_debug_diagnostics.run_count;

#if ENABLE_ACQUISITION_TEST
        const std::uint32_t producer_started = bsp::dwt::cycles32();
        const float sequence = static_cast<float>(g_acq_write_count);
        acquisition::record({sequence, -sequence});
        const std::uint32_t producer_cycles = bsp::dwt::cycles32() - producer_started;
        if (producer_cycles > g_task_debug_diagnostics.maximum_producer_cycles)
        {
            g_task_debug_diagnostics.maximum_producer_cycles = producer_cycles;
        }
#endif

        deadline += cfg::task_debug_period_ticks;
        const auto remaining = static_cast<std::int32_t>(deadline - tx_time_get());
        if (remaining > 0)
        {
            tx_thread_sleep(static_cast<ULONG>(remaining));
        }
        else
        {
            ++g_task_debug_diagnostics.deadline_miss_count;
            tx_thread_sleep(1);
            deadline = tx_time_get();
        }
    }
}
} // namespace

bool start() noexcept
{
    return tx_thread_create(&thread, const_cast<CHAR*>("TaskDebug"), entry, 0, stack,
               sizeof(stack), cfg::task_debug_priority, cfg::task_debug_priority,
               TX_NO_TIME_SLICE, TX_AUTO_START) == TX_SUCCESS;
}
} // namespace task_debug

#endif
