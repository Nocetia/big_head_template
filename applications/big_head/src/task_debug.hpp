#pragma once

#include <cstdint>

#ifndef ENABLE_TASK_DEBUG
#define ENABLE_TASK_DEBUG 0
#endif

#ifndef ENABLE_ACQUISITION_TEST
#define ENABLE_ACQUISITION_TEST 0
#endif

#ifndef ENABLE_ACQUISITION
#define ENABLE_ACQUISITION 0
#endif

#if ENABLE_ACQUISITION_TEST && (!ENABLE_TASK_DEBUG || !ENABLE_ACQUISITION)
#error "ENABLE_ACQUISITION_TEST requires ENABLE_TASK_DEBUG and ENABLE_ACQUISITION"
#endif

namespace task_debug
{
struct diagnostics
{
    std::uint32_t run_count;
    std::uint32_t deadline_miss_count;
    std::uint32_t minimum_interval_cycles;
    std::uint32_t maximum_interval_cycles;
    std::uint32_t maximum_producer_cycles;
    std::uint32_t cpu_frequency_hz;
};

bool start() noexcept;
} // namespace task_debug

extern "C" volatile task_debug::diagnostics g_task_debug_diagnostics;
