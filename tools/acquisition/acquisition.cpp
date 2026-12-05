#include "acquisition.hpp"

#include "bsp_dwt.hpp"

extern "C"
{
__attribute__((section(".acq_ring"), aligned(32), used))
volatile acquisition::frame g_acq_ring[acquisition::capacity];

__attribute__((section(".acq_control"), aligned(32), used))
volatile std::uint32_t g_acq_write_count;

__attribute__((section(".acq_control"), used))
volatile std::uint32_t g_acq_channel_count;

__attribute__((section(".acq_control"), used))
volatile std::uint32_t g_acq_timestamp_frequency;
}

namespace acquisition
{
void init() noexcept
{
    g_acq_write_count = 0U;
    g_acq_channel_count = static_cast<std::uint32_t>(channel_count);
    g_acq_timestamp_frequency = bsp::dwt::state.cpu_freq_hz;
    __asm volatile("dmb 0xF" ::: "memory");
}

void record(const sample& values) noexcept
{
    const std::uint32_t write_count = g_acq_write_count;
    volatile frame& destination = g_acq_ring[write_count & (capacity - 1U)];
    destination.timestamp = bsp::dwt::cycles32();
    for (std::size_t channel = 0; channel < channel_count; ++channel)
    {
        destination.channels[channel] = values[channel];
    }

    // Publish only after the debugger-visible frame is complete.
    __asm volatile("dmb 0xF" ::: "memory");
    g_acq_write_count = write_count + 1U;
    __asm volatile("dmb 0xF" ::: "memory");
}
} // namespace acquisition
