#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#ifndef ACQUISITION_CHANNEL_COUNT
#define ACQUISITION_CHANNEL_COUNT 2
#endif

namespace acquisition
{
inline constexpr std::size_t ring_bytes = 32U * 1024U;
inline constexpr std::size_t channel_count = ACQUISITION_CHANNEL_COUNT;

constexpr std::size_t power_of_two_capacity(std::size_t maximum) noexcept
{
    std::size_t value = 1U;
    while (value <= maximum / 2U)
    {
        value *= 2U;
    }
    return value;
}

struct frame
{
    std::uint32_t timestamp;
    float channels[channel_count];
};

using sample = std::array<float, channel_count>;

inline constexpr std::size_t capacity = power_of_two_capacity(ring_bytes / sizeof(frame));

static_assert(channel_count > 0U, "Acquisition requires at least one channel");
static_assert(sizeof(frame) == 4U + 4U * channel_count, "Unexpected acquisition frame padding");
static_assert(capacity >= 2U, "Acquisition frame is too large for the ring");
static_assert((capacity & (capacity - 1U)) == 0U, "Acquisition capacity must be a power of two");

void init() noexcept;
void record(const sample& values) noexcept;
} // namespace acquisition

extern "C"
{
extern volatile acquisition::frame g_acq_ring[acquisition::capacity];
extern volatile std::uint32_t g_acq_write_count;
extern volatile std::uint32_t g_acq_channel_count;
extern volatile std::uint32_t g_acq_timestamp_frequency;
}
