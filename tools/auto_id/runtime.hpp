#pragma once

#include <cstdint>

namespace auto_id
{
struct runtime_context
{
    std::uint32_t now_ms = 0U;
    std::uint32_t write_count = 0U;
    std::uint32_t start_event_count = 0U;
    float measured_position = 0.0f;
    bool configuration_allowed = false;
    bool run_allowed = false;
    bool preparation_ready = false;
};

struct runtime_output
{
    bool reference_override = false;
    bool running = false;
    float reference_position = 0.0f;
};

void init(std::uint32_t write_count, std::uint32_t start_event_count = 0U) noexcept;
runtime_output update(const runtime_context& context) noexcept;
} // namespace auto_id
