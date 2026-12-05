#pragma once

#include "excitation.hpp"

#include <cstdint>

namespace auto_id
{
inline constexpr std::uint16_t protocol_version = 1U;

enum class command : std::uint8_t
{
    query_capabilities = 1,
    configure = 2,
    query_status = 3,
    start = 4,
    stop = 5,
};

enum class state : std::uint8_t
{
    idle = 0,
    running = 1,
    finished = 2,
    stopped = 3,
    fault = 4,
};

enum class result : std::uint8_t
{
    ok = 0,
    busy = 1,
    invalid_state = 2,
    not_configured = 3,
    invalid_config = 4,
    unsupported_waveform = 5,
    not_ready = 6,
    not_running = 7,
    unsafe = 8,
    local_stop = 9,
    invalid_time = 10,
    internal_error = 11,
};

struct safety_state
{
    bool device_ready = false;
    bool within_limits = false;
    bool local_stop = true;
};

struct experiment_config
{
    waveform signal = waveform::chirp;
    chirp_config chirp{};
    float hold_position_rad = 0.0f;
    float command_limit = 25000.0f;
};

struct experiment_status
{
    state current = state::idle;
    result last_result = result::ok;
    float elapsed_s = 0.0f;
    std::uint32_t run_count = 0U;
    bool configured = false;
};

struct capability_info
{
    std::uint16_t version;
    std::uint32_t waveform_mask;
    bool configuration_requires_idle;
    bool start_requires_local_safety;
    bool uses_acquisition;
};

constexpr capability_info capabilities() noexcept
{
    return {protocol_version, 1U << static_cast<std::uint8_t>(waveform::chirp), true, true, true};
}

class experiment
{
public:
    result configure(const experiment_config& config) noexcept;
    result reset() noexcept;
    result start(float now_s, const safety_state& safety) noexcept;
    result stop() noexcept;
    result finish() noexcept;
    void fail(result reason) noexcept;
    excitation_output update(float now_s, const safety_state& safety) noexcept;

    [[nodiscard]] const experiment_config& configuration() const noexcept;
    [[nodiscard]] experiment_status status() const noexcept;

private:
    experiment_config config_{};
    state state_ = state::idle;
    result last_result_ = result::ok;
    float start_time_s_ = 0.0f;
    float elapsed_s_ = 0.0f;
    std::uint32_t run_count_ = 0U;
    bool configured_ = false;
};
} // namespace auto_id
