#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace auto_id
{
enum class waveform : std::uint8_t
{
    chirp = 0,
    step = 1,
    prbs = 2,
};

struct chirp_config
{
    float duration_s = 40.0f;
    float baseline_ratio = 0.2f;
    float fade_ratio = 0.1f;
    float start_frequency_hz = 1.0f;
    float end_frequency_hz = 50.0f;
    float amplitude_limit = 0.05f;
    float velocity_limit = 1.7f;
    float acceleration_limit = 100.0f;
};

struct excitation_output
{
    float offset = 0.0f;
    float frequency_hz = 0.0f;
    float amplitude = 0.0f;
    float envelope = 0.0f;
    bool active = false;
    bool finished = false;
};

inline bool valid(const chirp_config& config) noexcept
{
    return std::isfinite(config.duration_s) && config.duration_s > 0.0f &&
           std::isfinite(config.baseline_ratio) && config.baseline_ratio >= 0.0f &&
           config.baseline_ratio < 1.0f && std::isfinite(config.fade_ratio) &&
           config.fade_ratio >= 0.0f && config.fade_ratio <= 0.5f &&
           std::isfinite(config.start_frequency_hz) && config.start_frequency_hz > 0.0f &&
           std::isfinite(config.end_frequency_hz) && config.end_frequency_hz > 0.0f &&
           std::isfinite(config.amplitude_limit) && config.amplitude_limit > 0.0f &&
           std::isfinite(config.velocity_limit) && config.velocity_limit > 0.0f &&
           std::isfinite(config.acceleration_limit) && config.acceleration_limit > 0.0f;
}

inline excitation_output evaluate(const chirp_config& config, float elapsed_s) noexcept
{
    constexpr float pi = 3.14159265358979323846f;
    if (elapsed_s < 0.0f || !std::isfinite(elapsed_s))
    {
        return {};
    }
    if (elapsed_s >= config.duration_s)
    {
        excitation_output result;
        result.finished = true;
        return result;
    }

    const float baseline_s = config.baseline_ratio * config.duration_s;
    if (elapsed_s < baseline_s)
    {
        excitation_output result;
        result.active = true;
        return result;
    }

    const float sweep_duration_s = config.duration_s - baseline_s;
    const float sweep_time_s = elapsed_s - baseline_s;
    const float progress = std::clamp(sweep_time_s / sweep_duration_s, 0.0f, 1.0f);
    const float frequency_ratio = config.end_frequency_hz / config.start_frequency_hz;
    const float frequency_hz =
        config.start_frequency_hz * std::pow(frequency_ratio, progress);
    const float angular_frequency = 2.0f * pi * frequency_hz;
    const float velocity_amplitude = config.velocity_limit / angular_frequency;
    const float acceleration_amplitude =
        config.acceleration_limit / (angular_frequency * angular_frequency);
    const float amplitude =
        std::min(config.amplitude_limit, std::min(velocity_amplitude, acceleration_amplitude));

    const float log_ratio = std::log(frequency_ratio);
    float phase = 0.0f;
    if (std::fabs(log_ratio) < 1.0e-6f)
    {
        phase = 2.0f * pi * config.start_frequency_hz * sweep_time_s;
    }
    else
    {
        phase = 2.0f * pi * config.start_frequency_hz * sweep_duration_s / log_ratio *
                (std::pow(frequency_ratio, progress) - 1.0f);
    }

    float envelope = 1.0f;
    if (progress < config.fade_ratio)
    {
        const float fade_progress = progress / config.fade_ratio;
        envelope = 0.5f * (1.0f - std::cos(pi * fade_progress));
    }
    else if (progress > 1.0f - config.fade_ratio)
    {
        const float fade_progress = (1.0f - progress) / config.fade_ratio;
        envelope = 0.5f * (1.0f - std::cos(pi * fade_progress));
    }

    return {amplitude * envelope * std::sin(phase), frequency_hz, amplitude, envelope, true,
        false};
}
} // namespace auto_id
