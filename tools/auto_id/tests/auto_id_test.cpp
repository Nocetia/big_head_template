#include "auto_id.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace
{
struct reference_output
{
    float offset;
    float frequency;
    bool active;
    bool finished;
};

void check(bool condition, const char* message)
{
    if (!condition)
    {
        std::fprintf(stderr, "FAIL: %s\n", message);
        std::exit(1);
    }
}

reference_output original_chirp(const auto_id::chirp_config& config, float elapsed_s)
{
    constexpr float pi = 3.14159265358979323846f;
    if (elapsed_s < 0.0f)
    {
        return {0.0f, 0.0f, false, false};
    }
    if (elapsed_s >= config.duration_s)
    {
        return {0.0f, 0.0f, false, true};
    }

    const float buffer_time_s = config.baseline_ratio * config.duration_s;
    if (elapsed_s < buffer_time_s)
    {
        return {0.0f, 0.0f, true, false};
    }

    const float sweep_time_s = config.duration_s - buffer_time_s;
    const float sweep_time = elapsed_s - buffer_time_s;
    const float progress = std::clamp(sweep_time / sweep_time_s, 0.0f, 1.0f);
    const float frequency_ratio = config.end_frequency_hz / config.start_frequency_hz;
    const float frequency = config.start_frequency_hz * std::pow(frequency_ratio, progress);
    const float angular_frequency = 2.0f * pi * frequency;
    const float amplitude_by_velocity = config.velocity_limit / angular_frequency;
    const float amplitude_by_acceleration =
        config.acceleration_limit / (angular_frequency * angular_frequency);
    const float amplitude = std::min(
        config.amplitude_limit, std::min(amplitude_by_velocity, amplitude_by_acceleration));

    const float log_ratio = std::log(frequency_ratio);
    float phase;
    if (std::fabs(log_ratio) < 1.0e-6f)
    {
        phase = 2.0f * pi * config.start_frequency_hz * sweep_time;
    }
    else
    {
        phase = 2.0f * pi * config.start_frequency_hz * sweep_time_s / log_ratio *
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
    return {amplitude * envelope * std::sin(phase), frequency, true, false};
}

void compare_original()
{
    const auto_id::chirp_config config{};
    float max_offset_error = 0.0f;
    float max_frequency_error = 0.0f;
    for (int sample = -1; sample <= 40001; sample += 7)
    {
        const float elapsed_s = static_cast<float>(sample) * 0.001f;
        const auto expected = original_chirp(config, elapsed_s);
        const auto actual = auto_id::evaluate(config, elapsed_s);
        max_offset_error = std::max(max_offset_error, std::fabs(actual.offset - expected.offset));
        max_frequency_error =
            std::max(max_frequency_error, std::fabs(actual.frequency_hz - expected.frequency));
        check(actual.active == expected.active, "original active flag mismatch");
        check(actual.finished == expected.finished, "original finished flag mismatch");
    }
    check(max_offset_error <= 1.0e-7f, "original chirp offset mismatch");
    check(max_frequency_error <= 1.0e-6f, "original chirp frequency mismatch");
    std::printf("original comparison: max offset error %.9g, max frequency error %.9g\n",
        max_offset_error, max_frequency_error);
}

void test_waveform_shape()
{
    const auto_id::chirp_config config{};
    const auto baseline = auto_id::evaluate(config, 7.999f);
    check(baseline.active && baseline.offset == 0.0f && baseline.frequency_hz == 0.0f,
        "baseline must hold zero offset");

    const float sweep_duration = config.duration_s * (1.0f - config.baseline_ratio);
    const auto fade_in =
        auto_id::evaluate(config, config.duration_s * config.baseline_ratio + sweep_duration * 0.05f);
    const auto fade_out =
        auto_id::evaluate(config, config.duration_s * config.baseline_ratio + sweep_duration * 0.95f);
    check(std::fabs(fade_in.envelope - 0.5f) < 1.0e-5f, "fade-in envelope mismatch");
    check(std::fabs(fade_out.envelope - 0.5f) < 1.0e-5f, "fade-out envelope mismatch");

    const auto low = auto_id::evaluate(config, 8.0f);
    const auto high = auto_id::evaluate(config, 39.999f);
    check(std::fabs(low.amplitude - config.amplitude_limit) < 1.0e-6f,
        "low-frequency amplitude limit mismatch");
    check(high.amplitude < low.amplitude, "high-frequency dynamic limits must reduce amplitude");
}

void test_experiment_flow()
{
    auto_id::experiment experiment;
    check(experiment.status().current == auto_id::state::idle && !experiment.status().configured,
        "power-on state must be idle and unconfigured");
    check(experiment.start(1.0f, {true, true, false}) == auto_id::result::not_configured,
        "start must require configuration");

    auto_id::experiment_config config;
    check(experiment.configure(config) == auto_id::result::ok,
        "valid configuration must be accepted");
    check(experiment.status().current == auto_id::state::idle,
        "configuration must not start the experiment");
    check(experiment.start(1.0f, {false, true, false}) == auto_id::result::not_ready,
        "start must enforce local readiness");
    check(experiment.start(1.0f, {true, true, false}) == auto_id::result::ok,
        "ready experiment must start");
    check(experiment.update(1.5f, {true, true, false}).active,
        "running experiment must evaluate excitation");
    check(experiment.configure(config) == auto_id::result::busy,
        "running configuration must be rejected");
    const auto completed = experiment.update(41.0f, {true, true, false});
    check(completed.finished && experiment.status().current == auto_id::state::finished,
        "duration boundary must finish the experiment");
    check(experiment.start(42.0f, {true, true, false}) == auto_id::result::invalid_state,
        "finished experiment must not restart implicitly");

    check(experiment.reset() == auto_id::result::ok &&
              experiment.start(5.0f, {true, true, false}) == auto_id::result::ok,
        "finished experiment must reset and restart explicitly");
    (void)experiment.update(5.1f, {true, true, true});
    check(experiment.status().current == auto_id::state::stopped &&
              experiment.status().last_result == auto_id::result::local_stop,
        "local stop must stop the experiment");

    check(experiment.reset() == auto_id::result::ok &&
              experiment.start(10.0f, {true, true, false}) == auto_id::result::ok,
        "stopped experiment must reset and restart explicitly");
    (void)experiment.update(10.1f, {true, false, false});
    check(experiment.status().current == auto_id::state::fault &&
              experiment.status().last_result == auto_id::result::unsafe,
        "limit loss must fault the experiment");

    check(experiment.reset() == auto_id::result::ok &&
              experiment.start(20.0f, {true, true, false}) == auto_id::result::ok,
        "faulted experiment must reset and restart explicitly");
    (void)experiment.update(19.9f, {true, true, false});
    check(experiment.status().current == auto_id::state::fault &&
              experiment.status().last_result == auto_id::result::invalid_time,
        "backward time must fault the experiment");
}

void test_validation_and_capabilities()
{
    auto_id::experiment experiment;
    auto config = auto_id::experiment_config{};
    config.chirp.fade_ratio = 0.6f;
    check(experiment.configure(config) == auto_id::result::invalid_config,
        "invalid fade ratio must be rejected");
    config = {};
    config.command_limit = 0.0f;
    check(experiment.configure(config) == auto_id::result::invalid_config,
        "non-positive command limit must be rejected");
    config = {};
    config.signal = auto_id::waveform::step;
    check(experiment.configure(config) == auto_id::result::unsupported_waveform,
        "reserved waveform must not have a placeholder implementation");
    const auto capability = auto_id::capabilities();
    check(capability.version == auto_id::protocol_version && capability.waveform_mask == 1U &&
              capability.start_requires_local_safety && capability.uses_acquisition,
        "capability report mismatch");
}
} // namespace

int main()
{
    compare_original();
    test_waveform_shape();
    test_experiment_flow();
    test_validation_and_capabilities();
    std::puts("auto_id_test: PASS");
    return 0;
}
