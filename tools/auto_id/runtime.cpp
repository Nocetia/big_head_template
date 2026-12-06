#include "runtime.hpp"

#include "auto_id.hpp"
#include "mailbox.hpp"

#include <atomic>
#include <cmath>

extern "C"
{
__attribute__((section(".auto_id_mailbox"), aligned(32), used))
volatile auto_id::mailbox_request g_auto_id_request;

__attribute__((section(".auto_id_mailbox"), aligned(32), used))
volatile auto_id::mailbox_status g_auto_id_status;
}

namespace auto_id
{
namespace
{
experiment active_experiment;
std::uint32_t acknowledged_request_id = 0U;
std::uint32_t observed_start_event_count = 0U;
std::uint32_t experiment_start_ms = 0U;
std::uint32_t start_write_count = 0U;
std::uint32_t end_write_count = 0U;
float hold_position = 0.0f;
float experiment_elapsed_s = 0.0f;
result reported_result = result::ok;
bool preparing = false;

void memory_barrier() noexcept
{
#if defined(__arm__) || defined(__thumb__)
    __asm volatile("dmb 0xF" ::: "memory");
#else
    std::atomic_signal_fence(std::memory_order_seq_cst);
#endif
}

experiment_config read_configuration() noexcept
{
    experiment_config config;
    config.signal = static_cast<waveform>(g_auto_id_request.waveform);
    config.chirp.duration_s = g_auto_id_request.duration_s;
    config.chirp.baseline_ratio = g_auto_id_request.baseline_ratio;
    config.chirp.fade_ratio = g_auto_id_request.fade_ratio;
    config.chirp.start_frequency_hz = g_auto_id_request.start_frequency_hz;
    config.chirp.end_frequency_hz = g_auto_id_request.end_frequency_hz;
    config.chirp.amplitude_limit = g_auto_id_request.amplitude_limit;
    config.chirp.velocity_limit = g_auto_id_request.velocity_limit;
    config.chirp.acceleration_limit = g_auto_id_request.acceleration_limit;
    return config;
}

void publish() noexcept
{
    const std::uint32_t odd_sequence = (g_auto_id_status.publish_sequence + 1U) | 1U;
    g_auto_id_status.publish_sequence = odd_sequence;
    memory_barrier();

    g_auto_id_status.abi_version = mailbox_abi_version;
    g_auto_id_status.ack_request_id = acknowledged_request_id;
    g_auto_id_status.state = static_cast<std::uint32_t>(active_experiment.status().current);
    g_auto_id_status.result = static_cast<std::uint32_t>(reported_result);
    g_auto_id_status.elapsed_s = experiment_elapsed_s;
    g_auto_id_status.start_write_count = start_write_count;
    g_auto_id_status.end_write_count = end_write_count;

    memory_barrier();
    g_auto_id_status.publish_sequence = odd_sequence + 1U;
    memory_barrier();
}

void publish_if_changed() noexcept
{
    const auto current = active_experiment.status();
    if (g_auto_id_status.ack_request_id == acknowledged_request_id &&
        g_auto_id_status.state == static_cast<std::uint32_t>(current.current) &&
        g_auto_id_status.result == static_cast<std::uint32_t>(reported_result) &&
        g_auto_id_status.start_write_count == start_write_count &&
        g_auto_id_status.end_write_count == end_write_count)
    {
        return;
    }
    publish();
}

void consume_request(const runtime_context& context) noexcept
{
    const std::uint32_t request_id = g_auto_id_request.request_id;
    if (request_id == 0U || request_id == acknowledged_request_id)
    {
        return;
    }

    acknowledged_request_id = request_id;
    if (active_experiment.status().current == state::running || preparing)
    {
        reported_result = result::busy;
        return;
    }

    start_write_count = context.write_count;
    end_write_count = context.write_count;
    experiment_elapsed_s = 0.0f;
    if (g_auto_id_request.abi_version != mailbox_abi_version)
    {
        reported_result = result::invalid_config;
        return;
    }
    if (!context.configuration_allowed)
    {
        reported_result = result::not_ready;
        return;
    }

    reported_result = active_experiment.configure(read_configuration());
    if (reported_result == result::ok)
    {
        observed_start_event_count = context.start_event_count;
    }
}

void start_if_requested(const runtime_context& context) noexcept
{
    if (context.start_event_count == observed_start_event_count)
    {
        return;
    }
    observed_start_event_count = context.start_event_count;
    if (active_experiment.status().current != state::configured)
    {
        return;
    }
    if (!context.run_allowed || !std::isfinite(context.measured_position))
    {
        reported_result = result::not_ready;
        return;
    }

    hold_position = context.measured_position;
    experiment_elapsed_s = 0.0f;
    reported_result = result::ok;
    preparing = true;
}
} // namespace

void init(std::uint32_t write_count, std::uint32_t start_event_count) noexcept
{
    active_experiment = {};
    acknowledged_request_id = 0U;
    observed_start_event_count = start_event_count;
    experiment_start_ms = 0U;
    start_write_count = write_count;
    end_write_count = write_count;
    hold_position = 0.0f;
    experiment_elapsed_s = 0.0f;
    reported_result = result::ok;
    preparing = false;

    g_auto_id_request.request_id = 0U;
    g_auto_id_status.publish_sequence = 0U;
    memory_barrier();
    publish();
}

runtime_output update(const runtime_context& context) noexcept
{
    consume_request(context);
    start_if_requested(context);

    if (preparing)
    {
        if (!context.run_allowed)
        {
            preparing = false;
            reported_result = result::local_stop;
        }
        else if (context.preparation_ready)
        {
            start_write_count = context.write_count;
            end_write_count = context.write_count;
            experiment_elapsed_s = 0.0f;
            reported_result = active_experiment.start(0.0f, {true, true, false});
            if (reported_result == result::ok)
            {
                experiment_start_ms = context.now_ms;
            }
            preparing = false;
        }
    }

    excitation_output excitation;
    if (active_experiment.status().current == state::running)
    {
        experiment_elapsed_s = static_cast<float>(context.now_ms - experiment_start_ms) * 0.001f;
        excitation = active_experiment.update(
            experiment_elapsed_s, {context.run_allowed, true, !context.run_allowed});
        const auto status = active_experiment.status();
        if (status.current != state::running)
        {
            end_write_count = context.write_count;
            reported_result = status.last_result;
        }
        else if (reported_result != result::busy)
        {
            reported_result = status.last_result;
        }
    }

    publish_if_changed();
    if (preparing)
    {
        return {true, false, hold_position};
    }
    const auto current = active_experiment.status().current;
    if (current == state::running)
    {
        return {true, true, hold_position + excitation.offset};
    }
    if (current == state::finished)
    {
        return {true, false, hold_position};
    }
    return {};
}
} // namespace auto_id
