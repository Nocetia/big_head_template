#include "auto_id_adapter.hpp"

#include "auto_id.hpp"
#include "mailbox.hpp"

#include <atomic>

namespace big_head::auto_id_adapter
{
namespace
{
auto_id::experiment experiment;
std::uint32_t acknowledged_request_id = 0U;
std::uint32_t experiment_start_ms = 0U;
std::uint32_t start_write_count = 0U;
std::uint32_t end_write_count = 0U;
float experiment_elapsed_s = 0.0f;
auto_id::result reported_result = auto_id::result::ok;

void memory_barrier() noexcept
{
#if defined(__arm__) || defined(__thumb__)
    __asm volatile("dmb 0xF" ::: "memory");
#else
    std::atomic_signal_fence(std::memory_order_seq_cst);
#endif
}

auto_id::experiment_config read_configuration() noexcept
{
    auto_id::experiment_config config;
    config.signal = static_cast<auto_id::waveform>(g_auto_id_request.waveform);
    config.chirp.duration_s = g_auto_id_request.duration_s;
    config.chirp.baseline_ratio = g_auto_id_request.baseline_ratio;
    config.chirp.fade_ratio = g_auto_id_request.fade_ratio;
    config.chirp.start_frequency_hz = g_auto_id_request.start_frequency_hz;
    config.chirp.end_frequency_hz = g_auto_id_request.end_frequency_hz;
    config.chirp.amplitude_limit = g_auto_id_request.amplitude_limit;
    config.chirp.velocity_limit = g_auto_id_request.velocity_limit;
    config.chirp.acceleration_limit = g_auto_id_request.acceleration_limit;
    config.hold_position_rad = g_auto_id_request.hold_position_rad;
    config.command_limit = g_auto_id_request.command_limit;
    return config;
}

void publish() noexcept
{
    const auto current_state = experiment.status().current;
    const std::uint32_t odd_sequence = (g_auto_id_status.publish_sequence + 1U) | 1U;
    g_auto_id_status.publish_sequence = odd_sequence;
    memory_barrier();

    g_auto_id_status.abi_version = auto_id::mailbox_abi_version;
    g_auto_id_status.ack_request_id = acknowledged_request_id;
    g_auto_id_status.state = static_cast<std::uint32_t>(current_state);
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
    const auto current_state = static_cast<std::uint32_t>(experiment.status().current);
    const auto current_result = static_cast<std::uint32_t>(reported_result);
    if (g_auto_id_status.ack_request_id == acknowledged_request_id &&
        g_auto_id_status.state == current_state && g_auto_id_status.result == current_result &&
        g_auto_id_status.start_write_count == start_write_count &&
        g_auto_id_status.end_write_count == end_write_count)
    {
        return;
    }

    publish();
}

void consume_request(std::uint32_t now_ms, bool actuators_disabled,
    std::uint32_t write_count) noexcept
{
    const std::uint32_t request_id = g_auto_id_request.request_id;
    if (request_id == 0U || request_id == acknowledged_request_id)
    {
        return;
    }

    acknowledged_request_id = request_id;
    if (experiment.status().current == auto_id::state::running)
    {
        reported_result = auto_id::result::busy;
        return;
    }

    start_write_count = write_count;
    end_write_count = write_count;
    experiment_elapsed_s = 0.0f;
    if (g_auto_id_request.abi_version != auto_id::mailbox_abi_version)
    {
        reported_result = auto_id::result::invalid_config;
        return;
    }
    if (!actuators_disabled)
    {
        reported_result = auto_id::result::not_ready;
        return;
    }

    reported_result = experiment.configure(read_configuration());
    if (reported_result != auto_id::result::ok)
    {
        return;
    }

    reported_result = experiment.start(0.0f, {true, true, false});
    if (reported_result == auto_id::result::ok)
    {
        experiment_start_ms = now_ms;
    }
}
} // namespace

void init(std::uint32_t write_count) noexcept
{
    experiment = {};
    acknowledged_request_id = 0U;
    experiment_start_ms = 0U;
    start_write_count = write_count;
    end_write_count = write_count;
    experiment_elapsed_s = 0.0f;
    reported_result = auto_id::result::ok;

    // ACQ_RAM is NOLOAD; clear the commit field so stale RAM cannot replay a request.
    g_auto_id_request.request_id = 0U;
    g_auto_id_status.publish_sequence = 0U;
    memory_barrier();
    publish();
}

void update(std::uint32_t now_ms, bool actuators_disabled, std::uint32_t write_count) noexcept
{
    consume_request(now_ms, actuators_disabled, write_count);

    if (experiment.status().current == auto_id::state::running)
    {
        experiment_elapsed_s = static_cast<float>(now_ms - experiment_start_ms) * 0.001f;
        (void)experiment.update(
            experiment_elapsed_s, {actuators_disabled, true, !actuators_disabled});
        const auto status = experiment.status();
        if (status.current != auto_id::state::running)
        {
            end_write_count = write_count;
            reported_result = status.last_result;
        }
        else if (reported_result != auto_id::result::busy)
        {
            reported_result = status.last_result;
        }
    }

    publish_if_changed();
}
} // namespace big_head::auto_id_adapter
