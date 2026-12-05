#include "auto_id.hpp"
#include "mailbox.hpp"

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
bool ready(const safety_state& safety) noexcept
{
    return safety.device_ready && safety.within_limits && !safety.local_stop;
}
} // namespace

result experiment::configure(const experiment_config& config) noexcept
{
    if (state_ == state::running)
    {
        return last_result_ = result::busy;
    }
    if (config.signal != waveform::chirp)
    {
        return last_result_ = result::unsupported_waveform;
    }
    if (!valid(config.chirp) || !std::isfinite(config.hold_position_rad) ||
        !std::isfinite(config.command_limit) || config.command_limit <= 0.0f)
    {
        return last_result_ = result::invalid_config;
    }

    config_ = config;
    state_ = state::idle;
    last_result_ = result::ok;
    elapsed_s_ = 0.0f;
    configured_ = true;
    return result::ok;
}

result experiment::reset() noexcept
{
    if (state_ == state::running)
    {
        return last_result_ = result::busy;
    }
    state_ = state::idle;
    last_result_ = result::ok;
    elapsed_s_ = 0.0f;
    return result::ok;
}

result experiment::start(float now_s, const safety_state& safety) noexcept
{
    if (state_ == state::running)
    {
        return last_result_ = result::busy;
    }
    if (state_ != state::idle)
    {
        return last_result_ = result::invalid_state;
    }
    if (!configured_)
    {
        return last_result_ = result::not_configured;
    }
    if (!std::isfinite(now_s))
    {
        return last_result_ = result::invalid_time;
    }
    if (!ready(safety))
    {
        return last_result_ = result::not_ready;
    }

    state_ = state::running;
    last_result_ = result::ok;
    start_time_s_ = now_s;
    elapsed_s_ = 0.0f;
    ++run_count_;
    return result::ok;
}

result experiment::stop() noexcept
{
    if (state_ != state::running)
    {
        return last_result_ = result::not_running;
    }
    state_ = state::stopped;
    last_result_ = result::local_stop;
    return result::ok;
}

result experiment::finish() noexcept
{
    if (state_ != state::running)
    {
        return last_result_ = result::not_running;
    }
    state_ = state::finished;
    last_result_ = result::ok;
    return result::ok;
}

void experiment::fail(result reason) noexcept
{
    state_ = state::fault;
    last_result_ = reason == result::ok ? result::internal_error : reason;
}

excitation_output experiment::update(float now_s, const safety_state& safety) noexcept
{
    if (state_ != state::running)
    {
        return {};
    }
    if (safety.local_stop)
    {
        (void)stop();
        return {};
    }
    if (!safety.device_ready || !safety.within_limits)
    {
        fail(result::unsafe);
        return {};
    }
    if (!std::isfinite(now_s) || now_s < start_time_s_)
    {
        fail(result::invalid_time);
        return {};
    }

    elapsed_s_ = now_s - start_time_s_;
    auto output = evaluate(config_.chirp, elapsed_s_);
    if (output.finished)
    {
        (void)finish();
    }
    return output;
}

const experiment_config& experiment::configuration() const noexcept
{
    return config_;
}

experiment_status experiment::status() const noexcept
{
    return {state_, last_result_, elapsed_s_, run_count_, configured_};
}
} // namespace auto_id
