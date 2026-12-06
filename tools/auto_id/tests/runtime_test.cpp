#include "runtime.hpp"

#include "auto_id.hpp"
#include "mailbox.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace
{
void check(bool condition, const char* message)
{
    if (!condition)
    {
        std::fprintf(stderr, "FAIL: %s\n", message);
        std::exit(1);
    }
}

void write_request(std::uint32_t request_id, float duration_s = 0.004f) noexcept
{
    g_auto_id_request.abi_version = auto_id::mailbox_abi_version;
    g_auto_id_request.waveform = static_cast<std::uint32_t>(auto_id::waveform::chirp);
    g_auto_id_request.duration_s = duration_s;
    g_auto_id_request.baseline_ratio = 0.5f;
    g_auto_id_request.fade_ratio = 0.1f;
    g_auto_id_request.start_frequency_hz = 1.0f;
    g_auto_id_request.end_frequency_hz = 50.0f;
    g_auto_id_request.amplitude_limit = 0.05f;
    g_auto_id_request.velocity_limit = 1.7f;
    g_auto_id_request.acceleration_limit = 100.0f;
    g_auto_id_request.request_id = request_id;
}

auto_id::runtime_context context(std::uint32_t now_ms, std::uint32_t write_count,
    std::uint32_t start_event_count, bool configuration_allowed = true,
    bool run_allowed = true, float measured_position = 1.25f, bool preparation_ready = true)
{
    return {now_ms, write_count, start_event_count, measured_position,
        configuration_allowed, run_allowed, preparation_ready};
}

void check_status(auto_id::state state, auto_id::result result, std::uint32_t request_id)
{
    check((g_auto_id_status.publish_sequence & 1U) == 0U, "status sequence must be even");
    check(g_auto_id_status.abi_version == auto_id::mailbox_abi_version, "status ABI version");
    check(g_auto_id_status.ack_request_id == request_id, "acknowledged request ID");
    check(g_auto_id_status.state == static_cast<std::uint32_t>(state), "status state");
    check(g_auto_id_status.result == static_cast<std::uint32_t>(result), "status result");
}

void test_configure_start_finish_and_hold()
{
    auto_id::init(100U, 4U);
    check_status(auto_id::state::idle, auto_id::result::ok, 0U);

    write_request(1U);
    const auto configured = auto_id::update(context(1000U, 100U, 4U));
    check_status(auto_id::state::configured, auto_id::result::ok, 1U);
    check(!configured.reference_override && !configured.running,
        "configuration must not produce a reference");
    check(g_auto_id_status.start_write_count == 100U &&
              g_auto_id_status.end_write_count == 100U,
        "configuration must keep an empty interval");

    const std::uint32_t configured_sequence = g_auto_id_status.publish_sequence;
    const auto preparing =
        auto_id::update(context(1010U, 110U, 5U, true, true, 0.75f, false));
    check_status(auto_id::state::configured, auto_id::result::ok, 1U);
    check(preparing.reference_override && !preparing.running &&
              preparing.reference_position == 0.75f,
        "preparation must hold yaw while the application moves pitch to zero");
    check(g_auto_id_status.start_write_count == 100U,
        "preparation must not open the acquisition interval");
    check(g_auto_id_status.publish_sequence == configured_sequence,
        "preparation must not publish an unchanged mailbox status");

    const auto started = auto_id::update(context(1011U, 111U, 5U, true, true, 0.75f));
    check_status(auto_id::state::running, auto_id::result::ok, 1U);
    check(started.reference_override && started.running && started.reference_position == 0.75f,
        "local start must capture and hold the measured position during baseline");
    check(g_auto_id_status.start_write_count == 111U, "start count must align to first frame");
    check(g_auto_id_status.publish_sequence == configured_sequence + 2U,
        "start state must publish once");

    const std::uint32_t running_sequence = g_auto_id_status.publish_sequence;
    (void)auto_id::update(context(1012U, 112U, 5U));
    (void)auto_id::update(context(1013U, 113U, 5U));
    check(g_auto_id_status.publish_sequence == running_sequence,
        "steady running must not publish status");

    const auto finished = auto_id::update(context(1015U, 115U, 5U));
    check_status(auto_id::state::finished, auto_id::result::ok, 1U);
    check(finished.reference_override && !finished.running &&
              finished.reference_position == 0.75f,
        "finished state must keep the captured position");
    check(g_auto_id_status.end_write_count == 115U, "finish count must close the interval");
    check(g_auto_id_status.publish_sequence == running_sequence + 2U,
        "finish state must publish once");
}

void test_requests_and_safety()
{
    auto_id::init(0xfffffff0U, 9U);
    write_request(7U, 1.0f);
    (void)auto_id::update(context(2000U, 0xfffffff0U, 9U));
    check_status(auto_id::state::configured, auto_id::result::ok, 7U);

    const std::uint32_t configured_sequence = g_auto_id_status.publish_sequence;
    (void)auto_id::update(context(2001U, 0xfffffff1U, 9U));
    check(g_auto_id_status.publish_sequence == configured_sequence,
        "duplicate request must not publish or start");

    (void)auto_id::update(context(2010U, 0xfffffff8U, 10U, true, true, -0.5f));
    write_request(8U, 1.0f);
    (void)auto_id::update(context(2020U, 2U, 10U));
    check_status(auto_id::state::running, auto_id::result::busy, 8U);
    check(g_auto_id_status.start_write_count == 0xfffffff8U,
        "busy request must preserve the active interval");

    (void)auto_id::update(context(2030U, 8U, 10U, true, false));
    check_status(auto_id::state::stopped, auto_id::result::local_stop, 8U);
    check(g_auto_id_status.end_write_count == 8U, "stop count must support uint32 wrap");

    write_request(9U);
    g_auto_id_request.fade_ratio = 0.75f;
    (void)auto_id::update(context(2040U, 9U, 10U));
    check_status(auto_id::state::stopped, auto_id::result::invalid_config, 9U);

    write_request(10U);
    (void)auto_id::update(context(2050U, 10U, 10U, false));
    check_status(auto_id::state::stopped, auto_id::result::not_ready, 10U);

    write_request(11U);
    g_auto_id_request.abi_version = auto_id::mailbox_abi_version + 1U;
    (void)auto_id::update(context(2060U, 11U, 10U));
    check_status(auto_id::state::stopped, auto_id::result::invalid_config, 11U);
}

void test_reconfigure_captures_new_position()
{
    auto_id::init(20U, 1U);
    write_request(21U, 0.001f);
    (void)auto_id::update(context(3000U, 20U, 1U));
    (void)auto_id::update(context(3001U, 21U, 2U, true, true, 0.1f));
    (void)auto_id::update(context(3002U, 22U, 2U));
    check_status(auto_id::state::finished, auto_id::result::ok, 21U);

    write_request(22U, 1.0f);
    (void)auto_id::update(context(3010U, 30U, 2U));
    check_status(auto_id::state::configured, auto_id::result::ok, 22U);
    const auto restarted = auto_id::update(context(3020U, 40U, 3U, true, true, -0.8f));
    check(restarted.reference_override && restarted.reference_position == -0.8f,
        "each run must capture a new hold position");
    check(g_auto_id_status.start_write_count == 40U, "second run start count");
}
} // namespace

int main()
{
    test_configure_start_finish_and_hold();
    test_requests_and_safety();
    test_reconfigure_captures_new_position();
    std::puts("auto_id_runtime_test: PASS");
    return 0;
}
