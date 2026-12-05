#include "auto_id_adapter.hpp"
#include "mailbox.hpp"

#include "auto_id.hpp"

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
    g_auto_id_request.hold_position_rad = 0.0f;
    g_auto_id_request.command_limit = 25000.0f;
    g_auto_id_request.request_id = request_id;
}

void check_status(auto_id::state state, auto_id::result result, std::uint32_t request_id)
{
    check((g_auto_id_status.publish_sequence & 1U) == 0U, "status sequence must be even");
    check(g_auto_id_status.abi_version == auto_id::mailbox_abi_version,
        "status ABI version");
    check(g_auto_id_status.ack_request_id == request_id, "acknowledged request ID");
    check(g_auto_id_status.state == static_cast<std::uint32_t>(state), "status state");
    check(g_auto_id_status.result == static_cast<std::uint32_t>(result), "status result");
}

void test_initial_status_and_complete_interval()
{
    big_head::auto_id_adapter::init(100U);
    check_status(auto_id::state::idle, auto_id::result::ok, 0U);
    check(g_auto_id_status.start_write_count == 100U, "initial range start");
    check(g_auto_id_status.end_write_count == 100U, "initial range end");

    write_request(1U);
    const std::uint32_t initial_publish_sequence = g_auto_id_status.publish_sequence;
    big_head::auto_id_adapter::update(1000U, true, 100U);
    check_status(auto_id::state::running, auto_id::result::ok, 1U);
    check(g_auto_id_status.publish_sequence == initial_publish_sequence + 2U,
        "status publication sequence");
    check(g_auto_id_status.start_write_count == 100U, "experiment range start");

    const std::uint32_t running_publish_sequence = g_auto_id_status.publish_sequence;
    const float running_elapsed_snapshot = g_auto_id_status.elapsed_s;
    big_head::auto_id_adapter::update(1001U, true, 101U);
    big_head::auto_id_adapter::update(1002U, true, 102U);
    check_status(auto_id::state::running, auto_id::result::ok, 1U);
    check(g_auto_id_status.publish_sequence == running_publish_sequence,
        "steady running must not publish status");
    check(g_auto_id_status.elapsed_s == running_elapsed_snapshot,
        "elapsed time must remain a snapshot while running");

    big_head::auto_id_adapter::update(1004U, true, 104U);
    check_status(auto_id::state::finished, auto_id::result::ok, 1U);
    check(g_auto_id_status.publish_sequence == running_publish_sequence + 2U,
        "completion must publish status");
    check(g_auto_id_status.elapsed_s > 0.003f && g_auto_id_status.elapsed_s < 0.005f,
        "completion elapsed snapshot");
    check(g_auto_id_status.end_write_count == 104U, "complete range end");
    check(g_auto_id_status.end_write_count - g_auto_id_status.start_write_count == 4U,
        "complete half-open range");
}

void test_duplicate_and_busy_requests()
{
    big_head::auto_id_adapter::init(200U);
    write_request(7U, 1.0f);
    big_head::auto_id_adapter::update(2000U, true, 200U);

    const std::uint32_t running_publish_sequence = g_auto_id_status.publish_sequence;
    big_head::auto_id_adapter::update(2100U, true, 300U);
    check_status(auto_id::state::running, auto_id::result::ok, 7U);
    check(g_auto_id_status.publish_sequence == running_publish_sequence,
        "unchanged request must not publish");
    check(g_auto_id_status.start_write_count == 200U, "duplicate must not restart");

    write_request(8U, 1.0f);
    big_head::auto_id_adapter::update(2200U, true, 400U);
    check_status(auto_id::state::running, auto_id::result::busy, 8U);
    check(g_auto_id_status.publish_sequence == running_publish_sequence + 2U,
        "busy request ACK must publish");
    check(g_auto_id_status.start_write_count == 200U, "busy request keeps active range");
}

void test_invalid_and_unsafe_requests()
{
    big_head::auto_id_adapter::init(500U);
    write_request(9U);
    g_auto_id_request.fade_ratio = 0.75f;
    big_head::auto_id_adapter::update(3000U, true, 500U);
    check_status(auto_id::state::idle, auto_id::result::invalid_config, 9U);
    check(g_auto_id_status.start_write_count == g_auto_id_status.end_write_count,
        "invalid request has empty range");

    write_request(10U);
    big_head::auto_id_adapter::update(3001U, false, 501U);
    check_status(auto_id::state::idle, auto_id::result::not_ready, 10U);

    write_request(11U);
    g_auto_id_request.abi_version = auto_id::mailbox_abi_version + 1U;
    big_head::auto_id_adapter::update(3002U, true, 502U);
    check_status(auto_id::state::idle, auto_id::result::invalid_config, 11U);

    write_request(12U);
    g_auto_id_request.waveform = static_cast<std::uint32_t>(auto_id::waveform::step);
    big_head::auto_id_adapter::update(3003U, true, 503U);
    check_status(auto_id::state::idle, auto_id::result::unsupported_waveform, 12U);
}

void test_local_stop_closes_interval()
{
    big_head::auto_id_adapter::init(600U);
    write_request(12U, 1.0f);
    big_head::auto_id_adapter::update(4000U, true, 600U);
    big_head::auto_id_adapter::update(4010U, false, 610U);
    check_status(auto_id::state::stopped, auto_id::result::local_stop, 12U);
    check(g_auto_id_status.end_write_count == 610U, "local stop range end");
    check(g_auto_id_status.elapsed_s > 0.009f && g_auto_id_status.elapsed_s < 0.011f,
        "local stop elapsed time");
}
} // namespace

int main()
{
    test_initial_status_and_complete_interval();
    test_duplicate_and_busy_requests();
    test_invalid_and_unsafe_requests();
    test_local_stop_closes_interval();
    std::puts("auto_id_adapter_test: PASS");
    return 0;
}
