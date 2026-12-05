#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace auto_id
{
inline constexpr std::uint32_t mailbox_abi_version = 1U;

// Studio writes request_id last. Zero means that no request is pending.
struct mailbox_request
{
    std::uint32_t abi_version;
    std::uint32_t waveform;
    float duration_s;
    float baseline_ratio;
    float fade_ratio;
    float start_frequency_hz;
    float end_frequency_hz;
    float amplitude_limit;
    float velocity_limit;
    float acceleration_limit;
    float hold_position_rad;
    float command_limit;
    std::uint32_t request_id;
};

// Studio accepts a snapshot only when both sequence reads match and are even.
struct mailbox_status
{
    std::uint32_t publish_sequence;
    std::uint32_t abi_version;
    std::uint32_t ack_request_id;
    std::uint32_t state;
    std::uint32_t result;
    float elapsed_s;
    std::uint32_t start_write_count;
    std::uint32_t end_write_count;
};

static_assert(std::is_standard_layout_v<mailbox_request>);
static_assert(std::is_standard_layout_v<mailbox_status>);
static_assert(sizeof(mailbox_request) == 52U);
static_assert(sizeof(mailbox_status) == 32U);
static_assert(offsetof(mailbox_request, abi_version) == 0U);
static_assert(offsetof(mailbox_request, waveform) == 4U);
static_assert(offsetof(mailbox_request, duration_s) == 8U);
static_assert(offsetof(mailbox_request, baseline_ratio) == 12U);
static_assert(offsetof(mailbox_request, fade_ratio) == 16U);
static_assert(offsetof(mailbox_request, start_frequency_hz) == 20U);
static_assert(offsetof(mailbox_request, end_frequency_hz) == 24U);
static_assert(offsetof(mailbox_request, amplitude_limit) == 28U);
static_assert(offsetof(mailbox_request, velocity_limit) == 32U);
static_assert(offsetof(mailbox_request, acceleration_limit) == 36U);
static_assert(offsetof(mailbox_request, hold_position_rad) == 40U);
static_assert(offsetof(mailbox_request, command_limit) == 44U);
static_assert(offsetof(mailbox_request, request_id) == 48U);
static_assert(offsetof(mailbox_status, publish_sequence) == 0U);
static_assert(offsetof(mailbox_status, abi_version) == 4U);
static_assert(offsetof(mailbox_status, ack_request_id) == 8U);
static_assert(offsetof(mailbox_status, state) == 12U);
static_assert(offsetof(mailbox_status, result) == 16U);
static_assert(offsetof(mailbox_status, elapsed_s) == 20U);
static_assert(offsetof(mailbox_status, start_write_count) == 24U);
static_assert(offsetof(mailbox_status, end_write_count) == 28U);
} // namespace auto_id

extern "C"
{
extern volatile auto_id::mailbox_request g_auto_id_request;
extern volatile auto_id::mailbox_status g_auto_id_status;
}
