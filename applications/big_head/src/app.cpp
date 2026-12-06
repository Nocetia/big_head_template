#include "big_head_config.hpp"
#include "control.hpp"
#include "remote_stream.hpp"
#include "task_debug.hpp"
#include "user_config.hpp"
#if ENABLE_ACQUISITION
#include "acquisition.hpp"
#endif
#if ENABLE_AUTO_ID
#include "runtime.hpp"
#endif
#include "attitude.hpp"
#include "bsp_dwt.hpp"
#include "bsp_usb.hpp"
#include "dji_manager.hpp"
#include "gm6020.hpp"
#include "m3508.hpp"
#include "smc.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

#define smc_test_on_friction

namespace big_head
{
#ifdef DEBUG
volatile float debug_fricl_vel = 0.0f;
volatile float debug_fricr_vel = 0.0f;
#ifdef smc_test_on_friction
volatile float debug_fricl_vel_filtered = 0.0f;
volatile float debug_fricr_vel_filtered = 0.0f;
volatile float debug_fricl_surface = 0.0f;
volatile float debug_fricr_surface = 0.0f;
volatile float debug_fricl_err = 0.0f;
volatile float debug_fricr_err = 0.0f;
volatile float debug_fricl_equivalent_output = 0.0f;
volatile float debug_fricr_equivalent_output = 0.0f;
volatile float debug_fricl_switching_output = 0.0f;
volatile float debug_fricr_switching_output = 0.0f;
volatile float debug_fricl_smc_output = 0.0f;
volatile float debug_fricr_smc_output = 0.0f;
volatile float debug_fricl_current_feedback = 0.0f;
volatile float debug_fricr_current_feedback = 0.0f;
#endif
#endif

// Debugger writes; the control thread samples these once per cycle for both motors.
// PnX verifies only declarations outside conditional compilation before allowing writes.
volatile float debug_smc_inertia = 5.0f; // 理论 5
volatile float debug_smc_reaching_gain = 20.0f;
volatile float debug_smc_surface_gain = 3.0f;
volatile float debug_smc_switching_gain = 15.0f;
volatile float debug_smc_boundary_layer = 0.01f;
volatile float debug_smc_saturation_limit = 5.0f;
volatile float debug_smc_output_limit = 8000.0f;
volatile float debug_smc_velocity_integral_limit = 2.0f;
constexpr float default_fric_cutoff_hz = 80.0f;
volatile float debug_fric_cutoff_hz = default_fric_cutoff_hz;

namespace cfg = config;
using pnxtypes::status;

#if ENABLE_ACQUISITION
static_assert(acquisition::channel_count == 2U,
    "big_head acquisition records yaw_current_cmd and gyro_yaw");
#endif

// Visible in the debugger; counters are written only by their owning thread/IRQ.
struct diagnostics
{
    uint32_t control_overruns = 0;
    uint32_t lower_tx_failures = 0;
    uint32_t motor_restarts = 0;
    uint32_t lower_restarts = 0;
    uint32_t usb_tx_failures = 0;
    uint32_t usb_partial_writes = 0;
    uint32_t pitch_saturations = 0;
};

diagnostics diagnostic;

// Single-writer control snapshot for the debugger; angles are rad, current is protocol units.
struct yaw_debug_state
{
    float reference = 0.0f;
    float feedback = 0.0f;
    int16_t current = 0;
    uint32_t sequence = 0;
};

yaw_debug_state yaw_debug;

namespace
{
static_assert(TX_TIMER_TICKS_PER_SECOND == 1000, "The migrated gains require a 1 kHz tick");

template <typename T> struct sample
{
    T data{};
    uint32_t received_ms = 0;
    uint32_t sequence = 0;
    bool valid = false;
};

template <typename T> bool fresh(const sample<T>& value, uint32_t now, uint32_t timeout)
{
    return value.valid && uint32_t(now - value.received_ms) < timeout;
}

struct can_bytes
{
    uint8_t bytes[8]{};
};

// Lower-controller parsing runs outside the IRQ in the control thread. DJI feedback is buffered
// by motor::dji::manager and consumed by the same thread.
sample<can_bytes> lower_received;
sample<bool> motor_received[3];

struct uart_bytes
{
    uint8_t data[256]{};
    uint16_t size = 0;
    uint32_t received_ms = 0;
    bool reset = false;
};

struct remote_receiver
{
    bsp::usart::config resource;
    bsp::usart::line_config line;
    memory::buffer<64>& dma;
    remote_stream parser;
    uart_bytes queued{};
    sample<remotes::reading> latest{};
    uint32_t last_attempt_ms = 0;
    uint32_t overflows = 0;
    uint32_t restarts = 0;
    bool enabled;
    bool started = false;
};

memory::buffer<64> dr16_dma RAM_D1_BSS;
memory::buffer<64> vt03_dma RAM_D1_BSS;

bsp::usart::line_config vt03_line()
{
    auto line = user_config::vt03_line;
    line.baud_rate = cfg::vt03_baud_rate;//这里转了一下从默认的115200到921600
    return line;
}

remote_receiver remotes_rx[]{{user_config::dr16_uart, user_config::dr16_line, dr16_dma,
                                 remote_stream{false}, {}, {}, 0, 0, 0,
                                 user_config::remoter_dr16_enabled},
    {user_config::vt03_uart, vt03_line(), vt03_dma, remote_stream{true}, {}, {}, 0, 0, 0,
        user_config::remoter_vt03_enabled}};

struct can_bus
{
    bsp::can::config resource;
    uint32_t last_attempt_ms = 0;
    bool ready = false;
};

can_bus motor_bus{cfg::motor_can};
can_bus lower_bus{cfg::lower_can};

motor::dji::m3508 friction_left{motor::dji::m3508::gear_ratio::direct_drive};
motor::dji::m3508 friction_right{motor::dji::m3508::gear_ratio::direct_drive};
motor::dji::gm6020 pitch;

motor::dji::manager motors;
msg::subscriber<imu::attitude::state> attitude_reader;
sample<vision_command> vision_received;
sample<vision_telemetry> telemetry;
vision_parser vision_decoder;

#ifdef smc_test_on_friction
struct velocity_filter
{
    float previous_input = 0.0f;
    float output = 0.0f;
    bool initialized = false;
};

struct smc_debug_values
{
    float surface = 0.0f;
    float error = 0.0f;
    float equivalent_output = 0.0f;
    float switching_output = 0.0f;
    float output = 0.0f;
    float current_feedback = 0.0f;
};

// Called once per control tick with the latest raw velocity (rad/s).
float low_pass_velocity(float input, bool online, float b, velocity_filter& state)
{
    if (!online || !std::isfinite(input))
    {
        state = {};
        return 0.0f;
    }
    if (!state.initialized)
    {
        state = {input, input, true};
        return input;
    }

    state.output = (1.0f - 2.0f * b) * state.output + b * (input + state.previous_input);
    state.previous_input = input;
    return state.output;
}

smc_debug_values read_smc_debug(
    const control::smc& instance, int16_t current_feedback, bool online)
{
    smc_debug_values result;
    result.current_feedback = online ? static_cast<float>(current_feedback) : 0.0f;

    const auto& state = instance.state();
    if (!state.valid)
    {
        return result;
    }

    const auto& config = instance.configuration();
    float saturation = 0.0f;
    if (config.boundary_layer == 0.0f)
    {
        if (state.surface > 0.0f)
        {
            saturation = config.saturation_limit;
        }
        else if (state.surface < 0.0f)
        {
            saturation = -config.saturation_limit;
        }
    }
    else
    {
        saturation = std::clamp(state.surface / config.boundary_layer,
            -config.saturation_limit, config.saturation_limit);
    }

    result.surface = state.surface;
    result.error = state.velocity_error;
    result.equivalent_output =
        config.inertia * (state.target_rate - config.surface_gain * state.velocity_error);
    const float reaching_output = config.reaching_gain * state.surface;
    const float saturation_output = config.switching_gain * saturation;
    result.switching_output = -config.inertia * (reaching_output + saturation_output);
    result.output = state.output;
    return result;
}

control::smc_config friction_smc_config()
{
    control::smc_config result;
    result.mode = control::smc_mode::velocity;
    result.inertia = debug_smc_inertia;
    result.reaching_gain = debug_smc_reaching_gain;
    result.surface_gain = debug_smc_surface_gain;
    result.switching_gain = debug_smc_switching_gain;
    result.boundary_layer = debug_smc_boundary_layer;
    result.saturation_limit = debug_smc_saturation_limit;
    result.output_limit = debug_smc_output_limit;
    result.velocity_integral_limit = debug_smc_velocity_integral_limit;
    return result;
}

control::smc friction_left_smc;
control::smc friction_right_smc;
#else
void configure_friction_motor(motor::dji::m3508& instance)
{
    instance.speed_pid = control::pid(cfg::friction_velocity_pid[0],
        cfg::friction_velocity_pid[1], cfg::friction_velocity_pid[2],
        cfg::friction_velocity_pid[3], cfg::friction_velocity_pid[4]);
}
#endif

TX_THREAD control_thread;
TX_THREAD usb_thread;
alignas(8) uint8_t control_stack[cfg::control_stack_size];
alignas(8) uint8_t usb_stack[cfg::usb_stack_size];

control_parameters control_settings()
{
    control_parameters result{};
    std::copy_n(cfg::yaw_position_pid, 5, result.yaw_position_pid);
    std::copy_n(cfg::yaw_velocity_pid, 5, result.yaw_velocity_pid);
    std::copy_n(cfg::pitch_position_pid, 5, result.pitch_position_pid);
    std::copy_n(cfg::pitch_velocity_pid, 5, result.pitch_velocity_pid);
    std::copy_n(cfg::yaw_feedforward, 4, result.yaw_feedforward);
    std::copy_n(cfg::pitch_feedforward, 4, result.pitch_feedforward);
    std::copy_n(cfg::manual_yaw_filter, 2, result.manual_yaw_filter);
    std::copy_n(cfg::manual_pitch_filter, 2, result.manual_pitch_filter);
    std::copy_n(cfg::vision_filter, 2, result.vision_filter);//气死爸爸了，manual pitch的参数不对
    result.yaw_current_limit = cfg::yaw_current_limit;
    result.pitch_current_limit = cfg::pitch_current_limit;
    result.pitch_current_scale = cfg::pitch_current_scale;
    result.pitch_gravity_manual = cfg::pitch_gravity_manual;
    result.pitch_gravity_auto = cfg::pitch_gravity_auto;
    result.pitch_min = cfg::pitch_min;
    result.pitch_max = cfg::pitch_max;
    result.manual_deadband = cfg::manual_deadband;
    result.manual_angle_scale = cfg::manual_angle_scale;
    result.mouse_yaw_scale = cfg::mouse_yaw_scale;
    result.mouse_pitch_scale = cfg::mouse_pitch_scale;
    result.keyboard_slew_per_tick = cfg::keyboard_slew_per_tick;
    result.vt03_wheel_fire_threshold = cfg::vt03_wheel_fire_threshold;
    result.vt03_wheel_release_threshold = cfg::vt03_wheel_release_threshold;
    result.friction_speed = cfg::friction_speed;
    result.friction_ready_ratio = cfg::friction_ready_ratio;
    result.friction_drop = cfg::friction_drop;
    result.heat_fraction = cfg::heat_fraction;
    result.fire_angle_tolerance = cfg::fire_angle_tolerance;//开火区间
    result.trigger_low = cfg::trigger_low;
    result.trigger_high = cfg::trigger_high;
    result.trigger_continuous = cfg::trigger_continuous;//trgger_spd
    result.trigger_reverse = cfg::trigger_reverse;
    result.auto_fire_timeout_ms = cfg::auto_fire_timeout_ms;
    result.auto_aim_default = cfg::auto_aim_default;
    result.auto_shoot_default = cfg::auto_shoot_default;
    result.gimbal_only_default = cfg::gimbal_only_default;
    return result;
}

void can_receive(bsp::can::handle bus, const bsp::can::rx_frame& frame)
{
    if (bus != lower_bus.resource.instance || frame.id != lower_status_id || frame.len != 8 ||
        frame.remote || frame.id_kind != bsp::can::id_type::standard ||
        frame.format != bsp::can::frame_mode::classic)
    {
        return;
    }
    const auto now = HAL_GetTick();
    const auto mask = __get_PRIMASK();
    __disable_irq();
    std::memcpy(lower_received.data.bytes, frame.data, sizeof(lower_received.data.bytes));
    lower_received.received_ms = now;
    ++lower_received.sequence;
    lower_received.valid = true;
    __set_PRIMASK(mask);
}

void uart_receive(bsp::usart::handle instance, uint8_t* bytes, uint32_t size)
{
    for (auto& remote : remotes_rx)
    {
        if (!remote.enabled || remote.resource.instance != instance)
        {
            continue;
        }
        const auto now = HAL_GetTick();
        const auto mask = __get_PRIMASK();
        __disable_irq();
        auto& queued = remote.queued;
        if (uint32_t(now - queued.received_ms) >= user_config::remoter::offline_timeout_ms)
        {
            queued.size = 0;
            queued.reset = true;
        }
        queued.received_ms = now;
        if (size > sizeof(queued.data) - queued.size)
        {
            queued.size = 0;
            queued.reset = true;
            ++remote.overflows;
        }
        else
        {
            std::memcpy(queued.data + queued.size, bytes, size);
            queued.size += static_cast<uint16_t>(size);
        }
        __set_PRIMASK(mask);
        return;
    }
}

void usb_receive(const uint8_t* bytes, uint32_t size)
{
    // The BSP USB RX thread is the sole parser owner and uses its 2048-byte stack.
    static uint32_t last_chunk_ms = 0;
    const auto now = HAL_GetTick();
    if (uint32_t(now - last_chunk_ms) >= cfg::vision_timeout_ms)
    {
        vision_decoder.reset();
    }
    last_chunk_ms = now;
    for (uint32_t i = 0; i < size; ++i)
    {
        vision_command decoded;
        if (vision_decoder.push(bytes[i], decoded))
        {
            const auto mask = __get_PRIMASK();
            __disable_irq();
            vision_received.data = decoded;
            vision_received.received_ms = now;
            ++vision_received.sequence;
            vision_received.valid = true;
            __set_PRIMASK(mask);
        }
    }
}

bool start_remote(remote_receiver& remote)
{
    // BSP mode selects TX behavior; DMA RX works in block mode, including UART5
    // which has no TX DMA. configure() invalidates init(), so initialize again.
    if (bsp::usart::init(remote.resource) != status::ok ||
        bsp::usart::configure(remote.resource.instance, remote.line) != status::ok ||
        bsp::usart::init(remote.resource) != status::ok)
    {
        return false;
    }
    std::memset(remote.dma.data(), 0, remote.dma.capacity());
    return bsp::usart::start_rx_to_idle(remote.resource.instance, remote.dma,
               bsp::usart::rx_callback::bind<uart_receive>()) == status::ok;
}

void read_remote(remote_receiver& remote)
{
    if (!remote.enabled)
    {
        return;
    }
    uart_bytes received;
    {
        const auto mask = __get_PRIMASK();
        __disable_irq();
        received = remote.queued;
        remote.queued.size = 0;
        remote.queued.reset = false;
        __set_PRIMASK(mask);
    }
    const auto now = HAL_GetTick();
    if (received.reset)
    {
        remote.parser.reset();
        remote.latest.valid = false;
    }
    if (uint32_t(now - received.received_ms) < user_config::remoter::offline_timeout_ms)
    {
        for (uint16_t i = 0; i < received.size; ++i)
        {
            remotes::reading value;
            if (remote.parser.push(received.data[i], value))
            {
                remote.latest.data = value;
                remote.latest.received_ms = received.received_ms;
                ++remote.latest.sequence;
                remote.latest.valid = true;
            }
        }
    }
    if (remote.started && bsp::usart::rx_status(remote.resource.instance) == status::ok &&
        fresh(remote.latest, now, user_config::remoter::offline_timeout_ms))
    {
        return;
    }
    if (uint32_t(now - remote.last_attempt_ms) < cfg::recovery_period_ms)
    {
        return;
    }
    remote.last_attempt_ms = now;
    remote.latest.valid = false;
    remote.parser.reset();
    if (bsp::usart::stop_rx(remote.resource.instance) != status::ok)
    {
        return;
    }
    {
        const auto mask = __get_PRIMASK();
        __disable_irq();
        remote.queued = {};
        __set_PRIMASK(mask);
    }
    remote.started = start_remote(remote);
    ++remote.restarts;
}

bool recover_can(can_bus& bus, bool motor, uint32_t now)
{
    auto* errors = bsp::can::err_sem(bus.resource.instance);
    bool error = bsp::can::current_status(bus.resource.instance) != status::ok;
    for (unsigned i = 0; errors != nullptr && i < 8; ++i)
    {
        if (tx_semaphore_get(errors, TX_NO_WAIT) != TX_SUCCESS)
        {
            break;
        }
        error = true;
    }
    if (error || !bus.ready)
    {
        const bool first_fault = bus.ready;
        bus.ready = false;
        const auto mask = __get_PRIMASK();
        __disable_irq();
        if (motor)
        {
            for (auto& received : motor_received)
            {
                received.valid = false;
            }
        }
        else
        {
            lower_received.valid = false;
        }
        __set_PRIMASK(mask);
        // Handle the first fault immediately, including non-bus-off notifications
        // where hardware can still hold a nonzero command. Throttle failed retries only.
        if (first_fault || uint32_t(now - bus.last_attempt_ms) >= cfg::recovery_period_ms)
        {
            bus.last_attempt_ms = now;
            bus.ready = bsp::can::restart(bus.resource.instance) == status::ok;
            if (motor)
            {
                ++diagnostic.motor_restarts;
            }
            else
            {
                ++diagnostic.lower_restarts;
            }
        }
        return true;
    }
    return false;
}

vision_telemetry make_telemetry(const imu::attitude::state& attitude, const control_input& input,
    const control_output& output)
{
    vision_telemetry result;
    result.detect_color = !input.lower.color;
    result.mode = 1;
    result.yaw = input.total_yaw * 180.0f / math::pi;//usb发出去的，所以角度
    result.pitch = input.pitch * 180.0f / math::pi;
    result.gyro_pitch = input.gyro_pitch;
    result.gyro_yaw = input.gyro_yaw;
    result.bullet_speed = input.lower.bullet_speed;
    result.bullet_count = output.bullet_count;
    // Rebuild the legacy gimbal quaternion after the old mounting-axis mapping.
    const float cy = std::cos(attitude.yaw * 0.5f);
    const float sy = std::sin(attitude.yaw * 0.5f);
    const float cp = std::cos(attitude.roll * 0.5f);
    const float sp = std::sin(attitude.roll * 0.5f);
    const float cr = std::cos(-attitude.pitch * 0.5f);
    const float sr = std::sin(-attitude.pitch * 0.5f);
    result.q[0] = cr * cp * cy + sr * sp * sy;
    result.q[1] = sr * cp * cy - cr * sp * sy;
    result.q[2] = cr * sp * cy + sr * cp * sy;
    result.q[3] = cr * cp * sy - sr * sp * cy;
    return result;
}

void control_entry(ULONG)
{
    controller control{control_settings()};
#ifdef smc_test_on_friction
    velocity_filter left_velocity_filter;
    velocity_filter right_velocity_filter;
    constexpr float filter_dt = cfg::control_period_ms * 0.001f;
    float filter_cutoff_hz = default_fric_cutoff_hz;
    // Prewarped bilinear first-order low-pass: -3 dB at the requested cutoff.
    const float filter_k = std::tan(math::pi * filter_cutoff_hz * filter_dt);
    float filter_b = filter_k / (1.0f + filter_k);
#endif
    imu::attitude::state attitude;
    sample<lower_status> lower;
    uint32_t lower_sequence = 0;
    uint32_t remote_sequences[2]{};
    control_output previous_output{};
    for (auto& remote : remotes_rx)
    {
        if (remote.enabled)
        {
            remote.started = start_remote(remote);
            remote.last_attempt_ms = HAL_GetTick();
        }
    }
    ULONG deadline = tx_time_get();
    for (;;)
    {
        const auto started_ms = HAL_GetTick();
        const bool motor_recovering = recover_can(motor_bus, true, started_ms);
        const bool lower_recovering = recover_can(lower_bus, false, started_ms);
        sample<can_bytes> received;
        sample<vision_command> vision;
        {
            const auto mask = __get_PRIMASK();
            __disable_irq();
            received = lower_received;
            vision = vision_received;
            __set_PRIMASK(mask);
        }
        const bool motor_updates[]{motors.update_feedback(friction_left),
            motors.update_feedback(friction_right), motors.update_feedback(pitch)};
        for (unsigned i = 0; i < 3; ++i)
        {
            if (motor_updates[i] && !motor_recovering)
            {
                motor_received[i].received_ms = started_ms;
                ++motor_received[i].sequence;
                motor_received[i].valid = true;
            }
        }
        if (!received.valid)
        {
            lower.valid = false;
        }
        else if (received.sequence != lower_sequence)
        {
            lower_status value;
            if (decode_lower_status(received.data.bytes, 8, value))
            {
                lower = {value, received.received_ms, received.sequence, true};
            }
            lower_sequence = received.sequence;
        }
        for (auto& remote : remotes_rx)
        {
            read_remote(remote);
        }
        (void)attitude_reader.read(attitude);
        // Timestamp after the copies: an IRQ may have delivered a sample after
        // this cycle began, and unsigned age must not mistake it for an old one.
        const auto now = HAL_GetTick();
        control_input input;
        input.now_ms = now;
        // Preserve old input priority: an online DR16 takes precedence over VT03.
        for (unsigned i = 0; i < 2; ++i)
        {
            const auto& value = remotes_rx[i].latest;
            if (remotes_rx[i].enabled &&
                fresh(value, now, user_config::remoter::offline_timeout_ms))
            {
                input.remote = value.data;
                input.source = i == 0 ? remote_source::dr16 : remote_source::vt03;
                input.remote_valid = true;
                input.remote_new_frame = value.sequence != remote_sequences[i];
                remote_sequences[i] = value.sequence;
                break;
            }
        }
        input.pitch = attitude.roll;
        input.yaw = attitude.yaw;
        input.total_yaw = attitude.total_yaw;
        // Euler rates use ESKF roll/pitch before the legacy gimbal-axis mapping.
        constexpr float min_euler_rate_cos_pitch = 1.0e-3f;
        const bool euler_rate_input_valid =
            std::isfinite(attitude.roll) && std::isfinite(attitude.pitch) &&
            std::isfinite(attitude.gyro.x) && std::isfinite(attitude.gyro.y) &&
            std::isfinite(attitude.gyro.z);
        const float cos_pitch = euler_rate_input_valid ? std::cos(attitude.pitch) : 0.0f;
        const bool euler_rate_valid =
            euler_rate_input_valid && std::abs(cos_pitch) >= min_euler_rate_cos_pitch;
        // input.gyro_pitch = 0.0f;
        // input.gyro_yaw = 0.0f;
        // input.gyro_pitch = attitude.gyro.x;
        // input.gyro_yaw = attitude.gyro.z;
        if (euler_rate_valid)
        {
            input.gyro_yaw = (std::sin(attitude.roll) * attitude.gyro.y +
                                 std::cos(attitude.roll) * attitude.gyro.z) /
                             cos_pitch;
            input.gyro_pitch =
                attitude.gyro.x + std::sin(attitude.pitch) * input.gyro_yaw;
        }
        input.imu_valid = attitude.online && attitude.stage == imu::attitude::phase::running &&
                          uint32_t(now - attitude.received_ms) < cfg::imu_timeout_ms &&
                          std::isfinite(attitude.roll) && std::isfinite(attitude.pitch) &&
                          std::isfinite(attitude.yaw) && std::isfinite(attitude.total_yaw) &&
                          std::isfinite(attitude.gyro.x) && std::isfinite(attitude.gyro.z);
                          euler_rate_valid && std::isfinite(input.gyro_pitch) &&
                          std::isfinite(input.gyro_yaw);
        input.vision = vision.data;
        input.vision_valid = fresh(vision, now, cfg::vision_timeout_ms);
        input.lower = lower.data;
        input.lower_valid =
            lower_bus.ready && !lower_recovering && fresh(lower, now, cfg::lower_timeout_ms);
        input.friction_left_speed = friction_left.fdb.velocity;
        input.friction_right_speed = friction_right.fdb.velocity;
        input.friction_left_online =
            motor_bus.ready && !motor_recovering &&
            fresh(motor_received[0], now, cfg::motor_timeout_ms);
        input.friction_right_online =
            motor_bus.ready && !motor_recovering &&
            fresh(motor_received[1], now, cfg::motor_timeout_ms);
        input.pitch_online =
            motor_bus.ready && !motor_recovering &&
            fresh(motor_received[2], now, cfg::motor_timeout_ms);
#if ENABLE_AUTO_ID
        const bool local_stop = !input.remote_valid || input.remote.pause ||
                                input.remote.left_sw == remotes::sw_state::low ||
                                (input.remote.key.CTRL && input.remote.key.Z);
        const bool configuration_allowed =
            !previous_output.armed && previous_output.mode == gimbal_mode::relax &&
            previous_output.pitch_current == 0 && previous_output.lower.yaw_cur == 0 &&
            !previous_output.friction_enabled;
        const bool run_allowed = previous_output.armed && !local_stop && input.imu_valid &&
                                 input.lower_valid && input.pitch_online;
        const bool auto_id_preparation_ready =
            euler_rate_valid && std::isfinite(input.pitch) && std::isfinite(input.gyro_pitch) &&
            std::abs(input.pitch) <= cfg::auto_id_pitch_tolerance &&
            std::abs(input.gyro_pitch) <= cfg::auto_id_pitch_rate_tolerance;
        const auto experiment = auto_id::update({now, g_acq_write_count,
            previous_output.arm_count, input.total_yaw, configuration_allowed, run_allowed,
            auto_id_preparation_ready});
        input.yaw_reference_override = experiment.reference_override;
        input.yaw_reference = experiment.reference_position;
#endif
        const auto output = control.update(input);
        previous_output = output;
        yaw_debug.reference = output.yaw_reference;
        yaw_debug.feedback = input.total_yaw;
        yaw_debug.current = output.lower.yaw_cur;
#if ENABLE_ACQUISITION && !ENABLE_ACQUISITION_TEST
        acquisition::record({static_cast<float>(output.lower.yaw_cur), input.gyro_yaw});
#endif
        ++yaw_debug.sequence;

        pitch.motor_mode =
            output.mode == gimbal_mode::relax ? motor::mode::relax : motor::mode::current;
        pitch.cmd.current = output.pitch_current;
        if (std::abs(output.pitch_current) >= cfg::pitch_current_limit)
        {
            ++diagnostic.pitch_saturations;
        }
#ifdef smc_test_on_friction
        //debug：fric_vel_raw, firc_vel_filtered, surface, err, 等效控制项，等效切换项，最终控制输出，实际电机电流
        // debug_fricl_vel, debug_fricl_vel_filtered, debug_fricl_surface, debug_fricl_err,
        // debug_fricl_equivalent_output, debug_fricl_switching_output,
        // debug_fricl_smc_output, debug_fricl_current_feedback
        const float next_cutoff_hz = debug_fric_cutoff_hz;
        if (next_cutoff_hz != filter_cutoff_hz && std::isfinite(next_cutoff_hz) &&
            next_cutoff_hz > 0.0f && next_cutoff_hz < 0.5f / filter_dt)
        {
            const float k = std::tan(math::pi * next_cutoff_hz * filter_dt);
            const float b = k / (1.0f + k);
            // Reject extreme values whose float-rounded pole is no longer stable.
            if (std::abs(1.0f - 2.0f * b) < 1.0f)
            {
                filter_b = b;
                filter_cutoff_hz = next_cutoff_hz;
            }
        }
        const float left_velocity = low_pass_velocity(friction_left.fdb.velocity,
            input.friction_left_online, filter_b, left_velocity_filter);
        const float right_velocity = low_pass_velocity(friction_right.fdb.velocity,
            input.friction_right_online, filter_b, right_velocity_filter);
#ifdef DEBUG
        debug_fricl_vel_filtered = left_velocity;
        debug_fricr_vel_filtered = -right_velocity;
#endif
        const auto next_smc = friction_smc_config();
        const auto& active_smc = friction_left_smc.configuration();
        if (next_smc.inertia != active_smc.inertia ||
            next_smc.reaching_gain != active_smc.reaching_gain ||
            next_smc.surface_gain != active_smc.surface_gain ||
            next_smc.switching_gain != active_smc.switching_gain ||
            next_smc.boundary_layer != active_smc.boundary_layer ||
            next_smc.saturation_limit != active_smc.saturation_limit ||
            next_smc.output_limit != active_smc.output_limit ||
            next_smc.velocity_integral_limit != active_smc.velocity_integral_limit)
        {
            // configure() validates before resetting; unchanged or invalid values keep state.
            if (friction_left_smc.configure(next_smc))
            {
                (void)friction_right_smc.configure(next_smc);
            }
        }
        if (output.friction_enabled)
        {
            constexpr float dt = cfg::control_period_ms * 0.001f;
            const float left_current = friction_left_smc.update_velocity(
                output.friction_left_speed, left_velocity, dt);
            const float right_current = friction_right_smc.update_velocity(
                output.friction_right_speed, right_velocity, dt);

            if (friction_left_smc.state().valid && friction_right_smc.state().valid)
            {
                friction_left.motor_mode = motor::mode::current;
                friction_right.motor_mode = motor::mode::current;
                // Clamp to C620 protocol range before narrowing a tunable SMC output.
                friction_left.cmd.current = static_cast<int16_t>(
                    std::lround(std::clamp(left_current, -16384.0f, 16384.0f)));
                friction_right.cmd.current = static_cast<int16_t>(
                    std::lround(std::clamp(right_current, -16384.0f, 16384.0f)));
            }
            else
            {
                friction_left_smc.reset();
                friction_right_smc.reset();
                friction_left.motor_mode = motor::mode::relax;
                friction_right.motor_mode = motor::mode::relax;
                friction_left.cmd.current = 0;
                friction_right.cmd.current = 0;
            }
        }
        else
        {
            friction_left_smc.reset();
            friction_right_smc.reset();
            friction_left.motor_mode = motor::mode::relax;
            friction_right.motor_mode = motor::mode::relax;
            friction_left.cmd.current = 0;
            friction_right.cmd.current = 0;
        }
#ifdef DEBUG
        const auto left_smc_debug = read_smc_debug(friction_left_smc,
            friction_left.fdb.torque_current_raw, input.friction_left_online);
        const auto right_smc_debug = read_smc_debug(friction_right_smc,
            friction_right.fdb.torque_current_raw, input.friction_right_online);
        debug_fricl_surface = left_smc_debug.surface;
        debug_fricr_surface = -right_smc_debug.surface;
        debug_fricl_err = left_smc_debug.error;
        debug_fricr_err = -right_smc_debug.error;
        debug_fricl_equivalent_output = left_smc_debug.equivalent_output;
        debug_fricr_equivalent_output = -right_smc_debug.equivalent_output;
        debug_fricl_switching_output = left_smc_debug.switching_output;
        debug_fricr_switching_output = -right_smc_debug.switching_output;
        debug_fricl_smc_output = left_smc_debug.output;
        debug_fricr_smc_output = -right_smc_debug.output;
        debug_fricl_current_feedback = left_smc_debug.current_feedback;
        debug_fricr_current_feedback = -right_smc_debug.current_feedback;
#endif
#else
        friction_left.motor_mode = output.friction_enabled ? motor::mode::vel : motor::mode::relax;
        friction_right.motor_mode = friction_left.motor_mode;
        friction_left.cmd.velocity = output.friction_left_speed;
        friction_right.cmd.velocity = output.friction_right_speed;
        if (!output.friction_enabled)
        {
            friction_left.speed_pid.reset_state(0.0f, friction_left.fdb.velocity);
            friction_right.speed_pid.reset_state(0.0f, friction_right.fdb.velocity);
        }
#endif
#ifdef DEBUG
        debug_fricl_vel = friction_left.fdb.velocity;
        debug_fricr_vel = -friction_right.fdb.velocity;
#endif
        motors.update();
        if (motor_bus.ready && !motor_recovering)
        {
            motors.transmit(static_cast<uint32_t>(bsp::dwt::timeline_us()));
        }
        if (lower_bus.ready)
        {
            // Commands take priority over UI in FDCAN2's two-element TX FIFO.
            const auto command = encode_lower_command(output.lower);
            if (bsp::can::transmit(lower_bus.resource.instance, lower_command_id, command.data(),
                    command.size()) == status::ok)
            {
                const auto ui = encode_lower_ui(output.ui);
                if (bsp::can::transmit(lower_bus.resource.instance, lower_ui_id, ui.data(),
                        ui.size()) != status::ok)
                {
                    ++diagnostic.lower_tx_failures;
                }//
            }
            else
            {
                ++diagnostic.lower_tx_failures;
            }
        }

        // Keep the last valid telemetry snapshot so brief IMU or lower-board gaps do not
        // interrupt the fixed-rate USB stream used by the legacy vision protocol.
        if (input.imu_valid)
        {
            sample<vision_telemetry> next;
            next.data = make_telemetry(attitude, input, output);
            next.received_ms = attitude.received_ms;
            next.valid = true;

            const auto mask = __get_PRIMASK();
            __disable_irq();
            next.sequence = telemetry.sequence + 1;
            telemetry = next;
            __set_PRIMASK(mask);
        }
        deadline += cfg::control_period_ms;
        const auto remaining = static_cast<int32_t>(deadline - tx_time_get());
        if (remaining > 0)
        {
            tx_thread_sleep(static_cast<ULONG>(remaining));
        }
        else
        {
            ++diagnostic.control_overruns;
            tx_thread_sleep(1);
            deadline = tx_time_get();
        }
    }
}

void usb_entry(ULONG)
{
    for (;;)
    {
        sample<vision_telemetry> value;
        {
            const auto mask = __get_PRIMASK();
            __disable_irq();
            value = telemetry;
            __set_PRIMASK(mask);
        }
        if (bsp::usb::connected() && value.valid)
        {
            const auto packet = encode_vision(value.data);
            uint32_t transferred = 0;
            const auto result = bsp::usb::write(packet.data(), packet.size(), transferred,
                cfg::usb_write_timeout_ms);
            if (result != status::ok || transferred != packet.size())
            {
                ++diagnostic.usb_tx_failures;
                if (transferred != 0 && transferred != packet.size())
                {
                    ++diagnostic.usb_partial_writes;
                }
            }
        }
        tx_thread_sleep(cfg::usb_period_ms);
    }
}
} // namespace
} // namespace big_head

extern "C" void app_start()
{
    using namespace big_head;
#ifdef smc_test_on_friction
    const auto smc_config = friction_smc_config();
    if (!friction_left_smc.configure(smc_config) ||
        !friction_right_smc.configure(smc_config))
    {
        Error_Handler();
        return;
    }
#else
    configure_friction_motor(friction_left);
    configure_friction_motor(friction_right);
#endif
    const auto motor_handle = motor_bus.resource.instance;
    if (bsp::dwt::init() != status::ok ||
        !motors.register_motor(friction_left, motor_handle, cfg::friction_left_id) ||
        !motors.register_motor(friction_right, motor_handle, cfg::friction_right_id) ||
        !motors.register_motor(pitch, motor_handle, cfg::pitch_id))
    {
        Error_Handler();
        return;
    }
#if ENABLE_ACQUISITION
    acquisition::init();
#endif
#if ENABLE_AUTO_ID
    auto_id::init(g_acq_write_count);
#endif
    motors.set_period(cfg::control_period_ms * 0.001f);
    if (!motors.set_tx_period(motor_handle, 0x200, cfg::control_period_ms * 1000) ||
        !motors.set_tx_period(motor_handle, 0x1FF, cfg::control_period_ms * 1000) ||
        bsp::can::register_rx_callback(lower_bus.resource.instance,
            bsp::can::rx_callback::bind<can_receive>()) != status::ok)
    {
        Error_Handler();
        return;
    }
    for (auto* bus : {&motor_bus, &lower_bus})
    {
        if (bsp::can::init(bus->resource) != status::ok)
        {
            Error_Handler();
            return;
        }
        bus->ready = true;
        bus->last_attempt_ms = HAL_GetTick() - cfg::recovery_period_ms;
    }
    if (bsp::usb::on_rx(bsp::usb::rx_callback::bind<usb_receive>()) != status::ok ||
        imu::start_bmi088() != status::ok)
    {
        Error_Handler();
        return;
    }
    attitude_reader = imu::attitude::output.subscribe();
    if (!attitude_reader ||
        tx_thread_create(&control_thread, const_cast<CHAR*>("big_head"), control_entry, 0,
            control_stack, sizeof(control_stack), cfg::control_priority, cfg::control_priority,
            TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS ||
        tx_thread_create(&usb_thread, const_cast<CHAR*>("vision_tx"), usb_entry, 0, usb_stack,
            sizeof(usb_stack), cfg::usb_priority, cfg::usb_priority, TX_NO_TIME_SLICE,
            TX_AUTO_START) != TX_SUCCESS)
    {
        Error_Handler();
        return;
    }
#if ENABLE_TASK_DEBUG
    if (!task_debug::start())
    {
        Error_Handler();
    }
#endif
}
