#include "control.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

// #define SMC_TEST_ON_YAW
// #define smc_debug

/*
debug可以看：diagnostic, motor_received, lower_received, remoter
attitude_reader， vision_received， telemetry
*/
// #define SPIN_USED_AS_CHAISSIS_CONTROL

namespace big_head
{
// Debugger writes; the control thread samples these once per cycle while yaw SMC is enabled.
// Keep explicit initializers outside conditional compilation so PnX can validate writes.
volatile float debug_yaw_smc_inertia = 100.0f;
volatile float debug_yaw_smc_reaching_gain = 24.0f;
volatile float debug_yaw_smc_surface_gain = 22.0f;
volatile float debug_yaw_smc_switching_gain = 100.0f;
volatile float debug_yaw_smc_boundary_layer = 0.15f;
volatile float debug_yaw_smc_saturation_limit = 1.0f;
volatile float debug_yaw_smc_output_limit = 20000.0f;
volatile float debug_yaw_smc_position_deadband = 0.005f;
volatile float debug_yaw_smc_velocity_deadband = 0.02f;

// Read-only debugger observations, updated by the control thread.
volatile float debug_yaw_smc_surface = 0.0f;
volatile float debug_yaw_smc_position_error = 0.0f;
volatile float debug_yaw_smc_velocity_error = 0.0f;
volatile float debug_yaw_smc_target_rate = 0.0f;
volatile float debug_yaw_smc_output = 0.0f;

namespace
{
constexpr float pi = 3.14159265358979323846f;
constexpr float control_period_s = 0.001f;
constexpr auto measured_derivative =
    control::pid_mode::position | control::pid_mode::derivative_on_measurement;

bool finite(float value)
{
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7F800000U) != 0x7F800000U;
}

control::pid make_pid(const float values[5], control::pid_mode mode)
{
    return control::pid(values[0], values[1], values[2], values[3], values[4], mode);
}

float wrap_angle(float angle)
{
    return std::remainder(angle, 2.0f * pi);
}

float slew(float current, float target, float step)
{
    return current + std::clamp(target - current, -step, step);
}

#ifndef smc_debug
float feedforward(float velocity, float acceleration, const float parameters[4])
{
    return (parameters[1] * acceleration + parameters[2] * velocity) * parameters[3];
}
#endif

bool finite_attitude(const control_input& input)
{
    return finite(input.pitch) && finite(input.yaw) && finite(input.total_yaw) &&
           finite(input.gyro_pitch) && finite(input.gyro_yaw);
}

control::smc_config yaw_smc_config()
{
    control::smc_config result;
    result.mode = control::smc_mode::exponential;
    result.inertia = debug_yaw_smc_inertia;
    result.reaching_gain = debug_yaw_smc_reaching_gain;
    result.surface_gain = debug_yaw_smc_surface_gain;
    result.switching_gain = debug_yaw_smc_switching_gain;
    result.boundary_layer = debug_yaw_smc_boundary_layer;
    result.saturation_limit = debug_yaw_smc_saturation_limit;
    result.output_limit = debug_yaw_smc_output_limit;
    result.position_deadband = debug_yaw_smc_position_deadband;
    result.velocity_deadband = debug_yaw_smc_velocity_deadband;
    return result;
}

#ifdef SMC_TEST_ON_YAW
bool same_yaw_smc_config(const control::smc_config& left, const control::smc_config& right)
{
    return left.inertia == right.inertia && left.reaching_gain == right.reaching_gain &&
           left.surface_gain == right.surface_gain &&
           left.switching_gain == right.switching_gain &&
           left.boundary_layer == right.boundary_layer &&
           left.saturation_limit == right.saturation_limit &&
           left.output_limit == right.output_limit &&
           left.position_deadband == right.position_deadband &&
           left.velocity_deadband == right.velocity_deadband;
}
#endif

void publish_yaw_smc_debug(const control::smc& instance)
{
    const auto& state = instance.state();
    debug_yaw_smc_surface = state.valid ? state.surface : 0.0f;
    debug_yaw_smc_position_error = state.valid ? state.position_error : 0.0f;
    debug_yaw_smc_velocity_error = state.valid ? state.velocity_error : 0.0f;
    debug_yaw_smc_target_rate = state.valid ? state.target_rate : 0.0f;
    debug_yaw_smc_output = state.valid ? state.output : 0.0f;
}
} // namespace

controller::controller(const control_parameters& parameters)
    : config_(parameters),
      yaw_position_(make_pid(parameters.yaw_position_pid, measured_derivative)),
      yaw_velocity_(make_pid(parameters.yaw_velocity_pid, control::pid_mode::position)),
      yaw_smc_(yaw_smc_config()),
      pitch_position_(make_pid(parameters.pitch_position_pid, measured_derivative)),
      pitch_velocity_(make_pid(parameters.pitch_velocity_pid, measured_derivative)),
      gimbal_only_(parameters.gimbal_only_default)
{
}

float controller::scalar_filter::update(float sample, const float parameters[2])//改成一阶kalman，不要这么写
{
    const float predicted_covariance = covariance + parameters[0];
    const float gain = predicted_covariance / (predicted_covariance + parameters[1]);
    value += gain * (sample - value);
    covariance = (1.0f - gain) * predicted_covariance;
    return value;
}

void controller::scalar_filter::reset(float sample)
{
    value = sample;
    covariance = 0.02f;
}

void controller::reset_gimbal(const control_input& input)
{
    const bool valid = finite_attitude(input);
    yaw_reference_ = valid ? input.total_yaw : 0.0f;
    pitch_reference_ = valid ? input.pitch : 0.0f;
    yaw_position_.reset_state(yaw_reference_, yaw_reference_);
    yaw_velocity_.reset_state(0.0f, valid ? input.gyro_yaw : 0.0f);
    yaw_smc_.reset();
    publish_yaw_smc_debug(yaw_smc_);
    pitch_position_.reset_state(pitch_reference_, pitch_reference_);
    pitch_velocity_.reset_state(0.0f, valid ? input.gyro_pitch : 0.0f);
    yaw_held_ = false;
    pitch_held_ = false;
    auto_fire_active_ = false;
    mode_ = gimbal_mode::relax;
}

void controller::reset_remote(const control_input& input)
{
    source_ = input.remote_valid ? input.source : remote_source::none;
    previous_remote_ = input.remote;
    armed_ = false;
    relaxed_seen_ = input.remote_valid && input.remote.left_sw == remotes::sw_state::low;
    shooter_ = shooter_mode::closed;
    high_frequency_ = true;
    aim_rune_ = false;
    gimbal_only_ = config_.gimbal_only_default;
    leg_level_ = 0;
    keyboard_vx_ = 0.0f;
    keyboard_vy_ = 0.0f;
    wheel_fire_armed_ = finite(input.remote.wheel) &&
                        std::fabs(input.remote.wheel) <= config_.vt03_wheel_release_threshold;
    wheel_fire_requested_ = false;
    auto_fire_blocked_ = false;
    mouse_yaw_.reset();
    mouse_pitch_.reset();
    reset_gimbal(input);
}

control_output controller::update(const control_input& input)
{
    control_output output{};
    output.bullet_count = bullet_count_;
    output.arm_count = arm_count_;
    if (!input.remote_valid || input.source == remote_source::none || input.source != source_)
    {
        // A takeover must not inherit the other operator's toggles or button edges.
        reset_remote(input);
        return output;
    }

    const auto& remote = input.remote;
    const bool new_frame = input.remote_new_frame;
    const bool relaxed = remote.left_sw == remotes::sw_state::low || remote.pause;
    if (relaxed)
    {
        relaxed_seen_ = true;
        armed_ = false;
    }
    else if (new_frame)
    {
        const bool switch_armed =
            relaxed_seen_ && previous_remote_.left_sw == remotes::sw_state::low;
        const bool keyboard_armed = remote.key.CTRL && remote.key.X && !previous_remote_.key.X;
        if (switch_armed || keyboard_armed)
        {
            armed_ = true;
            ++arm_count_;
        }
    }
    if (remote.key.CTRL && remote.key.Z)
    {
        armed_ = false;
    }

    bool wheel_fire_edge = false;
    if (new_frame && input.source == remote_source::vt03)
    {
        if (!finite(remote.wheel))
        {
            wheel_fire_armed_ = false;
        }
        else
        {
            const float wheel = std::fabs(remote.wheel);
            if (wheel <= config_.vt03_wheel_release_threshold)
            {
                wheel_fire_armed_ = true;
            }
            else if (wheel >= config_.vt03_wheel_fire_threshold)
            {
                wheel_fire_edge = wheel_fire_armed_;
                wheel_fire_armed_ = false;
            }
        }
    }

    bool turn = false;
    bool jump = false;
    bool fly = false;
    bool stair = false;
    if (armed_ && new_frame)
    {
        if (input.source == remote_source::vt03)
        {
            if (remote.fn_1 && !previous_remote_.fn_1)
            {
                shooter_ = shooter_mode::closed;
            }
            else if (remote.fn_2 && !previous_remote_.fn_2)
            {
                shooter_ = static_cast<shooter_mode>((static_cast<unsigned>(shooter_) + 1U) % 3U);
            }
            if (wheel_fire_edge && shooter_ == shooter_mode::warm)
            {
                wheel_fire_requested_ = true;
                auto_fire_blocked_ = false;
            }
        }
        if (remote.key.Q && !previous_remote_.key.Q)
        {
            leg_level_ = std::max<int8_t>(0, leg_level_ - 1);
        }
        if (remote.key.E && !previous_remote_.key.E)
        {
            leg_level_ = std::min<int8_t>(2, leg_level_ + 1);
        }
        if (remote.key.X && !previous_remote_.key.X && !remote.key.CTRL)
        {
            high_frequency_ = !high_frequency_;
        }
        if (remote.key.F && !previous_remote_.key.F)
        {
            aim_rune_ = !aim_rune_;
            if (remote.key.CTRL)
            {
                gimbal_only_ = !gimbal_only_;
            }
        }
        turn = remote.key.R && !previous_remote_.key.R;
        jump = remote.key.C && !previous_remote_.key.C;
        fly = remote.key.G && !previous_remote_.key.G;
        stair = remote.key.V && !previous_remote_.key.V;
    }
    if (input.source == remote_source::dr16)
    {
        shooter_ = static_cast<shooter_mode>(remote.right_sw);
    }
    if (new_frame)
    {
        previous_remote_ = remote;
    }
    output.arm_count = arm_count_;

    const bool ready = armed_ && input.imu_valid && finite_attitude(input) && input.pitch_online;
    if (!ready)
    {
        shooter_ = shooter_mode::closed;
        leg_level_ = 0;
        aim_rune_ = false;
        keyboard_vx_ = 0.0f;
        keyboard_vy_ = 0.0f;
        wheel_fire_requested_ = false;
        auto_fire_blocked_ = false;
        mouse_yaw_.reset();
        mouse_pitch_.reset();
        reset_gimbal(input);
        return output;
    }

    output.armed = true;
    output.auto_aim = config_.auto_aim_default || remote.mouse_right || remote.button;
    output.auto_shoot = config_.auto_shoot_default || (output.auto_aim && remote.key.CTRL);
    output.aim_rune = aim_rune_;
    const bool spin = remote.key.SHIFT || remote.left_sw == remotes::sw_state::up;
#ifdef SPIN_USED_AS_CHAISSIS_CONTROL
    if (spin)
    {
        gimbal_only_ = false;
        const float leg_input =
            finite(remote.left_x) ? std::clamp(remote.left_x, -1.0f, 1.0f) : 0.0f;
        leg_level_ = static_cast<int8_t>(std::lround(leg_input + 1.0f));
    }
#else
    if (spin)
    {
        leg_level_ = 0;
    }
#endif
    const float keyboard_x = static_cast<float>(remote.key.W) - remote.key.S;
    const float keyboard_y = static_cast<float>(remote.key.D) - remote.key.A;
    keyboard_vx_ = slew(keyboard_vx_, keyboard_x, config_.keyboard_slew_per_tick);
    keyboard_vy_ = slew(keyboard_vy_, keyboard_y, config_.keyboard_slew_per_tick);
    if (input.lower_valid)
    {
        output.lower.ifmove = true;
        output.lower.ifspin = spin;
        output.lower.ifjump = jump;
        output.lower.ifturn = turn;
        output.lower.iffly = fly;
        output.lower.ifstair = stair;
        output.lower.ifgimbalonly = gimbal_only_;
        output.lower.len_level = leg_level_;
        output.lower.vx = static_cast<int8_t>((keyboard_vx_ + remote.left_y) * 10.0f);
#ifdef SPIN_USED_AS_CHAISSIS_CONTROL
        const float remote_vy = spin ? 0.0f : remote.left_x;
        output.lower.vy = static_cast<int8_t>((keyboard_vy_ + remote_vy) * 10.0f);
#else
        output.lower.vy = static_cast<int8_t>((keyboard_vy_ + remote.left_x) * 10.0f);
#endif
    }
    output.ui.reset = remote.key.B;
    output.ui.bulletfreq = high_frequency_ && !aim_rune_;
    output.ui.aim_rune = aim_rune_;

    const auto& vision = input.vision;
    const bool finite_vision = finite(vision.yaw) && finite(vision.yaw_vel) &&
                               finite(vision.yaw_acc) && finite(vision.pitch) &&
                               finite(vision.pitch_vel) && finite(vision.pitch_acc);
    const float predicted_yaw = vision.yaw + vision.yaw_vel * config_.yaw_feedforward[0];
    // Preserve the legacy +/-90 degree acquisition window, including the wrap at +/-pi.
    const bool target_accepted = input.vision_valid && finite_vision && output.auto_aim &&
                                 std::fabs(wrap_angle(predicted_yaw - input.yaw)) <= pi * 0.5f;
    const gimbal_mode requested_mode =
        target_accepted ? gimbal_mode::automatic : gimbal_mode::manual;
    const bool mode_changed = mode_ != requested_mode;
    if (mode_changed)
    {
        reset_gimbal(input);
        mode_ = requested_mode;
        vision_yaw_.reset(predicted_yaw);
        vision_pitch_.reset(vision.pitch + vision.pitch_vel * config_.pitch_feedforward[0]);
        if (mode_ == gimbal_mode::manual)
        {
            // AUTO does not consume mouse displacement. Do not replay the old
            // manual filter state when vision releases control.
            mouse_yaw_.reset();
            mouse_pitch_.reset();
        }
    }

    float yaw_speed_reference = 0.0f;
    float pitch_speed_reference = 0.0f;
    float yaw_effort_ff = 0.0f;
    float pitch_effort_ff = 0.0f;
    bool pitch_reachable = false;
    const bool yaw_ready = input.lower_valid && (input.lower.inited || gimbal_only_);
#ifdef smc_debug
    constexpr float sine_amplitude = 0.06f;
    constexpr float sine_frequency_hz = 6.0f;
    constexpr uint32_t sine_phase_wrap_ms = 500U;
    constexpr float sine_angular_frequency = 2.0f * pi * sine_frequency_hz;
    const float sine_time = static_cast<float>(input.now_ms % sine_phase_wrap_ms) * 0.001f;
    const float sine_phase = sine_angular_frequency * sine_time;
    const float yaw_velocity_reference =
        sine_amplitude * sine_angular_frequency * std::cos(sine_phase);
    const float yaw_acceleration_reference =
        -sine_amplitude * sine_angular_frequency * sine_angular_frequency * std::sin(sine_phase);
    const float prediction_time = config_.yaw_feedforward[0];
    yaw_reference_ = sine_amplitude * std::sin(sine_phase);
    const float predicted_yaw_reference =
        yaw_reference_ + yaw_velocity_reference * prediction_time +
        0.5f * yaw_acceleration_reference * prediction_time * prediction_time;
    yaw_speed_reference =
        yaw_velocity_reference + yaw_acceleration_reference * prediction_time;
    pitch_reference_ = 0.0f;

    pitch_position_.mode = measured_derivative;
    pitch_position_.max_out = config_.pitch_position_pid[3];
    if (!input.yaw_reference_override)
    {
        pitch_position_.ref = pitch_reference_;
        pitch_position_.fdb = input.pitch;
        pitch_position_.update();
        pitch_speed_reference = pitch_position_.result;
    }
#else
    if (mode_ == gimbal_mode::automatic)
    {
        const float unwrapped_vision =
            vision_yaw_.value + wrap_angle(predicted_yaw - vision_yaw_.value);
        const float filtered_yaw = vision_yaw_.update(unwrapped_vision, config_.vision_filter);
        yaw_reference_ = input.total_yaw + wrap_angle(filtered_yaw - input.yaw);
        const float predicted_pitch =
            vision.pitch + vision.pitch_vel * config_.pitch_feedforward[0];
        pitch_reference_ = std::clamp(-vision_pitch_.update(predicted_pitch, config_.vision_filter),
            config_.pitch_min, config_.pitch_max);
        const bool pitch_clipped =
            -predicted_pitch < config_.pitch_min || -predicted_pitch > config_.pitch_max;
        pitch_reachable = finite(predicted_pitch) && !pitch_clipped;
        // Keep the old vision convention: pitch position is negated, pitch velocity is not.
        const float pitch_velocity = pitch_clipped ? 0.0f : vision.pitch_vel;
        yaw_position_.mode = control::pid_mode::delta;
        pitch_position_.mode = control::pid_mode::delta;
        // Clamp once after adding velocity feedforward, as in the old two-DOF outer loop.
        yaw_position_.max_out = std::numeric_limits<float>::max();
        pitch_position_.max_out = std::numeric_limits<float>::max();
        yaw_position_.ref = yaw_reference_;
        yaw_position_.fdb = input.total_yaw;
        yaw_position_.update((vision.yaw_vel - input.gyro_yaw) * control_period_s);
        if (!input.yaw_reference_override)
        {
            pitch_position_.ref = pitch_reference_;
            pitch_position_.fdb = input.pitch;
            pitch_position_.update((pitch_velocity - input.gyro_pitch) * control_period_s);
        }
        yaw_speed_reference = std::clamp(vision.yaw_vel + yaw_position_.result,
            -config_.yaw_position_pid[3], config_.yaw_position_pid[3]);
        if (!input.yaw_reference_override)
        {
            pitch_speed_reference = std::clamp(pitch_velocity + pitch_position_.result,
                -config_.pitch_position_pid[3], config_.pitch_position_pid[3]);
        }
        yaw_effort_ff = feedforward(vision.yaw_vel, -vision.yaw_acc, config_.yaw_feedforward);
        if (!pitch_clipped)
        {
            pitch_effort_ff =
                feedforward(vision.pitch_vel, -vision.pitch_acc, config_.pitch_feedforward);
        }
    }
    else
    {
        const float dyaw =
            mouse_yaw_.update(remote.mouse_x * config_.mouse_yaw_scale, config_.manual_yaw_filter) +
            remote.right_x;
        const float dpitch = mouse_pitch_.update(remote.mouse_y * config_.mouse_pitch_scale,
                                 config_.manual_pitch_filter) +
                             remote.right_y;
        if (std::fabs(dyaw) < config_.manual_deadband)
        {
            if (!yaw_held_)
            {
                yaw_reference_ = input.total_yaw;
                yaw_held_ = true;
            }
        }
        else
        {
            yaw_held_ = false;
            yaw_reference_ = input.total_yaw - dyaw * config_.manual_angle_scale;
        }
        if (std::fabs(dpitch) < config_.manual_deadband)
        {
            if (!pitch_held_)
            {
                pitch_reference_ = input.pitch;
                pitch_held_ = true;
            }
        }
        else
        {
            pitch_held_ = false;
            pitch_reference_ = input.pitch - dpitch * config_.manual_angle_scale;
        }
        if (turn)
        {
            yaw_reference_ = input.total_yaw + pi;
            yaw_held_ = true;
#ifdef SMC_TEST_ON_YAW
            // The target step is intentional; do not interpret pi radians in one tick as velocity.
            yaw_smc_.reset();
#endif
        }
        if (!gimbal_only_ && (!input.lower_valid || !input.lower.inited))
        {
            yaw_reference_ = input.total_yaw;
            yaw_held_ = false;
            pitch_reference_ = 0.0f;
        }
        pitch_reference_ = std::clamp(pitch_reference_, config_.pitch_min, config_.pitch_max);
        yaw_position_.mode = measured_derivative;
        pitch_position_.mode = measured_derivative;
        yaw_position_.max_out = config_.yaw_position_pid[3];
        pitch_position_.max_out = config_.pitch_position_pid[3];
        yaw_position_.ref = yaw_reference_;
        yaw_position_.fdb = input.total_yaw;
        yaw_position_.update();
        if (!input.yaw_reference_override)
        {
            pitch_position_.ref = pitch_reference_;
            pitch_position_.fdb = input.pitch;
            pitch_position_.update();
        }
        yaw_speed_reference = yaw_position_.result;
        if (!input.yaw_reference_override)
        {
            pitch_speed_reference = pitch_position_.result;
        }
    }
#endif

    if (input.yaw_reference_override)
    {
        yaw_reference_ = input.yaw_reference;
        yaw_held_ = true;
        yaw_position_.mode = measured_derivative;
        yaw_position_.max_out = config_.yaw_position_pid[3];
        yaw_position_.ref = yaw_reference_;
        yaw_position_.fdb = input.total_yaw;
        yaw_position_.update();
        yaw_speed_reference = yaw_position_.result;
        yaw_effort_ff = 0.0f;

        pitch_reference_ = 0.0f;
        pitch_position_.mode = measured_derivative;
        pitch_position_.max_out = config_.pitch_position_pid[3];
        pitch_position_.ref = pitch_reference_;
        pitch_position_.fdb = input.pitch;
        pitch_position_.update();
        pitch_speed_reference = pitch_position_.result;
        pitch_effort_ff = 0.0f;
        shooter_ = shooter_mode::closed;
    }

    if (mode_changed)
    {
        yaw_velocity_.reset_state(yaw_speed_reference, input.gyro_yaw);
        pitch_velocity_.reset_state(pitch_speed_reference, input.gyro_pitch);
    }
    yaw_velocity_.ref = yaw_speed_reference;
    yaw_velocity_.fdb = input.gyro_yaw;
    yaw_velocity_.update();
    pitch_velocity_.ref = pitch_speed_reference;
    pitch_velocity_.fdb = input.gyro_pitch;
    pitch_velocity_.update();
#ifdef SMC_TEST_ON_YAW
    const auto next_yaw_smc = yaw_smc_config();
    if (!same_yaw_smc_config(next_yaw_smc, yaw_smc_.configuration()))
    {
        (void)yaw_smc_.configure(next_yaw_smc);
    }
#ifdef smc_debug
    const float yaw_feedback = yaw_smc_.update_position(
        predicted_yaw_reference, yaw_speed_reference, yaw_acceleration_reference,
        input.total_yaw, input.gyro_yaw, control_period_s);
#else
    const float yaw_feedback = yaw_smc_.update_position(
        yaw_reference_, input.total_yaw, input.gyro_yaw, control_period_s);
#endif
    publish_yaw_smc_debug(yaw_smc_);
    const float yaw_effort = -(yaw_feedback + yaw_effort_ff);
#else
    const float yaw_effort = -(yaw_velocity_.result + yaw_effort_ff);
#endif
#ifdef SMC_TEST_ON_YAW
    const bool yaw_control_valid = yaw_smc_.state().valid;
#else
    constexpr bool yaw_control_valid = true;
#endif
    if (yaw_ready && yaw_control_valid && finite(yaw_effort))
    {
        output.lower.yaw_cur = static_cast<int16_t>(
            std::clamp(yaw_effort, -config_.yaw_current_limit, config_.yaw_current_limit));
    }
    else
    {
#ifdef SMC_TEST_ON_YAW
        yaw_smc_.reset();
        publish_yaw_smc_debug(yaw_smc_);
#endif
        yaw_position_.reset_state(input.total_yaw, input.total_yaw);
        yaw_velocity_.reset_state(yaw_speed_reference, input.gyro_yaw);
        yaw_held_ = false;
    }
    const float gravity =
        mode_ == gimbal_mode::automatic ? config_.pitch_gravity_auto : config_.pitch_gravity_manual;
    const float pitch_effort =
        (pitch_velocity_.result + pitch_effort_ff) * config_.pitch_current_scale +
        gravity * std::cos(input.pitch);
    if (!finite(pitch_effort))
    {
        reset_gimbal(input);
        return control_output{};
    }
    output.pitch_current = static_cast<int16_t>(
        std::clamp(pitch_effort, -config_.pitch_current_limit, config_.pitch_current_limit));
    output.mode = mode_;
    output.yaw_reference = yaw_reference_;
    output.pitch_reference = pitch_reference_;

    const bool wheels_online = input.friction_left_online && input.friction_right_online &&
                               finite(input.friction_left_speed) &&
                               finite(input.friction_right_speed);
    if (shooter_ == shooter_mode::closed || !wheels_online || !input.lower_valid)
    {
        wheel_fire_requested_ = false;
        auto_fire_active_ = false;
        auto_fire_blocked_ = false;
        return output;
    }
    output.friction_enabled = true;
    output.friction_left_speed = config_.friction_speed;
    output.friction_right_speed = -config_.friction_speed;
    const float left_speed = std::fabs(input.friction_left_speed);
    const float right_speed = std::fabs(input.friction_right_speed);
    const bool wheels_ready =
        input.friction_left_speed >= config_.friction_speed * config_.friction_ready_ratio &&
        -input.friction_right_speed >= config_.friction_speed * config_.friction_ready_ratio;
    const bool heat_ready = input.lower.heatlimit > 0 &&
                            input.lower.heatnow < input.lower.heatlimit * config_.heat_fraction;
    const bool manual_fire = shooter_ == shooter_mode::warm && remote.mouse_left;
    const bool check_fire = shooter_ == shooter_mode::fire;
    const bool aim_ready =
        mode_ == gimbal_mode::automatic && yaw_ready && pitch_reachable &&
        std::fabs(yaw_reference_ - input.total_yaw) < config_.fire_angle_tolerance &&
        std::fabs(pitch_reference_ - input.pitch) < config_.fire_angle_tolerance;
    const bool automatic_request =
        output.auto_shoot && ((target_accepted && vision.mode == 2 && aim_ready) || check_fire);
    const bool single_fire_request = automatic_request || wheel_fire_requested_;
    if (!single_fire_request)
    {
        auto_fire_blocked_ = false;
    }
    if (!heat_ready || !wheels_ready)
    {
        wheel_fire_requested_ = false;
        auto_fire_active_ = false;
        return output;
    }
    const int8_t normal_speed =
        (!high_frequency_ || aim_rune_) ? config_.trigger_low : config_.trigger_high;
    if (manual_fire)
    {
        wheel_fire_requested_ = false;
        auto_fire_active_ = false;
        auto_fire_blocked_ = false;
        output.lower.tri_spd = remote.key.CTRL ? config_.trigger_reverse : normal_speed;
    }
    else if (output.auto_shoot || wheel_fire_requested_)
    {
        // The wheel request stays latched for one shot. Without it, target loss cancels a
        // vision shot.
        if (!single_fire_request)
        {
            auto_fire_active_ = false;
        }
        if (!auto_fire_active_ && single_fire_request && !auto_fire_blocked_)
        {
            auto_fire_active_ = true;
            auto_fire_start_ms_ = input.now_ms;
            friction_left_peak_ = left_speed;
            friction_right_peak_ = right_speed;
        }
        if (auto_fire_active_)
        {
            friction_left_peak_ = std::max(friction_left_peak_, left_speed);
            friction_right_peak_ = std::max(friction_right_peak_, right_speed);
            const bool dropped = friction_left_peak_ - left_speed >= config_.friction_drop ||
                                 friction_right_peak_ - right_speed >= config_.friction_drop;
            const bool timed_out =
                input.now_ms - auto_fire_start_ms_ >= config_.auto_fire_timeout_ms;
            if (dropped || timed_out)
            {
                auto_fire_active_ = false;
                wheel_fire_requested_ = false;
                auto_fire_blocked_ = timed_out && automatic_request;
                if (dropped)
                {
                    ++bullet_count_;
                }
            }
            else
            {
                output.lower.tri_spd = normal_speed;
            }
        }
    }
    else if (check_fire)
    {
        auto_fire_active_ = false;
        output.lower.tri_spd = config_.trigger_continuous;
    }
    else
    {
        auto_fire_active_ = false;
    }
    output.auto_fire = auto_fire_active_;
    output.bullet_count = bullet_count_;
    output.ui.fire = output.lower.tri_spd > 0;
    return output;
}
} // namespace big_head
