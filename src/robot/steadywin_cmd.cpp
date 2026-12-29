#include "steadywin_cmd.hpp"

#include "can_utils.hpp"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>

bool SteadywinCMD::set_axis_states(uint32_t state)
{
    bool success = true;
    
    for (uint32_t i = 0; i < 12; i++)
    {
        if (!steadywin_detail::send_axis_state(can_socket, motors[i].node_id, state))
        {
            if (state == steadywin_detail::AXIS_STATE_IDLE)
            {
                Log("ERROR: Failed to set CAN node %u to idle: %s", motors[i].node_id, std::strerror(errno));
                success = false;
            }
            else
            {
                Log("ERROR: Failed to enable CAN node %u: %s", motors[i].node_id, std::strerror(errno));
                return false;
            }
        }
    }

    return success;
}

bool SteadywinCMD::create()
{
    auto joint_names = parameter("joint_names").asStringArray().getStrict(12, 12);
    if (!joint_names) return false;

    auto motor_params = parameterSpaceArray("can.motors");
    if (motor_params.size() != 12) LOG_RETURN_FALSE("ERROR: parameter array can.motors only contains %d instead of 12 elements", motor_params.size());

    for (uint32_t i = 0; i < 12; i++)
    {
        auto node_id      = motor_params[i].parameter("node_id")   .asInt()   .getStrict(1, steadywin_detail::MAX_NODE_ID);
        auto invert       = motor_params[i].parameter("invert")    .asBool()  .getStrict();
        auto pos_offset = motor_params[i].parameter("pos_offset").asDouble().getStrict(-2.0*M_PI, 2.0*M_PI);

        auto pos_min    = motor_params[i].parameter("pos_min")   .asDouble().getStrict(-M_PI, M_PI);
        auto pos_max    = motor_params[i].parameter("pos_max")   .asDouble().getStrict(-M_PI, M_PI);
        auto vel_max    = motor_params[i].parameter("vel_max")   .asDouble().getStrict(-steadywin_detail::MIT_VELOCITY_MAX_RAD_PER_SECOND, steadywin_detail::MIT_VELOCITY_MAX_RAD_PER_SECOND);
        auto ff_max     = motor_params[i].parameter("ff_max")    .asDouble().getStrict(-steadywin_detail::MIT_TORQUE_MAX_NM, steadywin_detail::MIT_TORQUE_MAX_NM);
        auto kp_max     = motor_params[i].parameter("kp_max")    .asDouble().getStrict(steadywin_detail::MIT_KP_MIN, steadywin_detail::MIT_KP_MAX);
        auto kd_max     = motor_params[i].parameter("kd_max")    .asDouble().getStrict(steadywin_detail::MIT_KD_MIN, steadywin_detail::MIT_KD_MAX);

        if (!node_id || !invert || !pos_offset || !pos_min || !pos_max || !vel_max || !ff_max || !kp_max || !kd_max) return false;
        if (*pos_min > *pos_max) LOG_RETURN_FALSE("ERROR: pos_min (%f) > pos_max (%f) for motor of joint %s", *pos_min, *pos_max, joint_names->at(i).c_str());

        motors[i].joint_name = joint_names->at(i);
        motors[i].node_id          = *node_id;
        motors[i].inversion_factor = (*invert ? -1.0 : 1.0);
        motors[i].pos_offset       = *pos_offset;

        motors[i].bounds.pos_min = *pos_min;   motors[i].bounds.pos_max = *pos_max;
        motors[i].bounds.vel_max = *vel_max;   motors[i].bounds.ff_max  = *ff_max;
        motors[i].bounds.kp_max  = *kp_max;    motors[i].bounds.kd_max  = *kd_max;
    }

    auto bus_name = parameter("can.bus_name").asString().getStrict(false, IFNAMSIZ - 1);
    if (!bus_name) return false;

    can_socket = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (can_socket < 0) { Log("ERROR: Failed to create CAN socket: %s", std::strerror(errno)); return false; }

    #define LOG_CLOSE(format, ...) {Log(format, ##__VA_ARGS__); close(can_socket); return false;}

    int flags = fcntl(can_socket, F_GETFL, 0); if (flags < 0) LOG_CLOSE("ERROR: Failed to get CAN socket flags: %s", std::strerror(errno));

    if (fcntl(can_socket, F_SETFL, flags | O_NONBLOCK) < 0) LOG_CLOSE("ERROR: Failed to set CAN socket flags: %s", std::strerror(errno));

    struct ifreq ifr{};
    std::strncpy(ifr.ifr_name, bus_name->c_str(), IFNAMSIZ - 1);
    if (ioctl(can_socket, SIOCGIFINDEX, &ifr) < 0) LOG_CLOSE("ERROR: Failed to find CAN interface '%s': %s", bus_name->c_str(), std::strerror(errno));

    struct sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(can_socket, (struct sockaddr *)&addr, sizeof(addr)) < 0) LOG_CLOSE("ERROR: Failed to bind CAN interface '%s': %s", bus_name->c_str(), std::strerror(errno));

    if (!set_axis_states(steadywin_detail::AXIS_STATE_IDLE)) {close(can_socket); return false;}
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    for (uint32_t i = 0; i < 12; i++)
    {
        uint8_t mode_data[CAN_MAX_DLEN]{};
        steadywin_detail::encode_u32_le(steadywin_detail::MODE_POSITION, mode_data);
        steadywin_detail::encode_u32_le(steadywin_detail::MODE_INPUT_MIT, mode_data + 4);

        if (!steadywin_detail::send_can_frame(can_socket, (motors[i].node_id << 5) + steadywin_detail::CMD_SET_CONTROLLER_MODES, mode_data))
            LOG_CLOSE("ERROR: Failed to configure MIT control mode for CAN node %u: %s", motors[i].node_id, std::strerror(errno));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    std::array<bool, 12> state_received;
    for (uint32_t i = 0; i < 12; i++)
    {
        state_received[i] = false;

        if (!steadywin_detail::send_rtr_frame(can_socket, (motors[i].node_id << 5) | steadywin_detail::CMD_GET_ENCODER_ESTIMATES))
            LOG_CLOSE("ERROR: Failed to request startup encoder state from CAN node %u: %s", motors[i].node_id, std::strerror(errno));
    }

    const auto timeout = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    
    while (std::chrono::steady_clock::now() < timeout && std::find(state_received.begin(), state_received.end(), false) != state_received.end())
    {
        struct can_frame frame{};
        const ssize_t nbytes = ::recv(can_socket, &frame, sizeof(frame), MSG_DONTWAIT);

        if (nbytes < 0)
        {
            if (errno == EAGAIN || errno == EWOULDBLOCK)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            if (errno == EINTR) continue;
        
            LOG_CLOSE("ERROR: Failed to receive startup encoder state: %s", std::strerror(errno));
        }

        if (static_cast<size_t>(nbytes) < sizeof(struct can_frame) || (frame.can_id & (CAN_RTR_FLAG | CAN_EFF_FLAG)) != 0) continue;

        uint32_t arbitration_id = frame.can_id & CAN_SFF_MASK;
        uint32_t node_id = arbitration_id >> 5;
        uint32_t command_id = arbitration_id & 0x1f;

        if (command_id != steadywin_detail::CMD_GET_ENCODER_ESTIMATES) continue;
        if (frame.can_dlc < 8) continue;

        for (uint32_t i = 0; i < 12; i++)
        {
            if (motors[i].node_id == node_id)
            {
                double rotor_position_revolutions = steadywin_detail::decode_f32_le(frame.data);
                double rotor_velocity_revolutions_per_second = steadywin_detail::decode_f32_le(frame.data + 4);

                if (!std::isfinite(rotor_position_revolutions) || !std::isfinite(rotor_velocity_revolutions_per_second)) continue;

                motors[i].hw_state.pos = steadywin_detail::rotor_revolutions_to_joint_radians(rotor_position_revolutions);
                motors[i].hw_state.vel = steadywin_detail::rotor_revolutions_per_second_to_joint_radians_per_second(rotor_velocity_revolutions_per_second);

                state_received[i] = true;
                break;
            }
        }
    }

    for (uint32_t i = 0; i < 12; i++) if (!state_received[i])
        LOG_CLOSE("ERROR: No valid startup encoder state received from CAN node %u", motors[i].node_id);

    for (uint32_t i = 0; i < 12; ++i)
    {
        uint8_t data[CAN_MAX_DLEN];
        steadywin_detail::encode_mit_control(motors[i].hw_state.pos, motors[i].hw_state.vel, 0.0, 0.0, 0.0, data);

        if (!steadywin_detail::send_can_frame(can_socket, (motors[i].node_id << 5) + steadywin_detail::CMD_MIT_CONTROL, data))
            LOG_CLOSE("ERROR: Failed to send initializing MIT command to motor of joint '%s' with CAN node %u: %s", motors[i].joint_name.c_str(), motors[i].node_id, std::strerror(errno));
    }

    if (!set_axis_states(steadywin_detail::AXIS_STATE_CLOSED_LOOP))
    {
        set_axis_states(steadywin_detail::AXIS_STATE_IDLE);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        close(can_socket); return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    return true;
}

void SteadywinCMD::destroy()
{
    set_axis_states(steadywin_detail::AXIS_STATE_IDLE);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    close(can_socket);
}

bool SteadywinCMD::read_feedback(JointStates& js)
{
    return false;
}

void SteadywinCMD::write_commands(const std::array<joint_pd_values, 4>& cmd_values)
{
    for (uint32_t i = 0; i < 12; i++)
    {
        motors[i].cmd.pos = cmd_values[i/3].q_target[i%3];
        motors[i].cmd.vel = cmd_values[i/3].q_dot_target[i%3];
        motors[i].cmd.ff  = cmd_values[i/3].ff_torque[i%3];
        motors[i].cmd.kp  = cmd_values[i/3].kp(i%3, i%3);
        motors[i].cmd.kd  = cmd_values[i/3].kd(i%3, i%3);

        bool invalid = false;

        if (!std::isfinite(motors[i].cmd.pos)) { invalid = true; Log("ERROR: invalid position (%d) for motor of joint '%s'",               motors[i].cmd.pos, motors[i].joint_name.c_str()); }
        if (!std::isfinite(motors[i].cmd.vel)) { invalid = true; Log("ERROR: invalid velocity (%d) for motor of joint '%s'",               motors[i].cmd.vel, motors[i].joint_name.c_str()); }
        if (!std::isfinite(motors[i].cmd.ff))  { invalid = true; Log("ERROR: invalid feedforward torque (%d) for motor of joint '%s'",     motors[i].cmd.ff,  motors[i].joint_name.c_str()); }
        if (!std::isfinite(motors[i].cmd.kp))  { invalid = true; Log("ERROR: invalid proportional constant (%d) for motor of joint '%s'",  motors[i].cmd.kp,  motors[i].joint_name.c_str()); }
        if (!std::isfinite(motors[i].cmd.kd))  { invalid = true; Log("ERROR: invalid derivative constant (%d) for motor of joint '%s'",    motors[i].cmd.kd,  motors[i].joint_name.c_str()); }

        if (invalid) {motors[i].cmd.pos = 0; motors[i].cmd.vel = 0; motors[i].cmd.ff = 0; motors[i].cmd.kp = 0; motors[i].cmd.kd = 0;}

        motors[i].cmd.pos = std::clamp(motors[i].cmd.pos, motors[i].bounds.pos_min,  motors[i].bounds.pos_max);
        motors[i].cmd.vel = std::clamp(motors[i].cmd.vel, -motors[i].bounds.vel_max, motors[i].bounds.vel_max);
        motors[i].cmd.ff  = std::clamp(motors[i].cmd.ff,  -motors[i].bounds.ff_max,  motors[i].bounds.ff_max);
        motors[i].cmd.kp  = std::clamp(motors[i].cmd.kp,  0.0,                       motors[i].bounds.kp_max);
        motors[i].cmd.kd  = std::clamp(motors[i].cmd.kd,  0.0,                       motors[i].bounds.kd_max);
    }

    for (uint32_t i = 0; i < 12; i++)
    {
        uint8_t data[CAN_MAX_DLEN];
        steadywin_detail::encode_mit_control(motors[i].cmd.pos * motors[i].inversion_factor + motors[i].pos_offset, motors[i].cmd.vel, motors[i].cmd.kp, motors[i].cmd.kd, motors[i].cmd.ff, data);

        if (!steadywin_detail::send_can_frame(can_socket, (motors[i].node_id << 5) + steadywin_detail::CMD_MIT_CONTROL, data))
            Log("ERROR: Failed to send MIT command to motor of joint '%s' with CAN node %u: %s", motors[i].joint_name.c_str(), motors[i].node_id, std::strerror(errno));
    }
}