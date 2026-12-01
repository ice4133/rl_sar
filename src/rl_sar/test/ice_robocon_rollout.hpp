/*
 * Copyright (c) 2024-2026 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

// Shared native ICE simulation harness for FSM acceptance and dynamic evaluation.
// Uses the deployed FSM, observation builder, inference runtime and joint drive.
#pragma once
#include "fsm_ice_robocon.hpp"
#include "mujoco_joint_drive.hpp"
#include <mujoco/mujoco.h>
#include <filesystem>
#include <fstream>

namespace ice_eval
{
inline void require(bool condition, const std::string& message)
{
    if (!condition) throw std::runtime_error(message);
}

inline float difference(const std::vector<float>& a, const std::vector<float>& b)
{
    float result = 0.0f;
    require(a.size() == b.size(), "Vector size changed");
    for (size_t i = 0; i < a.size(); ++i) result = std::max(result, std::abs(a[i] - b[i]));
    return result;
}

class Controller : public RL
{
public:
    explicit Controller(const std::string& name = "manual", bool record_pose = false,
                        const std::filesystem::path& output_path = {})
        : record_pose(record_pose)
    {
        robot_name = "ice/robocon";
        ang_vel_axis = "body";
        ReadYaml(robot_name, "base.yaml");
        InitJointNum(params.Get<int>("num_of_dofs"));
        InitOutputs();
        InitControl();
        control.velocity_from_axes = true;
        const auto root = std::filesystem::path(POLICY_DIR).parent_path();
        char error[1024] = {};
        m.reset(mj_loadXML((root / "src/rl_sar_zoo/ice/robocon_description/mjcf/scene.xml").c_str(),
                          nullptr, error, sizeof(error)));
        require(bool(m), error);
        d.reset(mj_makeData(m.get()));
        Reset();
        GetState(&robot_state);
        fsm = *FSMManager::GetInstance().CreateFSM(robot_name, this);
        const auto output = output_path.empty()
            ? root / "logs/robocon_diagnostics/fsm" / (name + ".csv") : output_path;
        if (!output.parent_path().empty()) std::filesystem::create_directories(output.parent_path());
        telemetry.open(output);
        require(bool(telemetry), "Cannot open telemetry: " + output.string());
        telemetry << "time,stage,cmd_vx,cmd_vy,cmd_wz,height,tilt,state,vx,vy,wz,"
                     "wheel_dq_fr,wheel_dq_fl,wheel_dq_rr,wheel_dq_rl,max_gyro,stop_guard";
        if (record_pose)
            for (int i = 0; i < m->nq; ++i) telemetry << ",qpos_" << i;
        telemetry << '\n';
    }

    std::vector<float> Forward() override { return model->forward({ComputeObservation()}); }

    void GetState(RobotState<float>* state) override
    {
        for (int i = 0; i < 16; ++i)
        {
            state->motor_state.q[i] = d->sensordata[i];
            state->motor_state.dq[i] = d->sensordata[16+i];
        }
        for (int i = 0; i < 4; ++i) state->imu.quaternion[i] = d->sensordata[48+i];
        for (int i = 0; i < 3; ++i) state->imu.gyroscope[i] = d->sensordata[52+i];
    }

    void SetCommand(const RobotCommand<float>* command) override
    {
        const bool implicit = UseImplicitMujocoDrive(params.Get<std::string>("mujoco_joint_drive", "explicit"));
        const auto efforts = params.Get<std::vector<float>>("torque_limits");
        for (int i = 0; i < 16; ++i)
            SetMujocoJointDrive(m.get(), d.get(), i, d->sensordata[i], d->sensordata[16+i],
                command->motor_command.q[i], command->motor_command.dq[i],
                command->motor_command.kp[i], command->motor_command.kd[i],
                command->motor_command.tau[i], efforts[i], implicit);
    }

    void Reset()
    {
        mj_resetDataKeyframe(m.get(), d.get(), mj_name2id(m.get(), mjOBJ_KEY, "home"));
        mj_forward(m.get(), d.get());
        tick = 0;
    }

    std::string StateName() const { return fsm.current_state_->GetStateName(); }

    void Step(std::array<float, 3> input = {}, Input::Keyboard key = Input::Keyboard::None,
              bool running = true)
    {
        control.x = input[0]; control.y = input[1]; control.yaw = input[2];
        control.current_keyboard = key;
        GetState(&robot_state);
        ice_robocon_fsm::PrepareControl(*this, d->time, running);
        PreparedInput();
        if (running && rl_init_done && tick % params.Get<int>("decimation") == 0)
        {
            ++episode_length_buf;
            obs.ang_vel = robot_state.imu.gyroscope;
            obs.base_quat = robot_state.imu.quaternion;
            obs.dof_pos = robot_state.motor_state.q;
            obs.dof_vel = robot_state.motor_state.dq;
            obs.commands = {control.x, control.y, control.yaw};
            obs.actions = Forward();
            ComputeOutput(obs.actions, output_dof_pos, output_dof_vel, output_dof_tau);
            output_dof_pos_queue.push(output_dof_pos);
            output_dof_vel_queue.push(output_dof_vel);
        }
        const auto before = robot_command.motor_command;
        const std::string previous_state = StateName();
        StateController(&robot_state, &robot_command);
        const bool previously_driven = std::any_of(before.kd.begin(), before.kd.end(),
            [](float value) { return value != 0.0f; });
        if (previously_driven && previous_state != StateName() && StateName() == "RLFSMStateRLLocomotion")
        {
            for (size_t i = 0; i < before.q.size(); ++i)
                if (before.kp[i] > 0 && robot_command.motor_command.kp[i] > 0)
                    require(std::abs(before.q[i] - robot_command.motor_command.q[i]) < 1e-4f,
                            "Position-controlled joint jumped when policy state entered");
            require(difference(before.dq, robot_command.motor_command.dq) < 1e-4f,
                    "Wheel target jumped when policy state entered");
        }
        require(ice_robocon_fsm::ValidCommand(robot_command.motor_command, 16), "Invalid motor command");
        control.current_keyboard = control.last_keyboard = Input::Keyboard::None;
        control.current_gamepad = Input::Gamepad::None;
        SetCommand(&robot_command);
        ControlReady();
        if (running)
        {
            for (int step = 0; step < 2; ++step) mj_step(m.get(), d.get());
            ++tick;
        }
        const int body = mj_name2id(m.get(), mjOBJ_BODY, "base_link");
        const double height = d->xpos[3*body+2];
        const double tilt = std::acos(std::clamp(d->xmat[9*body+8], -1.0, 1.0));
        mjtNum measured[6];
        mj_objectVelocity(m.get(), d.get(), mjOBJ_XBODY, body, measured, 1);
        actual_velocity = {measured[3], measured[4], measured[2]};
        if (StateName() == "RLFSMStateGetUp" || StateName() == "RLFSMStateRLLocomotion")
        {
            min_height = std::min(min_height, height);
            max_tilt = std::max(max_tilt, tilt);
            require(std::isfinite(height) && height > 0.18 && tilt < 1.0,
                    "Robot fell in " + stage + " at t=" + std::to_string(d->time));
        }
        telemetry << d->time << ',' << stage << ',' << control.x << ',' << control.y << ','
                  << control.yaw << ',' << height << ',' << tilt << ',' << StateName() << ','
                  << actual_velocity[0] << ',' << actual_velocity[1] << ',' << actual_velocity[2];
        for (int wheel : params.Get<std::vector<int>>("wheel_indices"))
            telemetry << ',' << robot_state.motor_state.dq[wheel];
        float max_gyro = 0.0f;
        for (float value : robot_state.imu.gyroscope) max_gyro = std::max(max_gyro, std::abs(value));
        const auto* state = dynamic_cast<ice_robocon_fsm::State*>(fsm.current_state_.get());
        telemetry << ',' << max_gyro << ',' << (state && state->motion->Stopped());
        if (record_pose)
            for (int i = 0; i < m->nq; ++i) telemetry << ',' << d->qpos[i];
        telemetry << '\n';
    }

    void Run(float seconds, std::array<float, 3> input = {})
    {
        const std::array<float, 3> bound{1.5f, 0.5f, 1.2f};
        const int ticks = std::lround(seconds / params.Get<float>("dt"));
        double forward_sum = 0.0;
        int samples = 0;
        for (int i = 0; i < ticks; ++i)
        {
            const auto previous = std::array<float, 3>{control.x, control.y, control.yaw};
            Step(input);
            if (i >= ticks - 200) { forward_sum += actual_velocity[0]; ++samples; }
            if (StateName() == "RLFSMStateRLLocomotion")
            {
                const auto current = std::array<float, 3>{control.x, control.y, control.yaw};
                for (int axis = 0; axis < 3; ++axis)
                    require(std::abs(current[axis] - previous[axis]) <= bound[axis] * 0.005f + 1e-5f,
                            "Velocity command discontinuity in " + stage);
            }
        }
        if (stage == "forward" || stage == "reverse" || stage == "full_forward")
            require(std::abs(forward_sum / samples - input[0]) < std::max(0.15f, std::abs(input[0]) * 0.25f),
                    "Forward velocity tracking failed in " + stage);
    }

    // Diagnostic hooks; ordinary FSM acceptance tests use the unchanged path.
    virtual void PreparedInput() {}
    virtual void ControlReady() {}

    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> d{nullptr, mj_deleteData};
    int tick = 0;
    std::string stage = "setup";
    double min_height = 10.0, max_tilt = 0.0;
    std::array<double, 3> actual_velocity{};
    std::ofstream telemetry;
    bool record_pose = false;
};

} // namespace ice_eval
