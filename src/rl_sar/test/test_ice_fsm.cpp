/*
 * Copyright (c) 2024-2026 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

// Exercise the actual ICE states, LibTorch policy and MuJoCo plant without GUI.
#include "ice_robocon_rollout.hpp"
using namespace ice_eval;

int main(int argc, char** argv)
{
    try
    {
        // Diagnostic rollouts use the real state/SDK/control path, including
        // get-up, policy blending and command ramps. Keep acceptance tests below.
        if (argc != 1)
        {
            require(argc == 7 && std::string(argv[1]) == "--rollout",
                    "Usage: test_ice_fsm [--rollout name seconds vx vy wz]");
            const std::string name = argv[2];
            require(!name.empty() && name.find_first_not_of(
                        "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") == std::string::npos,
                    "Rollout name must use letters, digits, underscores or hyphens");
            const float seconds = std::stof(argv[3]);
            const std::array<float, 3> command{std::stof(argv[4]), std::stof(argv[5]), std::stof(argv[6])};
            require(std::isfinite(seconds) && seconds > 3 && seconds <= 120,
                    "Rollout duration must be in (3, 120] seconds");
            Controller rollout("rollout_" + name, true);
            const auto lower = rollout.params.Get<std::vector<float>>("command_limits_lower");
            const auto upper = rollout.params.Get<std::vector<float>>("command_limits_upper");
            for (int axis = 0; axis < 3; ++axis)
                require(std::isfinite(command[axis]) && command[axis] >= lower[axis] && command[axis] <= upper[axis],
                        "Rollout command outside deployed limits");
            rollout.Step({}, Input::Keyboard::Num0, false);
            rollout.Step({}, Input::Keyboard::None, false);
            rollout.stage = "getup";
            rollout.Run(2.2f);
            rollout.Step({}, Input::Keyboard::Num1);
            rollout.Step();
            require(rollout.StateName() == "RLFSMStateRLLocomotion", "Rollout policy entry failed");
            rollout.stage = "handoff";
            rollout.Run(1.0f);
            rollout.stage = "rollout_" + name;
            rollout.Run(seconds, command);
            std::cout << "ROLLOUT COMPLETE: " << name << "; minimum height=" << rollout.min_height
                      << "; maximum tilt=" << rollout.max_tilt << '\n';
            return 0;
        }
        Controller rl;
        rl.Step({}, Input::Keyboard::Num0, false);
        rl.Step({}, Input::Keyboard::None, false);
        require(rl.StateName() == "RLFSMStateGetUp", "Manual get-up did not start");
        const auto paused_pose = rl.robot_command.motor_command;
        for (int i = 0; i < 100; ++i) rl.Step({}, Input::Keyboard::None, false);
        require(difference(paused_pose.q, rl.robot_command.motor_command.q) < 1e-6f,
                "Get-up advanced while paused");
        rl.Step({}, Input::Keyboard::Num1, false);
        rl.Step({}, Input::Keyboard::None, false);
        require(rl.StateName() == "RLFSMStateGetUp", "Policy enabled before get-up finished");
        rl.stage = "getup";
        rl.Run(2.2f);
        rl.Step({}, Input::Keyboard::Num1);
        rl.Step();
        require(rl.StateName() == "RLFSMStateRLLocomotion", "Policy did not start");
        rl.stage = "handoff";
        rl.Run(1.0f);

        rl.stage = "forward"; rl.Run(5.0f, {0.5f, 0, 0});
        rl.stage = "stop"; rl.Run(3.0f);
        require(std::abs(rl.control.x) < 1e-4f, "Release did not stop the command");
        rl.stage = "reverse"; rl.Run(4.0f, {-0.5f, 0, 0});
        rl.stage = "combined"; rl.Run(5.0f, {0.5f, 0.2f, 0.4f});
        rl.stage = "turn"; rl.Run(4.0f, {0, 0, 0.6f});
        const float full_forward = rl.params.Get<std::vector<float>>("command_limits_upper")[0];
        rl.stage = "full_forward"; rl.Run(6.0f, {full_forward, 0, 0});
        rl.stage = "stop_again"; rl.Run(3.0f);

        rl.stage = "pause";
        rl.Run(0.2f, {1.0f, 0, 0});
        rl.Step({1.0f, 0, 0}, Input::Keyboard::None, false);
        const auto paused_command = rl.robot_command.motor_command;
        const float paused_velocity = rl.control.x;
        for (int i = 0; i < 100; ++i) rl.Step({-1, 0, 0}, Input::Keyboard::None, false);
        require(difference(paused_command.q, rl.robot_command.motor_command.q) < 1e-6f &&
                std::abs(paused_velocity - rl.control.x) < 1e-6f, "Pause advanced a ramp");
        rl.Run(1.0f);

        rl.stage = "reset";
        rl.Reset();
        rl.Step();
        require(std::abs(rl.control.x) < 1e-6f, "Reset retained a velocity command");
        rl.Run(1.0f);

        rl.stage = "normal_exit";
        rl.Run(3.0f, {0.5f, 0, 0});
        rl.Step({0.5f, 0, 0}, Input::Keyboard::Num9);
        rl.Step({0.5f, 0, 0}, Input::Keyboard::Num1);
        rl.Run(1.0f, {0.5f, 0, 0});
        require(rl.StateName() == "RLFSMStateRLLocomotion", "Cancel did not retain policy control");
        rl.Step({0.5f, 0, 0}, Input::Keyboard::Num0);
        require(rl.StateName() == "RLFSMStateRLLocomotion", "Normal exit skipped braking");
        for (int i = 0; i < 1600 && rl.StateName() == "RLFSMStateRLLocomotion"; ++i)
            rl.Step({0.5f, 0, 0});
        require(rl.StateName() == "RLFSMStateGetUp", "Normal exit never reached stand");
        rl.Run(2.2f);
        rl.Step({}, Input::Keyboard::Num1);
        rl.Step();
        rl.Run(1.0f);
        require(rl.StateName() == "RLFSMStateRLLocomotion", "Policy re-entry failed");

        rl.stage = "getdown";
        rl.Run(2.0f, {0.5f, 0, 0});
        rl.Step({0.5f, 0, 0}, Input::Keyboard::Num9);
        for (int i = 0; i < 1800 && rl.StateName() != "RLFSMStatePassive"; ++i) rl.Step();
        require(rl.StateName() == "RLFSMStatePassive", "Get-down never completed");

        std::cout << "PASS: get-up, policy handoff, acceleration/deceleration, reverse, combined/full commands, "
                     "pause, reset, stop-before-exit, policy re-entry and get-down\n"
                  << "Minimum active height: " << rl.min_height << " m; maximum tilt: " << rl.max_tilt << " rad\n";

        Controller automatic("auto");
        automatic.fsm.RequestStateChange("RLFSMStateRLLocomotion");
        automatic.stage = "auto_policy";
        automatic.Run(2.0f);
        require(automatic.StateName() == "RLFSMStateRLLocomotion", "Auto-policy entry failed");
        automatic.Run(1.0f, {0.5f, 0, 0});
        automatic.Step({0.5f, 0, 0}, Input::Keyboard::P);
        automatic.Step();
        require(automatic.StateName() == "RLFSMStatePassive", "Immediate damping waited for normal stop");
        std::cout << "PASS: --auto-policy entry and immediate P damping\n";

        Controller pose("pose");
        for (const auto& leg : std::vector<std::pair<std::string, float>>{
                 {"fr", -1}, {"fl", 1}, {"rr", -1}, {"rl", 1}})
        {
            pose.d->qpos[pose.m->jnt_qposadr[mj_name2id(pose.m.get(), mjOBJ_JOINT,
                (leg.first + "_thigh_joint").c_str())]] = leg.second * 0.05;
            pose.d->qpos[pose.m->jnt_qposadr[mj_name2id(pose.m.get(), mjOBJ_JOINT,
                (leg.first + "_calf_joint").c_str())]] = -leg.second * 0.1;
        }
        mj_forward(pose.m.get(), pose.d.get());
        const int wheel = mj_name2id(pose.m.get(), mjOBJ_GEOM, "fr_foot_link_collision_0");
        pose.d->qpos[2] -= pose.d->geom_xpos[3*wheel+2] - pose.m->geom_size[3*wheel] - 0.001;
        mj_forward(pose.m.get(), pose.d.get());
        pose.stage = "different_initial_pose";
        pose.Step({}, Input::Keyboard::Num0);
        pose.Step();
        for (int i = 0; i < 440; ++i)
        {
            const auto before = pose.robot_command.motor_command.q;
            pose.Step();
            require(difference(before, pose.robot_command.motor_command.q) < 0.005f,
                    "Get-up position target changed too abruptly");
        }
        const auto stand = pose.params.Get<std::vector<float>>("default_dof_pos");
        require(difference(stand, pose.robot_command.motor_command.q) < 1e-5f,
                "Get-up failed to reach the configured stand target");
        std::cout << "PASS: smooth get-up from a different grounded joint pose\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << std::endl;
        return 1;
    }
}
