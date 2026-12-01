/*
 * Copyright (c) 2024-2026 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */
// Headless dynamic benchmark. Direct injection exists only in this executable;
// it does not add a bypass to the production FSM or change deployment YAML.
#include "../test/ice_robocon_rollout.hpp"
#include <chrono>
#include <iomanip>
#include <sstream>

using namespace ice_eval;

struct Sample
{
    double time;
    std::string stage;
    std::array<float, 3> command;
    std::array<float, 3> force{};
};

class DynamicController : public Controller
{
public:
    DynamicController(const std::filesystem::path& output, bool direct)
        : Controller("dynamic", false, output / "startup.csv"), direct(direct)
    {
        snapshot.reset(mj_makeData(m.get()));
        require(bool(snapshot), "Cannot allocate telemetry snapshot");
        log.open(output / "telemetry.csv");
        require(bool(log), "Cannot open dynamic telemetry");
        log << std::setprecision(12);
        log << "time,stage,policy_step,force_x,force_y,force_z,raw_vx,raw_vy,raw_wz,cmd_vx,cmd_vy,cmd_wz,"
               "policy_vx,policy_vy,policy_wz,vx,vy,wz,height,tilt,roll,pitch,yaw,x,y,"
               "state,inference_us,torque_saturated_joints,target_clipped_joints";
        for (int i = 0; i < 16; ++i)
            log << ",q_" << i << ",dq_" << i << ",target_q_" << i << ",target_dq_" << i << ",torque_" << i;
        log << '\n';
    }

    std::vector<float> Forward() override
    {
        const auto start = std::chrono::steady_clock::now();
        auto action = Controller::Forward();
        inference_us = std::chrono::duration<double, std::micro>(
            std::chrono::steady_clock::now() - start).count();
        for (float value : action) require(std::isfinite(value), "Non-finite policy action");
        return action;
    }

    void PreparedInput() override
    {
        policy_step = rl_init_done && tick % params.Get<int>("decimation") == 0;
        if (direct && recording)
        {
            require(StateName() == "RLFSMStateRLLocomotion", "Direct injection requires policy state");
            auto* state = dynamic_cast<ice_robocon_fsm::State*>(fsm.current_state_.get());
            state->motion->velocity = raw;
            state->motion->PublishVelocity();
        }
        if (policy_step) held_command = {control.x, control.y, control.yaw};
    }

    void ControlReady() override
    {
        if (!recording) return;
        require(StateName() == "RLFSMStateRLLocomotion" && rl_init_done,
                "Policy exited during dynamic benchmark");
        // Refresh derived state only on a copy: instrumentation must not
        // change policy sensor timing or the live solver's warm-start state.
        mj_copyData(snapshot.get(), m.get(), d.get());
        mj_forward(m.get(), snapshot.get());
        const auto* sample = snapshot.get();
        const int body = mj_name2id(m.get(), mjOBJ_BODY, "base_link");
        const double* r = sample->xmat + 9 * body;
        mjtNum velocity[6];
        mj_objectVelocity(m.get(), sample, mjOBJ_XBODY, body, velocity, 1);
        const double roll = std::atan2(r[7], r[8]);
        const double pitch = std::asin(std::clamp(-r[6], -1.0, 1.0));
        const double yaw = std::atan2(r[3], r[0]);
        const double tilt = std::acos(std::clamp(r[8], -1.0, 1.0));
        const auto efforts = params.Get<std::vector<float>>("torque_limits");
        const auto scale = params.Get<std::vector<float>>("action_scale");
        const auto defaults = params.Get<std::vector<float>>("default_dof_pos");
        const auto wheels = params.Get<std::vector<int>>("wheel_indices");
        int saturated = 0, clipped = 0;
        for (int i = 0; i < 16; ++i)
        {
            saturated += std::abs(sample->actuator_force[i]) >= 0.99 * efforts[i];
            const bool wheel = std::find(wheels.begin(), wheels.end(), i) != wheels.end();
            const float raw_target = obs.actions[i] * scale[i] + (wheel ? 0.0f : defaults[i]);
            clipped += std::abs(raw_target - (wheel ? output_dof_vel[i] : output_dof_pos[i])) > 1e-5f;
        }
        // Everything below refers to the state at d->time BEFORE this tick's
        // action is integrated. Live policy sensors follow the existing harness.
        log << d->time - origin << ',' << stage << ',' << policy_step;
        for (int i = 0; i < 3; ++i) log << ',' << d->xfrc_applied[6 * body + i];
        for (auto value : raw) log << ',' << value;
        log << ',' << control.x << ',' << control.y << ',' << control.yaw;
        for (auto value : held_command) log << ',' << value;
        log << ',' << velocity[3] << ',' << velocity[4] << ',' << velocity[2]
            << ',' << sample->xpos[3 * body + 2] << ',' << tilt << ',' << roll << ',' << pitch
            << ',' << yaw << ',' << sample->xpos[3 * body] << ',' << sample->xpos[3 * body + 1]
            << ',' << StateName() << ',' << (policy_step ? inference_us : 0.0)
            << ',' << saturated << ',' << clipped;
        const auto& command = robot_command.motor_command;
        for (int i = 0; i < 16; ++i)
            log << ',' << sample->sensordata[i] << ',' << sample->sensordata[16 + i]
                << ',' << command.q[i] << ',' << command.dq[i] << ',' << sample->actuator_force[i];
        log << '\n';
        require(std::isfinite(velocity[3]) && std::isfinite(velocity[4]) && std::isfinite(velocity[2]),
                "Non-finite base velocity");
    }

    bool direct, recording = false, policy_step = false;
    double origin = 0.0, inference_us = 0.0;
    std::array<float, 3> raw{}, held_command{};
    std::ofstream log;
    std::unique_ptr<mjData, decltype(&mj_deleteData)> snapshot{nullptr, mj_deleteData};
};

std::vector<Sample> ReadSchedule(const std::filesystem::path& path)
{
    std::ifstream stream(path);
    require(bool(stream), "Cannot open schedule: " + path.string());
    std::string line;
    std::getline(stream, line);
    if (!line.empty() && line.back() == '\r') line.pop_back();
    const bool forces = line == "time,stage,vx,vy,wz,fx,fy,fz";
    require(forces || line == "time,stage,vx,vy,wz", "Invalid schedule header");
    std::vector<Sample> samples;
    while (std::getline(stream, line))
    {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        std::stringstream row(line);
        std::vector<std::string> fields;
        std::string field;
        while (std::getline(row, field, ',')) fields.push_back(field);
        require(fields.size() == (forces ? 8u : 5u), "Unexpected schedule column count");
        auto number = [](const std::string& value) {
            size_t end = 0;
            const double result = std::stod(value, &end);
            require(end == value.size() && std::isfinite(result), "Invalid schedule number");
            return result;
        };
        Sample sample{number(fields[0]), fields[1], {}};
        require(!sample.stage.empty() && sample.stage.find_first_not_of(
            "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") == std::string::npos,
            "Invalid schedule stage");
        for (int i = 0; i < 3; ++i) sample.command[i] = number(fields[i + 2]);
        if (forces)
            for (int i = 0; i < 3; ++i)
            {
                sample.force[i] = number(fields[i + 5]);
                require(std::abs(sample.force[i]) <= 1000, "Diagnostic force exceeds 1000 N");
            }
        require(sample.time >= 0 && sample.time <= 600 &&
                (samples.empty() ? sample.time == 0 : sample.time > samples.back().time),
                "Schedule times must increase from zero, at most 600 seconds");
        samples.push_back(sample);
    }
    require(samples.size() >= 2, "Schedule needs a start row and terminal time");
    return samples;
}

int main(int argc, char** argv)
{
    try
    {
        require(argc == 7 && std::string(argv[1]) == "--schedule" &&
                std::string(argv[3]) == "--output" && std::string(argv[5]) == "--mode",
                "Usage: eval_ice_dynamic --schedule commands.csv --output directory --mode ramp|direct");
        const std::string mode = argv[6];
        require(mode == "ramp" || mode == "direct", "Mode must be ramp or direct");
        const auto samples = ReadSchedule(argv[2]);
        DynamicController rl(argv[4], mode == "direct");
        const double dt = rl.params.Get<float>("dt");
        const auto lower = rl.params.Get<std::vector<float>>("command_limits_lower");
        const auto upper = rl.params.Get<std::vector<float>>("command_limits_upper");
        require(std::abs(2 * rl.m->opt.timestep - dt) < 1e-8,
                "Native harness requires two physics steps per control tick");
        for (const auto& sample : samples)
        {
            require(std::abs(sample.time / dt - std::round(sample.time / dt)) < 1e-3,
                    "Schedule timestamps must align to control dt");
            for (int i = 0; i < 3; ++i)
                require(sample.command[i] >= lower[i] && sample.command[i] <= upper[i],
                        "Schedule command exceeds deployed limits");
        }
        rl.Step({}, Input::Keyboard::Num0, false);
        rl.Step({}, Input::Keyboard::None, false);
        rl.stage = "getup";
        rl.Run(2.2f);
        rl.Step({}, Input::Keyboard::Num1);
        rl.Step();
        require(rl.StateName() == "RLFSMStateRLLocomotion", "Policy entry failed");
        rl.stage = "handoff";
        rl.Run(1.0f);
        rl.origin = rl.d->time;
        rl.recording = true;
        const auto ticks = std::llround(samples.back().time / dt);
        size_t index = 0;
        for (long long tick = 0; tick < ticks; ++tick)
        {
            const double time = tick * dt;
            while (index + 1 < samples.size() && samples[index + 1].time <= time + 1e-7) ++index;
            rl.stage = samples[index].stage;
            rl.raw = samples[index].command;
            const int body = mj_name2id(rl.m.get(), mjOBJ_BODY, "base_link");
            for (int i = 0; i < 3; ++i) rl.d->xfrc_applied[6 * body + i] = samples[index].force[i];
            rl.Step(rl.raw);
        }
        std::cout << "DYNAMIC COMPLETE mode=" << mode << " seconds=" << samples.back().time << '\n';
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "DYNAMIC FAILED: " << error.what() << '\n';
        return 1;
    }
}
