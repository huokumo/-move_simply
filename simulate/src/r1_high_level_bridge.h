#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include <mujoco/mujoco.h>
#include <unitree/robot/go2/public/jsonize_type.hpp>
#include <unitree/robot/r1/loco/r1_loco_api.hpp>
#include <unitree/robot/server/server.hpp>

namespace r1_high_level
{
namespace r1 = unitree::robot::r1;

inline constexpr int kNumMotors = 26;
inline constexpr double kStandHeight = 0.74;

// Actuator order: legs (12), waist (2), left arm (5), right arm (5), head (2).
inline constexpr std::array<double, kNumMotors> kStandPose = {
    -0.08, 0.0, 0.0, 0.22, -0.14, 0.0,
    -0.08, 0.0, 0.0, 0.22, -0.14, 0.0,
     0.0, 0.0,
     0.10, 0.10, 0.0, 0.35, 0.0,
     0.10, -0.10, 0.0, 0.35, 0.0,
     0.0, 0.0};

enum class MotionMode
{
  kPassive,
  kStandUp,
  kHold,
  kWalk,
};

struct SharedState
{
  std::mutex mutex;
  MotionMode motion_mode = MotionMode::kHold;
  int fsm_id = 811;
  int fsm_mode = 0;
  int speed_mode = 0;
  std::array<float, 3> velocity{0.0f, 0.0f, 0.0f};
  float velocity_duration = 0.0f;
  float task_time = 0.0f;
  std::array<double, kNumMotors> motion_start_positions{};
  std::array<double, 3> motion_start_base{0.0, 0.0, kStandHeight};
  double motion_start_yaw = 0.0;
  bool motion_start_captured = false;
  std::chrono::steady_clock::time_point motion_start = std::chrono::steady_clock::now();
};

class LocoServer : public unitree::robot::Server
{
public:
  explicit LocoServer(const std::shared_ptr<SharedState>& state)
      : unitree::robot::Server(r1::LOCO_SERVICE_NAME), state_(state) {}

  void Init() override
  {
    SetApiVersion(r1::LOCO_API_VERSION);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(r1::ROBOT_API_ID_LOCO_GET_FSM_ID, &LocoServer::GetFsmId);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(r1::ROBOT_API_ID_LOCO_GET_FSM_MODE, &LocoServer::GetFsmMode);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(r1::ROBOT_API_ID_LOCO_SET_FSM_ID, &LocoServer::SetFsmId);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(r1::ROBOT_API_ID_LOCO_SET_VELOCITY, &LocoServer::SetVelocity);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(r1::ROBOT_API_ID_LOCO_SET_SPEED_MODE, &LocoServer::SetSpeedMode);
  }

private:
  using JsonInt = unitree::robot::go2::JsonizeDataInt;

  int32_t GetFsmId(const std::string&, std::string& data)
  {
    JsonInt json;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      json.data = state_->fsm_id;
    }
    data = unitree::common::ToJsonString(json);
    return 0;
  }

  int32_t GetFsmMode(const std::string&, std::string& data)
  {
    JsonInt json;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      json.data = state_->fsm_mode;
    }
    data = unitree::common::ToJsonString(json);
    return 0;
  }

  int32_t SetFsmId(const std::string& parameter, std::string& data)
  {
    JsonInt json;
    unitree::common::FromJsonString(parameter, json);
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->fsm_id = json.data;
      state_->fsm_mode = 0;
      state_->velocity = {0.0f, 0.0f, 0.0f};
      state_->velocity_duration = 0.0f;
      state_->motion_start = std::chrono::steady_clock::now();
      state_->task_time = 0.0f;
      state_->motion_start_captured = false;
      if (json.data == 0 || json.data == 1) {
        state_->motion_mode = MotionMode::kPassive;
      } else if (json.data == 4) {
        state_->motion_mode = MotionMode::kStandUp;
      } else if (json.data == 811) {
        state_->motion_mode = MotionMode::kHold;
      }
    }
    data = R"({"ok":true})";
    return 0;
  }

  int32_t SetVelocity(const std::string& parameter, std::string& data)
  {
    r1::JsonizeVelocityCommand json;
    unitree::common::FromJsonString(parameter, json);
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      for (std::size_t i = 0; i < state_->velocity.size() && i < json.velocity.size(); ++i) {
        state_->velocity[i] = json.velocity[i];
      }
      state_->velocity_duration = json.duration;
      const bool moving = std::abs(state_->velocity[0]) > 1e-4f ||
                          std::abs(state_->velocity[1]) > 1e-4f ||
                          std::abs(state_->velocity[2]) > 1e-4f;
      state_->motion_mode = moving ? MotionMode::kWalk : MotionMode::kHold;
      state_->fsm_id = 811;
      state_->motion_start = std::chrono::steady_clock::now();
      state_->task_time = 0.0f;
      state_->motion_start_captured = false;
    }
    data = R"({"ok":true})";
    return 0;
  }

  int32_t SetSpeedMode(const std::string& parameter, std::string& data)
  {
    JsonInt json;
    unitree::common::FromJsonString(parameter, json);
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->speed_mode = json.data;
    }
    data = R"({"ok":true})";
    return 0;
  }

  std::shared_ptr<SharedState> state_;
};

class Controller
{
public:
  explicit Controller(const mjModel* model)
      : model_(model), state_(std::make_shared<SharedState>()),
        loco_server_(std::make_unique<LocoServer>(state_))
  {
    for (int i = 0; i < kNumMotors; ++i) {
      const int joint_id = model_->actuator_trnid[2 * i];
      qpos_address_[i] = model_->jnt_qposadr[joint_id];
      qvel_address_[i] = model_->jnt_dofadr[joint_id];
    }
  }

  void Start()
  {
    loco_server_->Init();
    loco_server_->Start();
  }

  void UpdateFromSensors(const mjData* data)
  {
    if (!data) return;
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->task_time = std::chrono::duration<float>(
        std::chrono::steady_clock::now() - state_->motion_start).count();

    if (state_->motion_mode != MotionMode::kPassive && !state_->motion_start_captured) {
      for (int i = 0; i < kNumMotors; ++i) {
        state_->motion_start_positions[i] = data->qpos[qpos_address_[i]];
      }
      state_->motion_start_base = {data->qpos[0], data->qpos[1], data->qpos[2]};
      state_->motion_start_yaw = Yaw(data);
      state_->motion_start_captured = true;
    }

    if (state_->motion_mode == MotionMode::kStandUp && state_->task_time >= 2.0f) {
      state_->motion_mode = MotionMode::kHold;
      state_->fsm_id = 811;
    }

    if (state_->motion_mode == MotionMode::kWalk && state_->velocity_duration > 0.0f &&
        state_->task_time >= state_->velocity_duration) {
      for (int i = 0; i < kNumMotors; ++i) {
        state_->motion_start_positions[i] = data->qpos[qpos_address_[i]];
      }
      state_->motion_start_base = {data->qpos[0], data->qpos[1], data->qpos[2]};
      state_->motion_start_yaw = Yaw(data);
      state_->velocity = {0.0f, 0.0f, 0.0f};
      state_->velocity_duration = 0.0f;
      state_->motion_mode = MotionMode::kHold;
      state_->motion_start = std::chrono::steady_clock::now();
      state_->task_time = 0.0f;
      state_->motion_start_captured = true;
    }
  }

  void ApplyControl(mjData* data) const
  {
    if (!data) return;

    MotionMode mode;
    float task_time;
    std::array<double, kNumMotors> start_positions{};
    std::array<double, 3> start_base{};
    double start_yaw;
    std::array<float, 3> velocity{};
    bool captured;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      mode = state_->motion_mode;
      task_time = state_->task_time;
      start_positions = state_->motion_start_positions;
      start_base = state_->motion_start_base;
      start_yaw = state_->motion_start_yaw;
      velocity = state_->velocity;
      captured = state_->motion_start_captured;
    }
    if (mode == MotionMode::kPassive) return;

    const double blend = std::clamp(static_cast<double>(task_time) / 1.2, 0.0, 1.0);
    const bool moving = mode == MotionMode::kWalk &&
        (std::abs(velocity[0]) > 1e-3f || std::abs(velocity[1]) > 1e-3f ||
         std::abs(velocity[2]) > 1e-3f);

    std::array<double, kNumMotors> pose = kStandPose;
    double x = captured ? start_base[0] : 0.0;
    double y = captured ? start_base[1] : 0.0;
    double yaw = captured ? start_yaw : 0.0;

    if (moving) {
      const double vx = velocity[0];
      const double vy = velocity[1];
      const double omega = velocity[2];
      const double dt = task_time;
      yaw = start_yaw + omega * dt;
      const double c0 = std::cos(start_yaw);
      const double s0 = std::sin(start_yaw);
      const double c1 = std::cos(yaw);
      const double s1 = std::sin(yaw);
      double dx = vx * dt * c0 - vy * dt * s0;
      double dy = vx * dt * s0 + vy * dt * c0;
      if (std::abs(omega) > 1e-4) {
        dx = (vx * (s1 - s0) + vy * (c1 - c0)) / omega;
        dy = (vx * (c0 - c1) + vy * (s1 - s0)) / omega;
      }
      x = start_base[0] + dx;
      y = start_base[1] + dy;

      constexpr double kPi = 3.14159265358979323846;
      const double speed = std::sqrt(vx * vx + vy * vy + 0.35 * omega * omega);
      const double frequency = 1.3 + 1.8 * std::clamp(speed / 0.5, 0.0, 1.0);
      const double wave = std::sin(task_time * frequency * 2.0 * kPi);
      const double left_swing = std::max(0.0, wave);
      const double right_swing = std::max(0.0, -wave);
      const double forward = std::clamp(vx / 0.5, -1.0, 1.0);
      const double lateral = std::clamp(vy / 0.3, -1.0, 1.0);
      const double turn = std::clamp(omega, -1.0, 1.0);

      pose[0] += 0.10 * forward * wave;
      pose[1] += 0.035 * lateral * wave;
      pose[2] += 0.045 * turn * wave;
      pose[3] += 0.12 * left_swing;
      pose[4] -= 0.08 * left_swing;
      pose[5] -= 0.025 * lateral * wave;
      pose[6] -= 0.10 * forward * wave;
      pose[7] -= 0.035 * lateral * wave;
      pose[8] += 0.045 * turn * wave;
      pose[9] += 0.12 * right_swing;
      pose[10] -= 0.08 * right_swing;
      pose[11] += 0.025 * lateral * wave;
      pose[12] += 0.025 * turn * wave;
      pose[13] += 0.015 * lateral * wave;
    } else {
      for (int i = 0; i < kNumMotors; ++i) {
        const double start = captured ? start_positions[i] : kStandPose[i];
        pose[i] = (1.0 - blend) * start + blend * kStandPose[i];
      }
    }

    // Match the previous G1 course simulator: keep the floating base upright
    // and integrate commanded body velocity while animating a stable gait.
    data->qpos[0] = x;
    data->qpos[1] = y;
    data->qpos[2] = kStandHeight;
    data->qpos[3] = std::cos(yaw * 0.5);
    data->qpos[4] = 0.0;
    data->qpos[5] = 0.0;
    data->qpos[6] = std::sin(yaw * 0.5);
    for (int i = 0; i < 6; ++i) data->qvel[i] = 0.0;

    for (int i = 0; i < kNumMotors; ++i) {
      data->qpos[qpos_address_[i]] = pose[i];
      data->qvel[qvel_address_[i]] = 0.0;
      data->ctrl[i] = 60.0 * (pose[i] - data->sensordata[i]);
    }
  }

  std::shared_ptr<SharedState> state() const { return state_; }

private:
  static double Yaw(const mjData* data)
  {
    return std::atan2(2.0 * (data->qpos[3] * data->qpos[6] + data->qpos[4] * data->qpos[5]),
                      1.0 - 2.0 * (data->qpos[5] * data->qpos[5] + data->qpos[6] * data->qpos[6]));
  }

  const mjModel* model_;
  std::array<int, kNumMotors> qpos_address_{};
  std::array<int, kNumMotors> qvel_address_{};
  std::shared_ptr<SharedState> state_;
  std::unique_ptr<LocoServer> loco_server_;
};
}  // namespace r1_high_level
