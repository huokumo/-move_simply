#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>
#include <unitree/idl/hg/SportModeState_.hpp>
#include <unitree/robot/g1/arm/g1_arm_action_api.hpp>
#include <unitree/robot/g1/loco/g1_loco_api.hpp>
#include <unitree/robot/go2/public/jsonize_type.hpp>
#include <unitree/robot/server/server.hpp>

namespace g1_high_level
{
namespace g1 = unitree::robot::g1;

enum class MotionMode
{
  kPassive = 0,
  kStandUp = 1,
  kHold = 2,
  kWalk = 3,
};

struct SharedState
{
  std::mutex mutex;
  // Keep the seeded upright pose under leg PD from the first bridge tick.
  // A stock MuJoCo free-body model otherwise falls before the first DDS
  // command arrives, making the lightweight stand controller unable to help.
  MotionMode motion_mode = MotionMode::kHold;
  uint32_t fsm_id = 500;
  uint32_t fsm_mode = 0;
  uint32_t task_id = 0;
  float task_time = 0.0f;
  int balance_mode = 0;
  int speed_mode = 0;
  float stand_height = 0.0f;
  float swing_height = 0.0f;
  std::array<float, 3> velocity{0.0f, 0.0f, 0.0f};
  float velocity_duration = 0.0f;
  bool user_ctrl = false;
  bool internal_ctrl = false;
  bool arm_holding = false;
  int arm_action_id = 99;
  std::string arm_action_name = "release arm";
  std::array<double, 29> motion_start_positions{};
  std::array<double, 3> motion_start_base{0.0, 0.0, 0.85};
  double motion_start_yaw = 0.0;
  bool motion_start_captured = false;
  std::chrono::steady_clock::time_point motion_start = std::chrono::steady_clock::now();
};

// G1 whole-body stand/hold pose, in actuator order:
// legs (12), waist (3), arms (14).
// This mirrors the official g1_userctrl DDS example's init pose.
inline constexpr std::array<double, 29> kStandPose = {
    -0.1, 0.0, 0.0, 0.3, -0.2, 0.0,
    -0.1, 0.0, 0.0, 0.3, -0.2, 0.0,
     0.0, 0.0, 0.0,
     0.2, 0.2, 0.0, 0.9, 0.0, 0.0, 0.0,
     0.2, -0.2, 0.0, 0.9, 0.0, 0.0, 0.0};

class LocoServer : public unitree::robot::Server
{
public:
  explicit LocoServer(const std::shared_ptr<SharedState>& state)
      : unitree::robot::Server(g1::LOCO_SERVICE_NAME), state_(state)
  {
  }

  void Init() override
  {
    SetApiVersion(g1::LOCO_API_VERSION);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_GET_FSM_ID, &LocoServer::GetFsmId);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_GET_FSM_MODE, &LocoServer::GetFsmMode);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_GET_BALANCE_MODE, &LocoServer::GetBalanceMode);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_GET_SWING_HEIGHT, &LocoServer::GetSwingHeight);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_GET_STAND_HEIGHT, &LocoServer::GetStandHeight);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_GET_PHASE, &LocoServer::GetPhase);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_FSM_API, &LocoServer::FsmApi);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_SET_FSM_ID, &LocoServer::SetFsmId);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_SET_BALANCE_MODE, &LocoServer::SetBalanceMode);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_SET_SWING_HEIGHT, &LocoServer::SetSwingHeight);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_SET_STAND_HEIGHT, &LocoServer::SetStandHeight);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_SET_VELOCITY, &LocoServer::SetVelocity);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_SET_ARM_TASK, &LocoServer::SetArmTask);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_SET_SPEED_MODE, &LocoServer::SetSpeedMode);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_SWITCH_TO_USER_CTRL, &LocoServer::SwitchToUserCtrl);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_LOCO_SWITCH_TO_INTERNAL_CTRL, &LocoServer::SwitchToInternalCtrl);
  }

private:
  using JsonInt = unitree::robot::go2::JsonizeDataInt;
  using JsonFloat = unitree::robot::go2::JsonizeDataFloat;
  using JsonBool = unitree::robot::go2::JsonizeDataBool;
  using JsonVelocity = g1::JsonizeVelocityCommand;

  int32_t GetFsmId(const std::string&, std::string& data)
  {
    JsonInt json;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      json.data = static_cast<int>(state_->fsm_id);
    }
    data = unitree::common::ToJsonString(json);
    return 0;
  }

  int32_t GetFsmMode(const std::string&, std::string& data)
  {
    JsonInt json;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      json.data = static_cast<int>(state_->fsm_mode);
    }
    data = unitree::common::ToJsonString(json);
    return 0;
  }

  int32_t GetBalanceMode(const std::string&, std::string& data)
  {
    JsonInt json;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      json.data = state_->balance_mode;
    }
    data = unitree::common::ToJsonString(json);
    return 0;
  }

  int32_t GetSwingHeight(const std::string&, std::string& data)
  {
    JsonFloat json;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      json.data = state_->swing_height;
    }
    data = unitree::common::ToJsonString(json);
    return 0;
  }

  int32_t GetStandHeight(const std::string&, std::string& data)
  {
    JsonFloat json;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      json.data = state_->stand_height;
    }
    data = unitree::common::ToJsonString(json);
    return 0;
  }

  int32_t GetPhase(const std::string&, std::string& data)
  {
    std::vector<float> phase;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      phase = {
          std::clamp(state_->task_time / 1.2f, 0.0f, 1.0f),
          static_cast<float>(state_->task_id),
      };
    }
    g1::JsonizeDataVecFloat json;
    json.data = phase;
    data = unitree::common::ToJsonString(json);
    return 0;
  }

  int32_t FsmApi(const std::string&, std::string& data)
  {
    data = R"({"ok":true})";
    return 0;
  }

  int32_t SetFsmId(const std::string& parameter, std::string& data)
  {
    JsonInt json;
    unitree::common::FromJsonString(parameter, json);
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->fsm_id = static_cast<uint32_t>(json.data);
      state_->fsm_mode = 0u;
      if (json.data == 4 || json.data == 500 || json.data == 501 || json.data == 801) {
        state_->motion_mode = MotionMode::kStandUp;
        state_->motion_start = std::chrono::steady_clock::now();
        state_->task_time = 0.0f;
        state_->motion_start_captured = false;
      } else {
        state_->motion_mode = MotionMode::kPassive;
        state_->task_time = 0.0f;
      }
    }
    data = R"({"ok":true})";
    return 0;
  }

  int32_t SetBalanceMode(const std::string& parameter, std::string& data)
  {
    JsonInt json;
    unitree::common::FromJsonString(parameter, json);
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->balance_mode = json.data;
    }
    data = R"({"ok":true})";
    return 0;
  }

  int32_t SetSwingHeight(const std::string& parameter, std::string& data)
  {
    JsonFloat json;
    unitree::common::FromJsonString(parameter, json);
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->swing_height = json.data;
    }
    data = R"({"ok":true})";
    return 0;
  }

  int32_t SetStandHeight(const std::string& parameter, std::string& data)
  {
    JsonFloat json;
    unitree::common::FromJsonString(parameter, json);
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->stand_height = json.data;
    }
    data = R"({"ok":true})";
    return 0;
  }

  int32_t SetVelocity(const std::string& parameter, std::string& data)
  {
    JsonVelocity json;
    unitree::common::FromJsonString(parameter, json);
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      for (std::size_t i = 0; i < 3 && i < json.velocity.size(); ++i) {
        state_->velocity[i] = json.velocity[i];
      }
      state_->velocity_duration = json.duration;
      const bool has_motion = std::abs(state_->velocity[0]) > 1e-4f ||
                              std::abs(state_->velocity[1]) > 1e-4f ||
                              std::abs(state_->velocity[2]) > 1e-4f;
      state_->motion_mode = has_motion ? MotionMode::kWalk : MotionMode::kHold;
      state_->fsm_id = 500;
      state_->fsm_mode = 0;
      state_->motion_start = std::chrono::steady_clock::now();
      state_->task_time = 0.0f;
      state_->motion_start_captured = false;
    }
    data = R"({"ok":true})";
    return 0;
  }

  int32_t SetArmTask(const std::string& parameter, std::string& data)
  {
    JsonInt json;
    unitree::common::FromJsonString(parameter, json);
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->task_id = static_cast<uint32_t>(json.data);
      state_->task_time = 0.0f;
      state_->arm_action_id = json.data;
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

  int32_t SwitchToUserCtrl(const std::string&, std::string& data)
  {
    JsonBool json;
    json.data = true;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->user_ctrl = true;
      state_->internal_ctrl = false;
      state_->motion_mode = MotionMode::kStandUp;
      state_->fsm_id = 500;
    }
    data = unitree::common::ToJsonString(json);
    return 0;
  }

  int32_t SwitchToInternalCtrl(const std::string& parameter, std::string& data)
  {
    JsonInt json;
    unitree::common::FromJsonString(parameter, json);
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->internal_ctrl = true;
      state_->user_ctrl = false;
      state_->fsm_mode = static_cast<uint32_t>(json.data);
    }
    data = R"({"ok":true})";
    return 0;
  }

  std::shared_ptr<SharedState> state_;
};

class ArmServer : public unitree::robot::Server
{
public:
  explicit ArmServer(const std::shared_ptr<SharedState>& state)
      : unitree::robot::Server(g1::ARM_ACTION_SERVICE_NAME), state_(state)
  {
  }

  void Init() override
  {
    SetApiVersion(g1::ARM_ACTION_API_VERSION);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_ARM_ACTION_EXECUTE_ACTION, &ArmServer::ExecuteAction);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_ARM_ACTION_GET_ACTION_LIST, &ArmServer::GetActionList);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_ARM_ACTION_EXECUTE_CUSTOM_ACTION, &ArmServer::ExecuteCustomAction);
    UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(g1::ROBOT_API_ID_ARM_ACTION_STOP_CUSTOM_ACTION, &ArmServer::StopCustomAction);
  }

private:
  int32_t ExecuteAction(const std::string& parameter, std::string& data)
  {
    (void)parameter;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->task_time = 0.0f;
      state_->arm_holding = true;
      state_->arm_action_name = "preset";
    }
    data = R"({"ok":true})";
    return 0;
  }

  int32_t GetActionList(const std::string&, std::string& data)
  {
    data = R"({"release arm":99,"hands up":15,"clap":17,"high five":18,"shake hand":27})";
    return 0;
  }

  int32_t ExecuteCustomAction(const std::string& parameter, std::string& data)
  {
    (void)parameter;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->task_time = 0.0f;
      state_->arm_holding = true;
      state_->arm_action_name = "custom";
    }
    data = R"({"ok":true})";
    return 0;
  }

  int32_t StopCustomAction(const std::string&, std::string& data)
  {
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->arm_holding = false;
      state_->arm_action_id = 99;
      state_->arm_action_name = "release arm";
    }
    data = R"({"ok":true})";
    return 0;
  }

  std::shared_ptr<SharedState> state_;
};

class Controller
{
public:
  Controller()
      : state_(std::make_shared<SharedState>()),
        loco_server_(std::make_unique<LocoServer>(state_)),
        arm_server_(std::make_unique<ArmServer>(state_))
  {
  }

  void Start()
  {
    loco_server_->Init();
    arm_server_->Init();
    loco_server_->Start();
    arm_server_->Start();
  }

  void UpdateFromSensors(const mjData* mj_data, int num_motor)
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->task_time = std::chrono::duration<float>(std::chrono::steady_clock::now() - state_->motion_start).count();
    if (state_->motion_mode != MotionMode::kPassive && !state_->motion_start_captured &&
        mj_data && num_motor >= 29) {
      for (int i = 0; i < 29; ++i) {
        state_->motion_start_positions[i] = mj_data->sensordata[i];
      }
      state_->motion_start_base = {
          mj_data->qpos[0], mj_data->qpos[1], mj_data->qpos[2]};
      state_->motion_start_yaw = std::atan2(
          2.0 * (mj_data->qpos[3] * mj_data->qpos[6] +
                 mj_data->qpos[4] * mj_data->qpos[5]),
          1.0 - 2.0 * (mj_data->qpos[5] * mj_data->qpos[5] +
                       mj_data->qpos[6] * mj_data->qpos[6]));
      state_->motion_start_captured = true;
    }
    if (state_->motion_mode == MotionMode::kStandUp && state_->task_time >= 3.0f) {
      state_->motion_mode = MotionMode::kHold;
      state_->fsm_id = 500;
      state_->fsm_mode = 0;
    }

    if (state_->motion_mode == MotionMode::kWalk && state_->velocity_duration > 0.0f &&
        state_->task_time >= state_->velocity_duration) {
      // Preserve the pose at the end of a timed command.  ApplyControl runs
      // in the same bridge tick; clearing the capture flag here would make
      // that tick use the default origin/zero-yaw pose and visibly reset the
      // robot after every completed move or turn.
      if (mj_data && num_motor >= 29) {
        for (int i = 0; i < 29; ++i) {
          state_->motion_start_positions[i] = mj_data->sensordata[i];
        }
        state_->motion_start_base = {
            mj_data->qpos[0], mj_data->qpos[1], mj_data->qpos[2]};
        state_->motion_start_yaw = std::atan2(
            2.0 * (mj_data->qpos[3] * mj_data->qpos[6] +
                   mj_data->qpos[4] * mj_data->qpos[5]),
            1.0 - 2.0 * (mj_data->qpos[5] * mj_data->qpos[5] +
                         mj_data->qpos[6] * mj_data->qpos[6]));
        state_->motion_start_captured = true;
      }
      state_->velocity = {0.0f, 0.0f, 0.0f};
      state_->velocity_duration = 0.0f;
      state_->motion_mode = MotionMode::kHold;
      state_->fsm_id = 500;
      state_->motion_start = std::chrono::steady_clock::now();
      state_->task_time = 0.0f;
    }

    if (!state_->arm_holding) {
      state_->arm_action_id = 99;
      state_->arm_action_name = "release arm";
    }

  }

  void ApplyControl(mjData* mj_data, int num_motor) const
  {
    if (!mj_data || num_motor <= 0) {
      return;
    }

    MotionMode mode;
    float task_time;
    std::array<double, 29> start_positions{};
    std::array<double, 3> start_base{};
    double start_yaw = 0.0;
    std::array<float, 3> velocity{};
    float velocity_duration;
    bool start_captured;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      mode = state_->motion_mode;
      task_time = state_->task_time;
      start_positions = state_->motion_start_positions;
      start_base = state_->motion_start_base;
      start_yaw = state_->motion_start_yaw;
      velocity = state_->velocity;
      velocity_duration = state_->velocity_duration;
      start_captured = state_->motion_start_captured;
    }

    if (mode == MotionMode::kPassive) {
      return;
    }

    const double phase = std::clamp(static_cast<double>(task_time) / 1.5, 0.0, 1.0);
    const bool zero_velocity = std::abs(velocity[0]) < 1e-3f &&
                               std::abs(velocity[1]) < 1e-3f &&
                               std::abs(velocity[2]) < 1e-3f;
    // Keep the base/joints pinned only while entering or holding the stand
    // pose.  A velocity command must be allowed to drive the gait immediately;
    // otherwise the default one-second Move() command expires before the
    // walking controller gets a chance to move the legs.
    if (mode != MotionMode::kWalk &&
        (task_time < 2.0f || (mode == MotionMode::kHold && zero_velocity))) {
      mj_data->qpos[0] = start_captured ? start_base[0] : 0.0;
      mj_data->qpos[1] = start_captured ? start_base[1] : 0.0;
      mj_data->qpos[2] = 0.85;
      mj_data->qpos[3] = std::cos(start_yaw * 0.5);
      mj_data->qpos[4] = 0.0;
      mj_data->qpos[5] = 0.0;
      mj_data->qpos[6] = std::sin(start_yaw * 0.5);
      for (int i = 0; i < 29; ++i) {
        mj_data->qpos[7 + i] = (1.0 - phase) * (start_captured ? start_positions[i] : kStandPose[i]) +
                               phase * kStandPose[i];
      }
      for (int i = 0; i < 35; ++i) {
        mj_data->qvel[i] = 0.0;
      }
    }

    if (mode == MotionMode::kWalk && !zero_velocity) {
      const double vx = static_cast<double>(velocity[0]);
      const double vy = static_cast<double>(velocity[1]);
      const double omega = static_cast<double>(velocity[2]);
      const double speed = std::sqrt(vx * vx + vy * vy + 0.35 * omega * omega);
      const double step_freq = 1.3 + 1.8 * std::clamp(speed / 0.5, 0.0, 1.0);
      constexpr double kPi = 3.14159265358979323846;
      const double phase = std::fmod(task_time * step_freq * 2.0 * kPi, 2.0 * kPi);
      const double s = std::sin(phase);
      const double left_swing = std::max(0.0, s);
      const double right_swing = std::max(0.0, -s);
      const double forward = std::clamp(vx / 0.5, -1.0, 1.0);
      const double lateral = std::clamp(vy / 0.3, -1.0, 1.0);
      const double turn = std::clamp(omega / 1.0, -1.0, 1.0);

      // Integrate body-frame velocity into a world-frame base trajectory.
      // This keeps the lightweight simulator upright while still exposing the
      // same vx/vy/yaw command semantics as the SDK high-level API.
      const double heading = start_yaw + omega * task_time;
      const double c0 = std::cos(start_yaw);
      const double s0 = std::sin(start_yaw);
      const double c1 = std::cos(heading);
      const double s1 = std::sin(heading);
      const double dt = static_cast<double>(task_time);
      double dx = vx * dt * c0 - vy * dt * s0;
      double dy = vx * dt * s0 + vy * dt * c0;
      if (std::abs(omega) > 1e-4) {
        dx = (vx * (s1 - s0) + vy * (c1 - c0)) / omega;
        dy = (vx * (c0 - c1) + vy * (s1 - s0)) / omega;
      }
      mj_data->qpos[0] = start_base[0] + dx;
      mj_data->qpos[1] = start_base[1] + dy;
      mj_data->qpos[2] = 0.85;
      mj_data->qpos[3] = std::cos(heading * 0.5);
      mj_data->qpos[4] = 0.0;
      mj_data->qpos[5] = 0.0;
      mj_data->qpos[6] = std::sin(heading * 0.5);

      std::array<double, 29> walk_pose = kStandPose;
      // Small alternating leg motion keeps the feet visually stepping without
      // destabilizing the free body in the simplified MuJoCo scene.
      walk_pose[0] += 0.10 * forward * s;
      walk_pose[1] += 0.035 * lateral * s;
      walk_pose[2] += 0.045 * turn * s;
      walk_pose[3] += 0.12 * left_swing;
      walk_pose[4] -= 0.08 * left_swing;
      walk_pose[5] -= 0.025 * lateral * s;

      walk_pose[6] -= 0.10 * forward * s;
      walk_pose[7] -= 0.035 * lateral * s;
      walk_pose[8] += 0.045 * turn * s;
      walk_pose[9] += 0.12 * right_swing;
      walk_pose[10] -= 0.08 * right_swing;
      walk_pose[11] += 0.025 * lateral * s;

      walk_pose[12] += 0.025 * turn * s;
      walk_pose[13] += 0.015 * lateral * s;
      walk_pose[14] += 0.015 * forward * s;

      for (int i = 0; i < 29; ++i) {
        mj_data->qpos[7 + i] = walk_pose[i];
        mj_data->qvel[6 + i] = 0.0;
        mj_data->ctrl[i] = 60.0 * (walk_pose[i] - mj_data->sensordata[i]);
      }
      for (int i = 0; i < 6; ++i) {
        mj_data->qvel[i] = 0.0;
      }
      return;
    }

    for (int i = 0; i < std::min(num_motor, 29); ++i) {
      const double start = start_captured ? start_positions[i] : mj_data->sensordata[i];
      const double target = (1.0 - phase) * start + phase * kStandPose[i];
      const double current = mj_data->sensordata[i];
      const double velocity = mj_data->sensordata[i + num_motor];
      const double kp = 60.0;
      const double kd = 1.5;
      mj_data->ctrl[i] = kp * (target - current) - kd * velocity;
    }
  }

  std::shared_ptr<SharedState> state() const
  {
    return state_;
  }

private:
  std::shared_ptr<SharedState> state_;
  std::unique_ptr<LocoServer> loco_server_;
  std::unique_ptr<ArmServer> arm_server_;
};
}  // namespace g1_high_level
