// Copyright 2025 ros2_control development team
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "swerve_drive_controller/swerve_drive_controller.hpp"

#include <cmath>
#include <memory>
#include <queue>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/logging.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace
{

constexpr auto DEFAULT_COMMAND_TOPIC = "~/cmd_vel";
constexpr auto DEFAULT_COMMAND_UNSTAMPED_TOPIC = "~/cmd_vel_unstamped";
constexpr auto DEFAULT_ODOMETRY_TOPIC = "~/odom";
constexpr auto DEFAULT_TRANSFORM_TOPIC = "/tf";

}  // namespace

namespace swerve_drive_controller
{

using namespace std::chrono_literals;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using lifecycle_msgs::msg::State;

Wheel::Wheel(
  std::reference_wrapper<hardware_interface::LoanedCommandInterface> velocity,
  std::reference_wrapper<const hardware_interface::LoanedStateInterface> feedback, std::string name)
: velocity_(velocity), feedback_(feedback), name_(std::move(name))
{
}

void Wheel::set_velocity(double velocity) { static_cast<void>(velocity_.get().set_value(velocity)); }

double Wheel::get_feedback() { return Wheel::feedback_.get().get_optional().value(); }

void Wheel::set_feedback_ok(
  std::optional<std::reference_wrapper<const hardware_interface::LoanedStateInterface>> feedback_ok)
{
  feedback_ok_ = feedback_ok;
}

bool Wheel::feedback_is_valid() const
{
  // Hardware that does not export a feedback_ok interface keeps the old
  // behaviour (the velocity is treated as a measurement).
  if (!feedback_ok_.has_value())
  {
    return true;
  }
  const auto value = feedback_ok_->get().get_optional();
  return value.has_value() && value.value() > 0.5;
}

Axle::Axle(
  std::reference_wrapper<hardware_interface::LoanedCommandInterface> position,
  std::reference_wrapper<const hardware_interface::LoanedStateInterface> feedback, std::string name)
: position_(position), feedback_(feedback), name_(std::move(name))
{
}

void Axle::set_position(double position) { static_cast<void>(position_.get().set_value(position)); }

double Axle::get_feedback() { return Axle::feedback_.get().get_optional().value(); }

SwerveController::SwerveController()

: controller_interface::ChainableControllerInterface()
{
}

CallbackReturn SwerveController::on_init()
{
  auto node = get_node();
  if (!node)
  {
    RCLCPP_ERROR(node->get_logger(), "Node is null in on_init");
    return controller_interface::CallbackReturn::ERROR;
  }
  try
  {
    // Create the parameter listener and get the parameters
    param_listener_ = std::make_shared<ParamListener>(get_node());
    params_ = param_listener_->get_params();

    swerveDriveKinematics_.calculate_wheel_position(
      params_.wheelbase, params_.trackwidth, params_.offset[0], params_.offset[1]);
  }
  catch (const std::exception & e)
  {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration SwerveController::command_interface_configuration() const
{
  std::vector<std::string> conf_names;
  conf_names.push_back(params_.front_left_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.front_right_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.rear_left_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.rear_right_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.front_left_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.front_right_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.rear_left_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.rear_right_axle_joint + "/" + HW_IF_POSITION);
  return {interface_configuration_type::INDIVIDUAL, conf_names};
}

InterfaceConfiguration SwerveController::state_interface_configuration() const
{
  std::vector<std::string> conf_names;
  conf_names.push_back(params_.front_left_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.front_right_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.rear_left_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.rear_right_wheel_joint + "/" + HW_IF_VELOCITY);
  conf_names.push_back(params_.front_left_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.front_right_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.rear_left_axle_joint + "/" + HW_IF_POSITION);
  conf_names.push_back(params_.rear_right_axle_joint + "/" + HW_IF_POSITION);
  if (params_.use_feedback_validity)
  {
    conf_names.push_back(params_.front_left_wheel_joint + "/feedback_ok");
    conf_names.push_back(params_.front_right_wheel_joint + "/feedback_ok");
    conf_names.push_back(params_.rear_left_wheel_joint + "/feedback_ok");
    conf_names.push_back(params_.rear_right_wheel_joint + "/feedback_ok");
  }
  return {interface_configuration_type::INDIVIDUAL, conf_names};
}

CallbackReturn SwerveController::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto logger = get_node()->get_logger();
  try
  {
    if (params_.front_left_wheel_joint.empty())
    {
      RCLCPP_ERROR(logger, "front_left_wheel_joint_name is not set");
      return CallbackReturn::ERROR;
    }
    if (params_.front_right_wheel_joint.empty())
    {
      RCLCPP_ERROR(logger, "front_right_wheel_joint_name is not set");
      return CallbackReturn::ERROR;
    }
    if (params_.rear_left_wheel_joint.empty())
    {
      RCLCPP_ERROR(logger, "rear_left_wheel_joint_name is not set");
      return CallbackReturn::ERROR;
    }
    if (params_.rear_right_wheel_joint.empty())
    {
      RCLCPP_ERROR(logger, "rear_right_wheel_joint_name is not set");
      return CallbackReturn::ERROR;
    }
    if (params_.front_left_axle_joint.empty())
    {
      RCLCPP_ERROR(logger, "front_left_axle_joint_name is not set");
      return CallbackReturn::ERROR;
    }
    if (params_.front_right_axle_joint.empty())
    {
      RCLCPP_ERROR(logger, "front_right_axle_joint_name is not set");
      return CallbackReturn::ERROR;
    }
    if (params_.rear_left_axle_joint.empty())
    {
      RCLCPP_ERROR(logger, "rear_left_axle_joint_name_ is not set");
      return CallbackReturn::ERROR;
    }
    if (params_.rear_right_axle_joint.empty())
    {
      RCLCPP_ERROR(logger, "rear_right_axle_joint_name_ is not set");
      return CallbackReturn::ERROR;
    }
    wheel_joint_names[0] = params_.front_left_wheel_joint;
    wheel_joint_names[1] = params_.front_right_wheel_joint;
    wheel_joint_names[2] = params_.rear_left_wheel_joint;
    wheel_joint_names[3] = params_.rear_right_wheel_joint;
    axle_joint_names[0] = params_.front_left_axle_joint;
    axle_joint_names[1] = params_.front_right_axle_joint;
    axle_joint_names[2] = params_.rear_left_axle_joint;
    axle_joint_names[3] = params_.rear_right_axle_joint;
    cmd_vel_timeout_ =
      std::chrono::milliseconds(static_cast<int>(params_.cmd_vel_timeout * 1000.0));
    if (!reset())
    {
      return CallbackReturn::ERROR;
    }

    // Reference interfaces (linear.x, linear.y, angular.z); the controller
    // owns the handles so update_reference_from_subscribers() works even when
    // the controller manager has not (yet) queried the exported list.
    reference_interfaces_ = create_reference_interfaces();

    TwistStamped empty_twist;
    empty_twist.header.stamp = get_node()->now();
    empty_twist.twist.linear.x = 0.0;
    empty_twist.twist.linear.y = 0.0;
    empty_twist.twist.angular.z = 0.0;
    command_msg_ = empty_twist;
    received_velocity_msg_.set(empty_twist);

    if (params_.use_stamped_vel)
    {
      velocity_command_subscriber_ = get_node()->create_subscription<TwistStamped>(
        DEFAULT_COMMAND_TOPIC, rclcpp::SystemDefaultsQoS(),
        [this, logger](const std::shared_ptr<TwistStamped> msg) -> void
        {
          if (!subscriber_is_active_)
          {
            RCLCPP_WARN(logger, "Can't accept new commands. subscriber is inactive");
            return;
          }
          if ((msg->header.stamp.sec == 0) && (msg->header.stamp.nanosec == 0))
          {
            RCLCPP_WARN_ONCE(
              logger,
              "Received TwistStamped with zero timestamp, setting it to current "
              "time, this message will only be shown once");
            msg->header.stamp = get_node()->get_clock()->now();
          }
          received_velocity_msg_.try_set(*msg);
        });

      velocity_command_unstamped_subscriber_ =
        get_node()->create_subscription<geometry_msgs::msg::Twist>(
          DEFAULT_COMMAND_UNSTAMPED_TOPIC, rclcpp::SystemDefaultsQoS(),
          [this, logger](const std::shared_ptr<geometry_msgs::msg::Twist> msg) -> void
          {
            if (!subscriber_is_active_)
            {
              return;
            }
            TwistStamped stamped;
            stamped.header.stamp = get_node()->get_clock()->now();
            stamped.twist = *msg;
            received_velocity_msg_.try_set(stamped);
          });
    }
    else
    {
      velocity_command_unstamped_subscriber_ =
        get_node()->create_subscription<geometry_msgs::msg::Twist>(
          DEFAULT_COMMAND_TOPIC, rclcpp::SystemDefaultsQoS(),
          [this, logger](const std::shared_ptr<geometry_msgs::msg::Twist> msg) -> void
          {
            if (!subscriber_is_active_)
            {
              return;
            }
            TwistStamped stamped;
            stamped.header.stamp = get_node()->get_clock()->now();
            stamped.twist = *msg;
            received_velocity_msg_.try_set(stamped);
          });
    }

    odometry_publisher_ = get_node()->create_publisher<nav_msgs::msg::Odometry>(
      DEFAULT_ODOMETRY_TOPIC, rclcpp::SystemDefaultsQoS());

    disabled_wheels_sub_ = get_node()->create_subscription<std_msgs::msg::Int32MultiArray>(
      "~/disabled_wheels", rclcpp::SystemDefaultsQoS(),
      [this, logger](const std::shared_ptr<std_msgs::msg::Int32MultiArray> msg) -> void
      {
        std::array<bool, 4> new_active = {{true, true, true, true}};
        user_disabled_wheels_.fill(false);
        for (int idx : msg->data)
        {
          if (idx >= 0 && idx < 4)
          {
            new_active[idx] = false;
            user_disabled_wheels_[idx] = true;
            RCLCPP_WARN(
              logger,
              "[SwerveController] Wheel %d (%s) set to DISABLED (degraded mode active)",
              idx, wheel_joint_names[idx].c_str());
          }
        }
        active_wheels_ = new_active;
        publish_degraded_wheels_status();
      });

    // Latched status topic: the list of wheels that are currently inactive.
    degraded_wheels_status_publisher_ =
      get_node()->create_publisher<std_msgs::msg::Int32MultiArray>(
      "~/degraded_wheels_status",
      rclcpp::QoS(1).transient_local().reliable());
    publish_degraded_wheels_status();

    realtime_odometry_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(
        odometry_publisher_);

    std::string tf_prefix = "";
    tf_prefix = std::string(get_node()->get_namespace());
    if (tf_prefix == "/")
    {
      tf_prefix = "";
    }
    else
    {
      tf_prefix = tf_prefix + "/";
    }

    const auto odom_frame_id = tf_prefix + params_.odom;
    const auto base_frame_id = tf_prefix + params_.base_footprint;
    // odometry_message_ = realtime_odometry_publisher_->msg_;
    odometry_message_.header.frame_id = odom_frame_id;
    odometry_message_.child_frame_id = base_frame_id;

    odometry_message_.twist =
      geometry_msgs::msg::TwistWithCovariance(rosidl_runtime_cpp::MessageInitialization::ALL);

    constexpr std::size_t NUM_DIMENSIONS = 6;
    for (std::size_t index = 0; index < 6; ++index)
    {
      const std::size_t diagonal_index = NUM_DIMENSIONS * index + index;
      odometry_message_.pose.covariance[diagonal_index] = params_.pose_covariance_diagonal[index];
      odometry_message_.twist.covariance[diagonal_index] = params_.twist_covariance_diagonal[index];
    }
    odometry_transform_publisher_ = get_node()->create_publisher<tf2_msgs::msg::TFMessage>(
      DEFAULT_TRANSFORM_TOPIC, rclcpp::SystemDefaultsQoS());

    realtime_odometry_transform_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>(
        odometry_transform_publisher_);

    odometry_transform_message_.transforms.resize(1);
    odometry_transform_message_.transforms.front().header.frame_id = odom_frame_id;
    odometry_transform_message_.transforms.front().child_frame_id = base_frame_id;

    joint_commands_publisher_ = get_node()->create_publisher<sensor_msgs::msg::JointState>(
      "~/joint_commands", rclcpp::SystemDefaultsQoS());
    realtime_joint_commands_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(
        joint_commands_publisher_);
    joint_commands_message_.name = {
      axle_joint_names[0], axle_joint_names[1], axle_joint_names[2], axle_joint_names[3],
      wheel_joint_names[0], wheel_joint_names[1], wheel_joint_names[2], wheel_joint_names[3]
    };
    joint_commands_message_.position.resize(8, 0.0);
    joint_commands_message_.velocity.resize(8, 0.0);
    joint_commands_message_.effort.resize(8, 0.0);

    previous_update_timestamp_ = get_node()->get_clock()->now();
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(logger, "EXCEPTION DURING on_configure: %s", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveController::on_activate(const rclcpp_lifecycle::State &)
{
  auto logger = get_node()->get_logger();

  wheel_handles_.resize(4);
  for (std::size_t i = 0; i < 4; i++)
  {
    wheel_handles_[i] = get_wheel(command_interfaces_, state_interfaces_, wheel_joint_names[i]);
  }

  axle_handles_.resize(4);
  for (std::size_t i = 0; i < 4; i++)
  {
    axle_handles_[i] = get_axle(command_interfaces_, state_interfaces_, axle_joint_names[i]);
  }

  for (std::size_t i = 0; i < wheel_handles_.size(); ++i)
  {
    if (!wheel_handles_[i])
    {
      RCLCPP_ERROR(logger, "ERROR IN FETCHING wheel handle for: %s", wheel_joint_names[i].c_str());
      return CallbackReturn::ERROR;
    }
    wheel_handles_[i]->set_velocity(0.0);
  }

  if (params_.use_feedback_validity)
  {
    for (std::size_t i = 0; i < wheel_handles_.size(); ++i)
    {
      auto feedback_ok = std::find_if(
        state_interfaces_.begin(), state_interfaces_.end(),
        [this, i](const auto & interface)
        {
          return interface.get_prefix_name() == wheel_joint_names[i] &&
          interface.get_interface_name() == "feedback_ok";
        });
      if (feedback_ok == state_interfaces_.end())
      {
        RCLCPP_ERROR(
          logger,
          "use_feedback_validity is true but %s/feedback_ok is not exported by the "
          "hardware interface - cannot tell a missing status frame from a stalled wheel",
          wheel_joint_names[i].c_str());
        return CallbackReturn::ERROR;
      }
      wheel_handles_[i]->set_feedback_ok(std::ref(*feedback_ok));
    }
    RCLCPP_INFO(
      logger,
      "Stall/reverse detection skips a wheel while its ESC feedback is missing "
      "(feedback_ok interface enabled)");
  }

  for (std::size_t i = 0; i < axle_handles_.size(); ++i)
  {
    if (!axle_handles_[i])
    {
      RCLCPP_ERROR(logger, "ERROR IN FETCHING axle handle for: %s", axle_joint_names[i].c_str());
      return CallbackReturn::ERROR;
    }
    double current_pos = axle_handles_[i]->get_feedback();
    axle_handles_[i]->set_position(current_pos);
    previous_steering_angles_[i] = current_pos;
  }

  stall_counter_.fill(0);
  recovery_cooldown_counter_.fill(0);
  reverse_counter_.fill(0);
  reverse_grace_.fill(0);
  reverse_cmd_sign_.fill(0);

  is_halted_ = false;
  subscriber_is_active_ = true;
  limited_vx_ = 0.0;
  limited_vy_ = 0.0;
  limited_wz_ = 0.0;
  previous_command_timestamp_ = rclcpp::Time(0, 0, RCL_CLOCK_UNINITIALIZED);
  swerveDriveKinematics_.reset_inversion_state();

  // Tell the operator which wheels are excluded from the stall detection.
  if (params_.stall_detection_wheels.size() == 4)
  {
    for (std::size_t i = 0; i < 4; ++i)
    {
      if (!params_.stall_detection_wheels[i])
      {
        RCLCPP_WARN(
          logger,
          "Stall detection is DISABLED for wheel %zu (%s).  A stalled wheel "
          "of this axis will not be detected and will not be cut off "
          "automatically.",
          i, wheel_joint_names[i].c_str());
      }
    }
  }
  else
  {
    RCLCPP_ERROR(
      logger,
      "stall_detection_wheels must contain exactly 4 entries (got %zu) - the "
      "stall detection is disabled for every wheel.",
      params_.stall_detection_wheels.size());
  }

  RCLCPP_INFO(logger, "Subscriber and publisher are now active.");
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type SwerveController::update_reference_from_subscribers(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  auto logger = get_node()->get_logger();

  auto current_ref_op = received_velocity_msg_.try_get();
  if (current_ref_op.has_value())
  {
    command_msg_ = current_ref_op.value();
  }

  const auto age_of_last_command = time - command_msg_.header.stamp;
  // Brake if cmd_vel has timeout, override the stored command
  if (age_of_last_command > cmd_vel_timeout_)
  {
    for (auto & reference : reference_interfaces_)
    {
      (void)reference->set_value(0.0);
    }
  }
  else if (
    std::isfinite(command_msg_.twist.linear.x) && std::isfinite(command_msg_.twist.linear.y) &&
    std::isfinite(command_msg_.twist.angular.z))
  {
    (void)reference_interfaces_[0]->set_value(command_msg_.twist.linear.x);
    (void)reference_interfaces_[1]->set_value(command_msg_.twist.linear.y);
    (void)reference_interfaces_[2]->set_value(command_msg_.twist.angular.z);
  }
  else
  {
    RCLCPP_WARN_SKIPFIRST_THROTTLE(
      logger, *get_node()->get_clock(),
      static_cast<rcutils_duration_value_t>(cmd_vel_timeout_.count()),
      "Command message contains NaNs. Not updating reference interfaces.");
  }

  return controller_interface::return_type::OK;
}

controller_interface::return_type SwerveController::update_and_write_commands(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  auto logger = get_node()->get_logger();

  // If handles are empty (controller deactivated), return early
  if (wheel_handles_.empty() || axle_handles_.empty())
  {
    return controller_interface::return_type::OK;
  }

  double target_vx = reference_interfaces_[0]->get_optional().value_or(
    std::numeric_limits<double>::quiet_NaN());
  double target_vy = reference_interfaces_[1]->get_optional().value_or(
    std::numeric_limits<double>::quiet_NaN());
  double target_wz = reference_interfaces_[2]->get_optional().value_or(
    std::numeric_limits<double>::quiet_NaN());

  if (!std::isfinite(target_vx) || !std::isfinite(target_vy) || !std::isfinite(target_wz))
  {
    // NaNs occur on initialization when the reference interfaces are not yet set
    return controller_interface::return_type::OK;
  }

  // Acceleration slew-rate limiter
  double dt = 0.0;
  if (previous_command_timestamp_.nanoseconds() > 0)
  {
    dt = (time - previous_command_timestamp_).seconds();
  }
  previous_command_timestamp_ = time;

  if (dt > 0.0001 && dt < 1.0)
  {
    if (params_.max_linear_acceleration > 0.0)
    {
      double max_dv = params_.max_linear_acceleration * dt;
      double dv_x = target_vx - limited_vx_;
      double dv_y = target_vy - limited_vy_;
      double dv_mag = std::hypot(dv_x, dv_y);
      if (dv_mag > max_dv)
      {
        limited_vx_ += (dv_x / dv_mag) * max_dv;
        limited_vy_ += (dv_y / dv_mag) * max_dv;
      }
      else
      {
        limited_vx_ = target_vx;
        limited_vy_ = target_vy;
      }
    }
    else
    {
      limited_vx_ = target_vx;
      limited_vy_ = target_vy;
    }

    if (params_.max_angular_acceleration > 0.0)
    {
      double max_dw = params_.max_angular_acceleration * dt;
      double dw = target_wz - limited_wz_;
      if (std::abs(dw) > max_dw)
      {
        limited_wz_ += std::copysign(max_dw, dw);
      }
      else
      {
        limited_wz_ = target_wz;
      }
    }
    else
    {
      limited_wz_ = target_wz;
    }
  }
  else
  {
    limited_vx_ = target_vx;
    limited_vy_ = target_vy;
    limited_wz_ = target_wz;
  }

  const bool is_stop = (std::fabs(limited_vx_) < EPS) && (std::fabs(limited_vy_) < EPS) &&
                       (std::fabs(limited_wz_) < EPS);

  std::array<double, 4> current_steering_angles{};
  for (std::size_t i = 0; i < 4; ++i)
  {
    if (axle_handles_[i].has_value())
    {
      current_steering_angles[i] = axle_handles_[i]->get_feedback();
    }
    else
    {
      current_steering_angles[i] = previous_steering_angles_[i];
    }
  }

  std::array<WheelCommand, 4> wheel_command{};
  if (is_stop)
  {
    for (std::size_t i = 0; i < 4; ++i)
    {
      wheel_command[i].drive_velocity = 0.0;
      wheel_command[i].drive_angular_velocity = 0.0;
      wheel_command[i].steering_angle = previous_steering_angles_[i];
      reverse_warn_counter_[i] = 0;

      // Auto-recovery: if a wheel was automatically disabled due to stall (and not user-disabled),
      // allow recovery after resting for 1.5 seconds (150 cycles at 100Hz)
      if (params_.enable_auto_fault_cutoff && !user_disabled_wheels_[i] && !active_wheels_[i])
      {
        recovery_cooldown_counter_[i]++;
        if (recovery_cooldown_counter_[i] > 150)
        {
          active_wheels_[i] = true;
          stall_counter_[i] = 0;
          recovery_cooldown_counter_[i] = 0;
          stall_ramping_[i] = false;
          stall_ramp_remaining_[i] = 0.0;
          RCLCPP_INFO(
            logger,
            "🔄 [SwerveController] Wheel %zu (%s) auto-recovered after stop! Re-enabled for driving.",
            i, wheel_joint_names[i].c_str());
          publish_degraded_wheels_status();
        }
      }
      else
      {
        if (active_wheels_[i])
        {
          stall_counter_[i] = 0;
        }
        recovery_cooldown_counter_[i] = 0;
        stall_ramping_[i] = false;
        stall_ramp_remaining_[i] = 0.0;
      }
    }
  }
  else
  {
    wheel_command = swerveDriveKinematics_.compute_wheel_commands(
      limited_vx_, limited_vy_, limited_wz_, params_.wheel_radius);

    // Optimize against previous commanded reference angles (not lagging feedback) to prevent
    // mid-maneuver reversals caused by actuator tracking latency
    wheel_command =
      swerveDriveKinematics_.optimize_wheel_commands(
        wheel_command, previous_steering_angles_,
        params_.min_steering_angle, params_.max_steering_angle,
        params_.enable_steering_angle_limits);
  }

  // 1. Proportional Desaturation across all 4 wheels to preserve commanded curvature
  double max_speed = 0.0;
  for (std::size_t i = 0; i < 4; ++i)
  {
    max_speed = std::max(max_speed, std::abs(wheel_command[i].drive_velocity));
  }
  const double max_allowed_velocity = params_.front_left_velocity_threshold;
  if (max_speed > max_allowed_velocity && max_speed > 0.0)
  {
    const double scale = max_allowed_velocity / max_speed;
    for (std::size_t i = 0; i < 4; ++i)
    {
      wheel_command[i].drive_velocity *= scale;
    }
  }

  // 2. Compute drive angular velocities
  for (std::size_t i = 0; i < 4; ++i)
  {
    if (params_.wheel_radius > 0.0)
    {
      wheel_command[i].drive_angular_velocity = wheel_command[i].drive_velocity / params_.wheel_radius;
    }
  }

  // 3. Synchronized steering-error velocity scaling (unifies all 4 wheels to avoid yaw skew)
  // Allows 100% full speed within a 25-degree tracking error deadband for agile, responsive drive.
  // Smoothly scales down with cosine roll-off only during large angular transitions, never below 30%.
  constexpr double error_deadband = 0.436332;  // 25 degrees in radians
  double min_velocity_scale = 1.0;
  for (std::size_t i = 0; i < 4; i++)
  {
    double steering_error = std::abs(
      angles::shortest_angular_distance(
        current_steering_angles[i], wheel_command[i].steering_angle));

    double scale = 1.0;
    if (steering_error > error_deadband)
    {
      scale = std::max(0.3, std::cos(steering_error - error_deadband));
    }
    min_velocity_scale = std::min(min_velocity_scale, scale);
  }

  for (std::size_t i = 0; i < 4; i++)
  {
    // Apply coordinated velocity scaling
    wheel_command[i].drive_velocity *= min_velocity_scale;
    wheel_command[i].drive_angular_velocity *= min_velocity_scale;

    // Fault-tolerant degraded mode: zero drive speed on disabled wheels
    if (!active_wheels_[i])
    {
      wheel_command[i].drive_velocity = 0.0;
      wheel_command[i].drive_angular_velocity = 0.0;
    }
  }

  // 4. Steering slew-rate limiter
  //
  // ros2_control binds a joint_limits saturation limiter to every position
  // command interface.  The limiter narrows the accepted position window to
  // +/- max_velocity * dt around the previous command, so a large steering
  // step (e.g. right after activation, when the encoder zero point does not
  // match the commanded angle) is reported as
  //   "Command of at least one joint is out of limits"
  // even though the commanded angle itself is inside the URDF position
  // limits.  Slewing the setpoint here keeps every command inside that
  // window and avoids violent steering steps on the real chassis.
  //
  // The limiter is applied *after* the steering-error velocity scaling above
  // on purpose: the scaling has to see the requested target angle, otherwise
  // the chassis would drive on while the wheels are still slewing.
  if (params_.max_steering_velocity > 0.0)
  {
    const double steering_dt = period.seconds();
    if (steering_dt > 0.0 && steering_dt < 1.0)
    {
      const double max_delta = params_.max_steering_velocity * steering_dt;
      for (std::size_t i = 0; i < 4; i++)
      {
        const double delta = wheel_command[i].steering_angle - previous_steering_angles_[i];
        if (std::abs(delta) > max_delta)
        {
          wheel_command[i].steering_angle =
            previous_steering_angles_[i] + std::copysign(max_delta, delta);
        }
      }
    }
  }

  // Auto fault-detection and stall protection
  if (!is_stop && !params_.open_loop)
  {
    // 1. Reverse rotation safety & protection (never auto-inverts in software to prevent runaway).
    // A commanded direction change (e.g. rapid reversal) legitimately produces a transient
    // where the wheel still spins the old way. Give it a grace period and ensure steering is aligned.
    for (std::size_t i = 0; i < 4; i++)
    {
      if (active_wheels_[i] && wheel_handles_[i].has_value())
      {
        if (!wheel_handles_[i]->feedback_is_valid())
        {
          // No fresh telemetry: the velocity is the "missing feedback"
          // fallback, not a measurement.  Do not accuse the wheel of
          // running backwards because of it.
          reverse_counter_[i] = 0;
          reverse_cmd_sign_[i] = 0;
          reverse_grace_[i] = 0;
          continue;
        }
        double cmd_v = wheel_command[i].drive_velocity;
        double meas_v = wheel_handles_[i]->get_feedback() * params_.wheel_radius;
        double steering_error = std::abs(
          angles::shortest_angular_distance(
            current_steering_angles[i], wheel_command[i].steering_angle));

        if (std::abs(cmd_v) > 0.30)
        {
          const int sign = cmd_v > 0.0 ? 1 : -1;
          if (reverse_cmd_sign_[i] != 0 && sign != reverse_cmd_sign_[i])
          {
            reverse_grace_[i] = 50;  // ~0.5s at 100Hz
            reverse_counter_[i] = 0;
          }
          reverse_cmd_sign_[i] = sign;
        }

        if (reverse_grace_[i] > 0 || steering_error > 0.35)
        {
          if (reverse_grace_[i] > 0)
          {
            --reverse_grace_[i];
          }
          reverse_counter_[i] = 0;
        }
        else if (std::abs(cmd_v) > 0.30 && (cmd_v * meas_v < -0.10))
        {
          reverse_counter_[i]++;
          RCLCPP_WARN_THROTTLE(
            logger, *get_node()->get_clock(), 1000,
            "⚠️ [SwerveController] Wheel %zu (%s) appears to be ROTATING IN REVERSE! "
            "(cmd: %.2f m/s, actual: %.2f m/s). Check motor phase wiring or ESC configuration!",
            i, wheel_joint_names[i].c_str(), cmd_v, meas_v);
          if (reverse_counter_[i] > 30)  // ~0.3s at 100Hz
          {
            if (params_.enable_auto_fault_cutoff)
            {
              active_wheels_[i] = false;
              wheel_command[i].drive_velocity = 0.0;
              wheel_command[i].drive_angular_velocity = 0.0;
              RCLCPP_ERROR(
                logger,
                "[SwerveController] Wheel %zu (%s) rotating in REVERSE for too long. "
                "Drive cut off, degraded drive mode active. "
                "Check the motor phase wiring and the 'direction' parameter of that wheel.",
                i, wheel_joint_names[i].c_str());
              publish_degraded_wheels_status();
            }
          }
        }
        else
        {
          reverse_counter_[i] = 0;
        }
      }
    }

    // 2. Locked rotor / stall detection and motor protection
    // Count how many wheels are clearly driving
    int moving_wheels = 0;
    for (std::size_t j = 0; j < 4; ++j)
    {
      if (wheel_handles_[j].has_value() &&
          wheel_handles_[j]->feedback_is_valid() &&
          std::abs(wheel_handles_[j]->get_feedback() * params_.wheel_radius) > 0.20)
      {
        moving_wheels++;
      }
    }

    int stall_limit_cycles = std::max(10, static_cast<int>(params_.stall_timeout_sec * 100.0));

    // The stall detection can be switched off per wheel.  A wheel whose ESC
    // does not broadcast its status keeps a speed feedback of 0, which is
    // indistinguishable from a locked rotor - such a wheel would trigger a
    // false stall warning (and a false power cut) over and over again.
    const std::vector<bool> & stall_mask = params_.stall_detection_wheels;
    const bool stall_mask_valid = stall_mask.size() == 4;

    for (std::size_t i = 0; i < 4; i++)
    {
      if (stall_mask_valid && !stall_mask[i])
      {
        // Stall detection is disabled for this wheel: never count it as
        // stalled and never cut its power.
        stall_counter_[i] = 0;
        stall_ramping_[i] = false;
        stall_ramp_remaining_[i] = 0.0;
        continue;
      }

      if (active_wheels_[i] && wheel_handles_[i].has_value())
      {
        if (!wheel_handles_[i]->feedback_is_valid())
        {
          // The ESC stopped broadcasting status (or the CAN bridge dropped
          // the frames).  Its velocity is 0/frozen, which looks exactly
          // like a locked rotor.  Skip the stall check instead of cutting
          // the drive of a wheel that may be running fine.
          stall_counter_[i] = 0;
          stall_ramping_[i] = false;
          stall_ramp_remaining_[i] = 0.0;
          RCLCPP_WARN_THROTTLE(
            logger, *get_node()->get_clock(), 2000,
            "⚠️ [SwerveController] Wheel %zu (%s): no fresh ESC feedback "
            "(feedback_ok=0). Stall detection is skipped; check the VESC "
            "'Send Status Over CAN' setting and the CAN bridge.",
            i, wheel_joint_names[i].c_str());
          continue;
        }
        double cmd_speed = std::abs(wheel_command[i].drive_velocity);
        double actual_speed = std::abs(wheel_handles_[i]->get_feedback() * params_.wheel_radius);
        double speed_error = std::abs(cmd_speed - actual_speed);
        double steering_error = std::abs(
          angles::shortest_angular_distance(
            current_steering_angles[i], wheel_command[i].steering_angle));

        // Only evaluate stall if:
        // 1) Commanded drive velocity exceeds threshold (cmd_speed >= stall_min_velocity)
        // 2) Steering angle has aligned (steering_error < 0.35 rad)
        // 3) At least 2 other wheels are moving (> 0.20 m/s), indicating the robot as a whole is driving
        // 4) Severe stall: motor locked (actual_speed < 0.08 m/s) OR tracking error ratio exceeds stall_speed_error_ratio
        bool is_stalled = (cmd_speed >= params_.stall_min_velocity) &&
                          (steering_error < 0.35) &&
                          (moving_wheels >= 2) &&
                          (actual_speed < 0.08 || (speed_error / cmd_speed > params_.stall_speed_error_ratio));

        if (is_stalled)
        {
          stall_counter_[i]++;
          if (stall_counter_[i] > stall_limit_cycles)
          {
            if (params_.enable_auto_fault_cutoff)
            {
              // Ramp the drive velocity down to zero before the power is cut
              // (issue #260).  Cutting the power while the motor is still
              // pushing against the obstacle causes a sudden current spike
              // and a hard mechanical stop.
              const double ramp_total = params_.stall_cutoff_ramp_sec;
              if (ramp_total > 0.0)
              {
                if (!stall_ramping_[i])
                {
                  stall_ramping_[i] = true;
                  stall_ramp_remaining_[i] = ramp_total;
                  RCLCPP_ERROR(
                    logger,
                    "⚡ [SwerveController] Wheel %zu (%s) is stalled "
                    "(cmd: %.2f m/s, actual: %.2f m/s). Ramping the drive down "
                    "over %.2f s before the power is cut.",
                    i, wheel_joint_names[i].c_str(), cmd_speed, actual_speed, ramp_total);
                }

                const double ramp_dt = period.seconds() > 0.0 ? period.seconds() : 0.01;
                stall_ramp_remaining_[i] =
                  std::max(0.0, stall_ramp_remaining_[i] - ramp_dt);
                const double scale = stall_ramp_remaining_[i] / ramp_total;
                wheel_command[i].drive_velocity *= scale;
                wheel_command[i].drive_angular_velocity *= scale;

                if (stall_ramp_remaining_[i] > 0.0)
                {
                  // Still ramping: the wheel stays active for now.
                  continue;
                }
              }

              stall_ramping_[i] = false;
              active_wheels_[i] = false;
              wheel_command[i].drive_velocity = 0.0;
              wheel_command[i].drive_angular_velocity = 0.0;
              RCLCPP_ERROR(
                logger,
                "⚡ [SwerveController] CRITICAL: Motor on wheel %zu (%s) locked/stalled! "
                "(cmd: %.2f m/s, actual: %.2f m/s). Automatically cut drive power & activating degraded drive mode! "
                "If the wheel turns freely by hand, the ESC probably does not "
                "broadcast its status (the speed feedback stays 0) - check the "
                "diagnostics.",
                i, wheel_joint_names[i].c_str(), cmd_speed, actual_speed);
              publish_degraded_wheels_status();
            }
            else
            {
              RCLCPP_WARN_THROTTLE(
                logger, *get_node()->get_clock(), 2000,
                "⚠️ [SwerveController] Wheel %zu (%s) potential stall detected "
                "(cmd: %.2f m/s, actual: %.2f m/s). Auto-cutoff disabled (enable_auto_fault_cutoff: false). "
                "Drive power is NOT cut - to continue on the remaining wheels run "
                "'just swerve-wheel-off %zu' (0=fl 1=fr 2=rl 3=rr), "
                "or set enable_auto_fault_cutoff: true to cut it automatically. "
                "NOTE: an ESC that does not broadcast its status looks exactly "
                "like a stalled wheel (the speed feedback stays 0) - check the "
                "diagnostics ('Alive (CAN ping) but no status broadcast') "
                "before suspecting a mechanical block.",
                i, wheel_joint_names[i].c_str(), cmd_speed, actual_speed, i);
            }
          }
        }
        else
        {
          stall_counter_[i] = 0;
          if (stall_ramping_[i])
          {
            // The stall cleared before the ramp finished: cancel the ramp and
            // drive the wheel normally again.
            stall_ramping_[i] = false;
            stall_ramp_remaining_[i] = 0.0;
            RCLCPP_WARN(
              logger,
              "🔄 [SwerveController] Wheel %zu (%s) recovered during the stall "
              "ramp-down. The drive power is kept.",
              i, wheel_joint_names[i].c_str());
          }
        }
      }
    }
  }

  for (std::size_t i = 0; i < 4; i++)
  {
    if (!axle_handles_[i].has_value() || !wheel_handles_[i].has_value())
    {
      throw std::runtime_error(
        "Axle or Wheel handle is nullptr for: " + axle_joint_names[i] + " / " +
        wheel_joint_names[i]);
    }



    if (is_stop)
    {
      axle_handles_[i]->set_position(previous_steering_angles_[i]);
    }
    else
    {
      axle_handles_[i]->set_position(wheel_command[i].steering_angle);
      previous_steering_angles_[i] = wheel_command[i].steering_angle;
    }
    wheel_handles_[i]->set_velocity(wheel_command[i].drive_angular_velocity);
  }

  const auto update_dt = time - previous_update_timestamp_;
  previous_update_timestamp_ = time;

  std::array<double, 4> velocity_array{};
  std::array<double, 4> steering_angle_array{};

  for (std::size_t i = 0; i < 4; ++i)
  {
    if (params_.open_loop)
    {
      velocity_array[i] = wheel_command[i].drive_velocity;
      steering_angle_array[i] = wheel_command[i].steering_angle;
    }
    else
    {
      velocity_array[i] = wheel_handles_[i]->get_feedback() * params_.wheel_radius;
      steering_angle_array[i] = axle_handles_[i]->get_feedback();
    }
  }
  odometry_ = swerveDriveKinematics_.update_odometry(
    velocity_array, steering_angle_array, update_dt.seconds(), active_wheels_);

  tf2::Quaternion orientation;
  orientation.setRPY(0.0, 0.0, odometry_.theta);

  if (realtime_odometry_publisher_)
  {
    odometry_message_.header.stamp = time;
    odometry_message_.pose.pose.position.x = odometry_.x;
    odometry_message_.pose.pose.position.y = odometry_.y;
    odometry_message_.pose.pose.orientation.x = orientation.x();
    odometry_message_.pose.pose.orientation.y = orientation.y();
    odometry_message_.pose.pose.orientation.z = orientation.z();
    odometry_message_.pose.pose.orientation.w = orientation.w();
    odometry_message_.twist.twist.linear.x = odometry_.vx;
    odometry_message_.twist.twist.linear.y = odometry_.vy;
    odometry_message_.twist.twist.angular.z = odometry_.wz;
    realtime_odometry_publisher_->try_publish(odometry_message_);
  }

  if (params_.enable_odom_tf && realtime_odometry_transform_publisher_)
  {
    auto & transform = odometry_transform_message_.transforms.front();
    transform.header.stamp = time;
    transform.transform.translation.x = odometry_.x;
    transform.transform.translation.y = odometry_.y;
    transform.transform.translation.z = 0.0;
    transform.transform.rotation.x = orientation.x();
    transform.transform.rotation.y = orientation.y();
    transform.transform.rotation.z = orientation.z();
    transform.transform.rotation.w = orientation.w();
    realtime_odometry_transform_publisher_->try_publish(odometry_transform_message_);
  }

  if (realtime_joint_commands_publisher_)
  {
    joint_commands_message_.header.stamp = time;
    for (std::size_t i = 0; i < 4; ++i)
    {
      joint_commands_message_.position[i] =
        is_stop ? previous_steering_angles_[i] : wheel_command[i].steering_angle;
      joint_commands_message_.velocity[i] = 0.0;
      joint_commands_message_.position[4 + i] = 0.0;
      joint_commands_message_.velocity[4 + i] = wheel_command[i].drive_angular_velocity;
    }
    realtime_joint_commands_publisher_->try_publish(joint_commands_message_);
  }

  previous_publish_timestamp_ = time;
  return controller_interface::return_type::OK;
}

CallbackReturn SwerveController::on_deactivate(const rclcpp_lifecycle::State &)
{
  subscriber_is_active_ = false;
  halt();
  wheel_handles_.clear();
  axle_handles_.clear();
  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveController::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (!reset())
  {
    return CallbackReturn::ERROR;
  }

  TwistStamped empty_twist;
  received_velocity_msg_.set(empty_twist);
  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveController::on_error(const rclcpp_lifecycle::State &)
{
  if (!reset())
  {
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

bool SwerveController::reset()
{
  subscriber_is_active_ = false;
  velocity_command_subscriber_.reset();
  velocity_command_unstamped_subscriber_.reset();
  disabled_wheels_sub_.reset();
  active_wheels_.fill(true);
  user_disabled_wheels_.fill(false);
  stall_counter_.fill(0);
  reverse_counter_.fill(0);
  reverse_grace_.fill(0);
  reverse_cmd_sign_.fill(0);
  recovery_cooldown_counter_.fill(0);
  reverse_warn_counter_.fill(0);
  publish_degraded_wheels_status();

  TwistStamped zero_twist;
  zero_twist.header.stamp = get_node()->get_clock()->now();
  zero_twist.twist.linear.x = 0.0;
  zero_twist.twist.linear.y = 0.0;
  zero_twist.twist.angular.z = 0.0;
  command_msg_ = zero_twist;
  received_velocity_msg_.set(zero_twist);
  swerveDriveKinematics_.reset_inversion_state();
  is_halted_ = false;
  return true;
}

CallbackReturn SwerveController::on_shutdown(const rclcpp_lifecycle::State &)
{
  return CallbackReturn::SUCCESS;
}

void SwerveController::publish_degraded_wheels_status()
{
  if (!degraded_wheels_status_publisher_) {return;}
  std_msgs::msg::Int32MultiArray message;
  for (std::size_t i = 0; i < active_wheels_.size(); ++i)
  {
    if (!active_wheels_[i]) {message.data.push_back(static_cast<int32_t>(i));}
  }
  degraded_wheels_status_publisher_->publish(message);
}

void SwerveController::halt()
{
  for (std::size_t i = 0; i < wheel_handles_.size(); ++i)
  {
    wheel_handles_[i]->set_velocity(0.0);
  }
  for (std::size_t i = 0; i < axle_handles_.size(); ++i)
  {
    axle_handles_[i]->set_position(0.0);
  }
}

bool SwerveController::on_set_chained_mode(bool /*chained_mode*/) { return true; }

std::vector<hardware_interface::CommandInterface::SharedPtr>
SwerveController::create_reference_interfaces()
{
  std::vector<hardware_interface::CommandInterface::SharedPtr> reference_interfaces;
  reference_interfaces.reserve(3);

  std::vector<std::string> reference_interface_names = {"/linear/x", "/linear/y", "/angular/z"};

  for (const auto & suffix : reference_interface_names)
  {
    auto reference_interface = std::make_shared<hardware_interface::CommandInterface>(
      get_node()->get_name(), suffix);
    (void)reference_interface->set_value(std::numeric_limits<double>::quiet_NaN());
    reference_interfaces.push_back(reference_interface);
  }

  return reference_interfaces;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
SwerveController::on_export_reference_interfaces_list()
{
  // Values are owned by the handles since ros2_control 6.14; keep the same
  // objects across the export so the controller and the controller manager
  // share one state.
  if (reference_interfaces_.empty())
  {
    reference_interfaces_ = create_reference_interfaces();
  }
  return reference_interfaces_;
}

}  // namespace swerve_drive_controller

#include "class_loader/register_macro.hpp"

CLASS_LOADER_REGISTER_CLASS(
  swerve_drive_controller::SwerveController, controller_interface::ChainableControllerInterface)
