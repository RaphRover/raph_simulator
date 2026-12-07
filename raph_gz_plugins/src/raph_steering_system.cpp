// Copyright 2025-2026 Fictionlab sp. z o.o.
// Plugin to support Raph Rover Ackermann steering and its different steering modes
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/twist.pb.h>
#include <gz/msgs/double.pb.h>

#include <rclcpp/rclcpp.hpp>
#include <ackermann_msgs/msg/ackermann_drive.hpp>
#include <raph_interfaces/msg/steering_mode.hpp>
#include <raph_interfaces/msg/turn_in_place_drive.hpp>
#include <raph_interfaces/srv/set_steering_mode.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>

namespace raph_gz_plugins
{

constexpr double kSteeringAngleTolerance = 0.08;

static double Step(double value, double max_change, double target)
{
  return value + std::clamp(target - value, -max_change, max_change);
}

class RaphSteeringSystem
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
private:
  struct AckermannTarget
  {
    double steering_angle;
    double steering_angle_velocity;
    double speed;
    double acceleration;
    double jerk;
  };

  struct TurnInPlaceTarget
  {
    double angular_velocity;
    double acceleration;
  };

  gz::transport::Node gz_node_;
  gz::transport::Node::Publisher left_steering_joint_pub_;
  gz::transport::Node::Publisher right_steering_joint_pub_;
  gz::transport::Node::Publisher left_steering_wheel_pub_;
  gz::transport::Node::Publisher right_steering_wheel_pub_;
  gz::transport::Node::Publisher left_drive_wheel_pub_;
  gz::transport::Node::Publisher right_drive_wheel_pub_;


  std::shared_ptr<rclcpp::Node> ros_node_;
  rclcpp::Subscription<ackermann_msgs::msg::AckermannDrive>::SharedPtr cmd_ackermann_sub_;
  rclcpp::Service<raph_interfaces::srv::SetSteeringMode>::SharedPtr steering_mode_service_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<raph_interfaces::msg::TurnInPlaceDrive>::SharedPtr cmd_turn_in_place_sub_;

  std::string robot_ns_;

  gz::sim::Model model_;

  double wheelbase_;
  double max_steering_angle_;
  double turn_in_place_angle_;
  double max_wheel_speed_;
  double track_width_;
  double wheel_radius_;
  double max_turn_in_place_angular_velocity_;
  double ackermann_deceleration_{5.0};
  double turn_in_place_deceleration_{8.0};
  double input_timeout_{0.5};
  double cmd_vel_acceleration_{2.0};
  double cmd_vel_jerk_{0.0};
  double cmd_vel_steering_angle_velocity_{4.0};

  std::string left_steering_joint_;
  std::string right_steering_joint_;

  std::string left_steering_wheel_joint_;
  std::string right_steering_wheel_joint_;
  std::string left_drive_wheel_joint_;
  std::string right_drive_wheel_joint_;

  std::optional<AckermannTarget> ackermann_target_;
  std::optional<TurnInPlaceTarget> turn_in_place_target_;
  std::optional<std::chrono::steady_clock::time_point> last_set_target_stamp_;

  double current_linear_speed_{0.0};
  double current_linear_acceleration_{0.0};
  double current_turn_in_place_velocity_{0.0};
  double current_steering_angle_{0.0};

  bool idle_mode_{false};
  bool configured_{false};

  uint8_t current_steering_mode_{raph_interfaces::msg::SteeringMode::ACKERMANN};

public:
  void Configure(
    const gz::sim::Entity & entity,
    const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & /*ecm*/,
    gz::sim::EventManager & /*eventMgr*/) override
  {
    model_ = gz::sim::Model(entity);

    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }

    robot_ns_ = sdf->Get<std::string>("robot_namespace", "").first;

    if (!robot_ns_.empty() && robot_ns_.back() == '/') {
     robot_ns_.pop_back();
    }

    wheelbase_ = sdf->Get<double>("wheelbase", 0.382).first;
    max_steering_angle_ = sdf->Get<double>("max_steering_angle", 1.08).first;
    max_wheel_speed_ = sdf->Get<double>("max_wheel_speed", 1.52).first;
    track_width_ = sdf->Get<double>("track_width", 0.385).first;
    wheel_radius_ = sdf->Get<double>("wheel_radius", 0.083).first;
    turn_in_place_angle_ = sdf->Get<double>(
      "turn_in_place_angle", std::atan(2.0 * wheelbase_ / track_width_)).first;
    ackermann_deceleration_ = sdf->Get<double>("ackermann_deceleration", 5.0).first;
    turn_in_place_deceleration_ = sdf->Get<double>("turn_in_place_deceleration", 8.0).first;
    input_timeout_ = sdf->Get<double>("input_timeout", 0.5).first;
    cmd_vel_acceleration_ = sdf->Get<double>("cmd_vel_acceleration", 2.0).first;
    cmd_vel_jerk_ = sdf->Get<double>("cmd_vel_jerk", 0.0).first;
    cmd_vel_steering_angle_velocity_ =
      sdf->Get<double>("cmd_vel_steering_angle_velocity", 4.0).first;

    const double turn_in_place_radius =
      std::sqrt(std::pow(track_width_ / 2.0, 2.0) + std::pow(wheelbase_, 2.0));
    max_turn_in_place_angular_velocity_ = max_wheel_speed_ / turn_in_place_radius;

    left_steering_joint_ = sdf->Get<std::string>("left_steering_joint", "front_left_servo_joint").first;
    right_steering_joint_ = sdf->Get<std::string>("right_steering_joint", "front_right_servo_joint").first;
    left_steering_wheel_joint_ = sdf->Get<std::string>("left_steering_wheel_joint", "rear_left_wheel_joint").first;
    right_steering_wheel_joint_ = sdf->Get<std::string>("right_steering_wheel_joint", "rear_right_wheel_joint").first;
    left_drive_wheel_joint_ = sdf->Get<std::string>("left_drive_wheel_joint", "front_left_wheel_joint").first;
    right_drive_wheel_joint_ = sdf->Get<std::string>("right_drive_wheel_joint", "front_right_wheel_joint").first;

    this->ros_node_ = std::make_shared<rclcpp::Node>("raph_gz_steering_system", "/" + robot_ns_);

    this->cmd_ackermann_sub_ = this->ros_node_->create_subscription<ackermann_msgs::msg::AckermannDrive>(
      "controller/cmd_ackermann",
      rclcpp::QoS(1),
      [this](const ackermann_msgs::msg::AckermannDrive::SharedPtr msg) {
        if (current_steering_mode_ != raph_interfaces::msg::SteeringMode::ACKERMANN) {
          return;
        }
        this->SetAckermannTarget({
          msg->steering_angle,
          msg->steering_angle_velocity,
          msg->speed,
          msg->acceleration,
          msg->jerk});
      }
    );

    this->cmd_turn_in_place_sub_ =
      this->ros_node_->create_subscription<raph_interfaces::msg::TurnInPlaceDrive>(
      "controller/cmd_turn_in_place",
      rclcpp::QoS(1),
      [this](const raph_interfaces::msg::TurnInPlaceDrive::SharedPtr msg) {
        if (current_steering_mode_ != raph_interfaces::msg::SteeringMode::TURN_IN_PLACE) {
          return;
        }
        this->SetTurnInPlaceTarget({msg->angular_velocity, msg->acceleration});
      }
    );

    this->steering_mode_service_ = this->ros_node_->create_service<raph_interfaces::srv::SetSteeringMode>(
      "controller/set_steering_mode",
      [this](const std::shared_ptr<raph_interfaces::srv::SetSteeringMode::Request> request,
              std::shared_ptr<raph_interfaces::srv::SetSteeringMode::Response> response) {
        this->SteeringModeCallback(request, response);
      }
    );

    std::string left_servo_topic = sdf->Get<std::string>("left_steering_joint_topic", "/model/robot/joint/front_left_servo_joint/cmd_pos").first;
    std::string right_servo_topic = sdf->Get<std::string>("right_steering_joint_topic", "/model/robot/joint/front_right_servo_joint/cmd_pos").first;
    std::string left_steering_wheel_topic = sdf->Get<std::string>("left_steering_wheel_topic", "/model/robot/joint/rear_left_wheel_joint/cmd_vel").first;
    std::string right_steering_wheel_topic = sdf->Get<std::string>("right_steering_wheel_topic", "/model/robot/joint/rear_right_wheel_joint/cmd_vel").first;
    std::string left_drive_wheel_topic = sdf->Get<std::string>("left_drive_wheel_topic", "/model/robot/joint/front_left_wheel_joint/cmd_vel").first;
    std::string right_drive_wheel_topic = sdf->Get<std::string>("right_drive_wheel_topic", "/model/robot/joint/front_right_wheel_joint/cmd_vel").first;

    left_steering_joint_pub_ = gz_node_.Advertise<gz::msgs::Double>(left_servo_topic);
    right_steering_joint_pub_ = gz_node_.Advertise<gz::msgs::Double>(right_servo_topic);
    left_steering_wheel_pub_ = gz_node_.Advertise<gz::msgs::Double>(left_steering_wheel_topic);
    right_steering_wheel_pub_ = gz_node_.Advertise<gz::msgs::Double>(right_steering_wheel_topic);
    left_drive_wheel_pub_ = gz_node_.Advertise<gz::msgs::Double>(left_drive_wheel_topic);
    right_drive_wheel_pub_ = gz_node_.Advertise<gz::msgs::Double>(right_drive_wheel_topic);

    this->cmd_vel_sub_ = this->ros_node_->create_subscription<geometry_msgs::msg::Twist>(
      "controller/cmd_vel",
      rclcpp::QoS(1),
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        if (current_steering_mode_ == raph_interfaces::msg::SteeringMode::ACKERMANN) {
          this->SetAckermannTarget({
            GetSteeringAngleFromTwist(*msg),
            cmd_vel_steering_angle_velocity_,
            msg->linear.x,
            cmd_vel_acceleration_,
            cmd_vel_jerk_});
        } else if (current_steering_mode_ == raph_interfaces::msg::SteeringMode::TURN_IN_PLACE) {
          this->SetTurnInPlaceTarget({msg->angular.z, cmd_vel_acceleration_});
        }
      }
    );

    configured_ = true;
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info,
    gz::sim::EntityComponentManager & ecm) override
  {
    if (!configured_) {
      return;
    }

    rclcpp::spin_some(this->ros_node_);

    const double delta_time = std::chrono::duration<double>(info.dt).count();
    if (delta_time > 0.0) {
      this->UpdateTargets(delta_time, ecm);
    }
  }

private:
  void SetAckermannTarget(AckermannTarget target)
  {
    target.acceleration = std::max(0.0, target.acceleration);
    target.jerk = std::max(0.0, target.jerk);
    target.steering_angle_velocity = std::max(0.0, target.steering_angle_velocity);

    idle_mode_ = false;
    ackermann_target_ = target;
    last_set_target_stamp_ = std::chrono::steady_clock::now();
  }

  void SetTurnInPlaceTarget(TurnInPlaceTarget target)
  {
    target.acceleration = std::max(0.0, target.acceleration);

    idle_mode_ = false;
    turn_in_place_target_ = target;
    last_set_target_stamp_ = std::chrono::steady_clock::now();
  }

  void ResetMotionState()
  {
    ackermann_target_.reset();
    turn_in_place_target_.reset();
    last_set_target_stamp_.reset();
    current_linear_speed_ = 0.0;
    current_linear_acceleration_ = 0.0;
    current_turn_in_place_velocity_ = 0.0;
    current_steering_angle_ = 0.0;
    idle_mode_ = false;
  }

  void UpdateTargets(double delta_time, const gz::sim::EntityComponentManager & ecm)
  {
    if (!last_set_target_stamp_) {
      return;
    }

    const std::chrono::duration<double> target_age =
      std::chrono::steady_clock::now() - *last_set_target_stamp_;
    if (!idle_mode_ && input_timeout_ != 0.0 && target_age.count() > input_timeout_) {
      ackermann_target_ = AckermannTarget{0.0, 3.0, 0.0, 3.0, 0.0};
      turn_in_place_target_ = TurnInPlaceTarget{0.0, 3.0};
      idle_mode_ = true;
    }

    if (current_steering_mode_ == raph_interfaces::msg::SteeringMode::ACKERMANN) {
      this->UpdateTargetsAckermann(delta_time);
    } else if (current_steering_mode_ == raph_interfaces::msg::SteeringMode::TURN_IN_PLACE) {
      this->UpdateTargetsTurnInPlace(delta_time, ecm);
    }
  }

  bool SteeringServosAtAngle(
    const gz::sim::EntityComponentManager & ecm,
    double angle) const
  {
    const gz::sim::Entity left_joint = model_.JointByName(ecm, left_steering_joint_);
    const gz::sim::Entity right_joint = model_.JointByName(ecm, right_steering_joint_);
    if (left_joint == gz::sim::kNullEntity || right_joint == gz::sim::kNullEntity) {
      RCLCPP_ERROR_ONCE(
        this->ros_node_->get_logger(),
        "Unable to find steering joints '%s' and '%s'; turn-in-place drive is disabled.",
        left_steering_joint_.c_str(), right_steering_joint_.c_str());
      return false;
    }

    const auto * left_position =
      ecm.Component<gz::sim::components::JointPosition>(left_joint);
    const auto * right_position =
      ecm.Component<gz::sim::components::JointPosition>(right_joint);
    if (!left_position || !right_position ||
      left_position->Data().empty() || right_position->Data().empty())
    {
      return false;
    }

    return std::abs(left_position->Data()[0] + angle) < kSteeringAngleTolerance &&
           std::abs(right_position->Data()[0] - angle) < kSteeringAngleTolerance;
  }

  void UpdateTargetsTurnInPlace(
    double delta_time,
    const gz::sim::EntityComponentManager & ecm)
  {
    if (!turn_in_place_target_) {
      return;
    }

    if (!this->SteeringServosAtAngle(ecm, turn_in_place_angle_)) {
      this->TurnInPlace(0.0);
      return;
    }

    if ((current_turn_in_place_velocity_ > 0.0 &&
      turn_in_place_target_->angular_velocity < current_turn_in_place_velocity_) ||
      (current_turn_in_place_velocity_ < 0.0 &&
      turn_in_place_target_->angular_velocity > current_turn_in_place_velocity_))
    {
      current_turn_in_place_velocity_ = Step(
        current_turn_in_place_velocity_,
        turn_in_place_deceleration_ * delta_time,
        turn_in_place_target_->angular_velocity);
    } else {
      current_turn_in_place_velocity_ = Step(
        current_turn_in_place_velocity_,
        turn_in_place_target_->acceleration * delta_time,
        turn_in_place_target_->angular_velocity);
    }

    current_turn_in_place_velocity_ = std::clamp(
      current_turn_in_place_velocity_,
      -max_turn_in_place_angular_velocity_,
      max_turn_in_place_angular_velocity_);
    this->TurnInPlace(current_turn_in_place_velocity_);
  }

  void UpdateTargetsAckermann(double delta_time)
  {
    if (!ackermann_target_) {
      return;
    }

    bool accelerating = true;
    if ((current_linear_speed_ > 0.0 &&
      ackermann_target_->speed < current_linear_speed_) ||
      (current_linear_speed_ < 0.0 &&
      ackermann_target_->speed > current_linear_speed_))
    {
      accelerating = false;
    }
    const double remaining = ackermann_target_->speed - current_linear_speed_;

    if (ackermann_target_->jerk > 0.0) {
      if ((remaining > 0.0 && current_linear_acceleration_ < 0.0) ||
        (remaining < 0.0 && current_linear_acceleration_ > 0.0))
      {
        current_linear_acceleration_ = 0.0;
      }

      const double ramp_down_distance =
        (current_linear_acceleration_ * current_linear_acceleration_) /
        (2.0 * ackermann_target_->jerk);

      double desired_acceleration = 0.0;
      if (std::abs(remaining) > ramp_down_distance) {
        if (accelerating) {
          desired_acceleration = std::copysign(ackermann_target_->acceleration, remaining);
        } else {
          const double ramp_accel_distance =
            std::abs(
            (current_linear_acceleration_ * current_linear_acceleration_) -
            (ackermann_target_->acceleration * ackermann_target_->acceleration)) /
            (2.0 * ackermann_target_->jerk);
          if (std::abs(current_linear_speed_) < ramp_accel_distance) {
            desired_acceleration = std::copysign(ackermann_target_->acceleration, remaining);
          } else {
            desired_acceleration = std::copysign(ackermann_deceleration_, remaining);
          }
        }
      }

      current_linear_acceleration_ = Step(
        current_linear_acceleration_,
        ackermann_target_->jerk * delta_time,
        desired_acceleration);
    } else {
      current_linear_acceleration_ = accelerating ?
        std::copysign(ackermann_target_->acceleration, remaining) :
        std::copysign(ackermann_deceleration_, remaining);
    }

    current_linear_speed_ = Step(
      current_linear_speed_,
      std::abs(current_linear_acceleration_) * delta_time,
      ackermann_target_->speed);
    current_steering_angle_ = Step(
      current_steering_angle_,
      ackermann_target_->steering_angle_velocity * delta_time,
      ackermann_target_->steering_angle);

    this->Drive(current_linear_speed_, current_steering_angle_);
  }

  void SteeringModeCallback(
    const std::shared_ptr<raph_interfaces::srv::SetSteeringMode::Request> request,
    std::shared_ptr<raph_interfaces::srv::SetSteeringMode::Response> response)
  {
    uint8_t requested_mode = request->steering_mode.data;
    
    if (requested_mode != raph_interfaces::msg::SteeringMode::ACKERMANN && 
        requested_mode != raph_interfaces::msg::SteeringMode::TURN_IN_PLACE) {
      response->success = false;
      response->status_message = "Invalid steering mode. Use 0 for Ackermann or 1 for Turn-in-place.";
      return;
    }

    if (current_steering_mode_ == requested_mode) {
      response->success = true;
      response->status_message = std::string("Steering mode already set to ") + 
        (requested_mode == raph_interfaces::msg::SteeringMode::ACKERMANN ? "Ackermann" : "Turn-in-place");
      return;
    }

    current_steering_mode_ = requested_mode;
    ResetMotionState();
    StopMovement();
    SetServoPositions(requested_mode);

    rclcpp::sleep_for(std::chrono::milliseconds(500));

    response->success = true;
    response->status_message = "Steering mode change initiated.";
  }

  void StopMovement()
  {
    gz::msgs::Double zero_velocity_msg;
    zero_velocity_msg.set_data(0.0);

    if (left_steering_wheel_pub_ && right_steering_wheel_pub_ && left_drive_wheel_pub_ && right_drive_wheel_pub_) {
      left_steering_wheel_pub_.Publish(zero_velocity_msg);
      right_steering_wheel_pub_.Publish(zero_velocity_msg);
      left_drive_wheel_pub_.Publish(zero_velocity_msg);
      right_drive_wheel_pub_.Publish(zero_velocity_msg);
    }
  }

  void SetServoPositions(uint8_t mode)
  {

    gz::msgs::Double left_position_msg;
    gz::msgs::Double right_position_msg;

    if (mode == raph_interfaces::msg::SteeringMode::ACKERMANN) {
      left_position_msg.set_data(0.0);
      right_position_msg.set_data(0.0);
    } else if (mode == raph_interfaces::msg::SteeringMode::TURN_IN_PLACE) {
      left_position_msg.set_data(-turn_in_place_angle_);
      right_position_msg.set_data(turn_in_place_angle_);
    }

    if (left_steering_joint_pub_ && right_steering_joint_pub_) {
      left_steering_joint_pub_.Publish(left_position_msg);
      right_steering_joint_pub_.Publish(right_position_msg);
    }
  }

  void TurnInPlace(double angular_velocity)
  {
    if (!left_steering_wheel_pub_ || !right_steering_wheel_pub_ || !left_drive_wheel_pub_ || !right_drive_wheel_pub_) {
      return;
    }
    angular_velocity = std::clamp(
      angular_velocity,
      -max_turn_in_place_angular_velocity_,
      max_turn_in_place_angular_velocity_);
    const double radius_f = track_width_ / 2.0;
    const double radius_r = std::sqrt(std::pow(track_width_ / 2.0, 2.0) + std::pow(wheelbase_, 2.0));

    const double rear_angular_velocity = radius_r / wheel_radius_ * angular_velocity;
    const double front_angular_velocity = rear_angular_velocity * radius_f / radius_r;

    gz::msgs::Double msg;

    msg.set_data(rear_angular_velocity);
    left_steering_wheel_pub_.Publish(msg);

    msg.set_data(-rear_angular_velocity);
    right_steering_wheel_pub_.Publish(msg);

    msg.set_data(front_angular_velocity);
    left_drive_wheel_pub_.Publish(msg);

    msg.set_data(-front_angular_velocity);
    right_drive_wheel_pub_.Publish(msg);

    msg.set_data(-turn_in_place_angle_);
    left_steering_joint_pub_.Publish(msg);

    msg.set_data(turn_in_place_angle_);
    right_steering_joint_pub_.Publish(msg);
  }

  void Drive(double speed, double steering_angle)
  {
    steering_angle = std::clamp(steering_angle, -max_steering_angle_, max_steering_angle_);

    double speed_rl = 0.0;
    double speed_rr = 0.0;
    double speed_fl = 0.0;
    double speed_fr = 0.0;
    double angle_l = 0.0;
    double angle_r = 0.0;

    if (steering_angle == 0.0) {
      speed_rl = speed_rr = speed_fl = speed_fr =
          std::clamp(speed, -max_wheel_speed_, max_wheel_speed_);
    } else {
      const double radius = wheelbase_ / std::tan(steering_angle);

      const double radius_fl = radius - track_width_ / 2.0;
      const double radius_fr = radius + track_width_ / 2.0;
      const double radius_rl =
          std::sqrt(std::pow(radius_fl, 2.0) + std::pow(wheelbase_, 2.0)) *
          (radius_fl < 0.0 ? -1.0 : 1.0);
      const double radius_rr =
          std::sqrt(std::pow(radius_fr, 2.0) + std::pow(wheelbase_, 2.0)) *
          (radius_fr < 0.0 ? -1.0 : 1.0);

      if (radius_fl == 0.0) {
        angle_l = M_PI / 2.0;
      } else {
        angle_l = std::atan(wheelbase_ / radius_fl);
      }

      if (radius_fr == 0.0) {
        angle_r = M_PI / 2.0;
      } else {
        angle_r = std::atan(wheelbase_ / radius_fr);
      }

      if (std::abs(radius_rl) >= std::abs(radius_rr)) {
        speed_rl = std::clamp(speed * (radius_rl / radius), -max_wheel_speed_, max_wheel_speed_);
        speed_rr = speed_rl * (radius_rr / radius_rl);
        speed_fl = speed_rl * (radius_fl / radius_rl);
        speed_fr = speed_rl * (radius_fr / radius_rl);
      } else {
        speed_rr = std::clamp(speed * (radius_rr / radius), -max_wheel_speed_, max_wheel_speed_);
        speed_rl = speed_rr * (radius_rl / radius_rr);
        speed_fr = speed_rr * (radius_fr / radius_rr);
        speed_fl = speed_rr * (radius_fl / radius_rr);
      }
    }

    gz::msgs::Double msg;

    msg.set_data(speed_rl / wheel_radius_);
    left_steering_wheel_pub_.Publish(msg);

    msg.set_data(speed_rr / wheel_radius_);
    right_steering_wheel_pub_.Publish(msg);

    msg.set_data(speed_fl / wheel_radius_);
    left_drive_wheel_pub_.Publish(msg);

    msg.set_data(speed_fr / wheel_radius_);
    right_drive_wheel_pub_.Publish(msg);

    msg.set_data(angle_l);
    left_steering_joint_pub_.Publish(msg);

    msg.set_data(angle_r);
    right_steering_joint_pub_.Publish(msg);
  }

  double GetSteeringAngleFromTwist(geometry_msgs::msg::Twist msg)
  {
    double linear_velocity_x = msg.linear.x;
    double angular_velocity_z = msg.angular.z;

    if (linear_velocity_x == 0.0 || angular_velocity_z == 0.0) {
     return 0;
    }

    linear_velocity_x = std::abs(linear_velocity_x);

    return std::atan(wheelbase_ * angular_velocity_z / linear_velocity_x);
  }
};

}  // namespace raph_gz_plugins

GZ_ADD_PLUGIN(
  raph_gz_plugins::RaphSteeringSystem,
  gz::sim::System,
  raph_gz_plugins::RaphSteeringSystem::ISystemConfigure,
  raph_gz_plugins::RaphSteeringSystem::ISystemPreUpdate)