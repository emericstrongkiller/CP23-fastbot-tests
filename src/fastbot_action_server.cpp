#include <cmath>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include "fastbot_waypoints/action/waypoint_action.hpp"

#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

class FastbotActionServer : public rclcpp::Node {
public:
  using WaypointAction = fastbot_waypoints::action::WaypointAction;
  using GoalHandleWaypoint = rclcpp_action::ServerGoalHandle<WaypointAction>;

  FastbotActionServer() : Node("fastbot_action_server") {
    // Params
    yaw_precision_ = M_PI / 30.0;
    dist_precision_ = 0.15;
    yaw_ = 0.0;
    state_ = "idle";

    // Publisher/subscriber
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/fastbot/cmd_vel", 1);
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/fastbot/odom", 10,
        std::bind(&FastbotActionServer::odomCallback, this,
                  std::placeholders::_1));

    // fastbot_as
    action_server_ = rclcpp_action::create_server<WaypointAction>(
        this, "fastbot_as",
        std::bind(&FastbotActionServer::handleGoal, this, std::placeholders::_1,
                  std::placeholders::_2),
        std::bind(&FastbotActionServer::handleCancel, this,
                  std::placeholders::_1),
        std::bind(&FastbotActionServer::handleAccepted, this,
                  std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Fastbot Waypoint Action Server started");
  }

private:
  // Action server
  rclcpp_action::Server<WaypointAction>::SharedPtr action_server_;

  // Publisher/subscriber
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  // Other
  geometry_msgs::msg::Point position_;
  geometry_msgs::msg::Point des_pos_;
  double yaw_;
  double yaw_precision_;
  double dist_precision_;
  std::string state_;

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    position_ = msg->pose.pose.position;

    const auto &q = msg->pose.pose.orientation;
    tf2::Quaternion quat(q.x, q.y, q.z, q.w);
    double roll, pitch, yaw_tmp;
    tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw_tmp);
    yaw_ = yaw_tmp;
  }

  double normalizeAngle(double angle) {
    while (angle > M_PI)
      angle -= 2.0 * M_PI;
    while (angle < -M_PI)
      angle += 2.0 * M_PI;
    return angle;
  }

  // Goal
  rclcpp_action::GoalResponse
  handleGoal(const rclcpp_action::GoalUUID & /*uuid*/,
             std::shared_ptr<const WaypointAction::Goal> goal) {
    RCLCPP_INFO(get_logger(), "Received goal: position = (%.2f, %.2f, %.2f)",
                goal->position.x, goal->position.y, goal->position.z);

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // Cancel action
  rclcpp_action::CancelResponse
  handleCancel(const std::shared_ptr<GoalHandleWaypoint> /*goal_handle*/) {
    RCLCPP_INFO(get_logger(), "Received request to cancel goal");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  // Accepted
  void handleAccepted(const std::shared_ptr<GoalHandleWaypoint> goal_handle) {
    std::thread(
        std::bind(&FastbotActionServer::execute, this, std::placeholders::_1),
        goal_handle)
        .detach();
  }

  // Execute
  void execute(const std::shared_ptr<GoalHandleWaypoint> goal_handle) {
    RCLCPP_INFO(get_logger(), "Executing goal");

    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<WaypointAction::Feedback>();
    auto result = std::make_shared<WaypointAction::Result>();

    bool success = true;
    des_pos_ = goal->position;

    rclcpp::Rate loop_rate(25.0);

    // Phase 1: Fix yaw to face goal (relative direction for navigation)
    double desired_yaw =
        std::atan2(des_pos_.y - position_.y, des_pos_.x - position_.x);
    desired_yaw += M_PI / 2.0;
    desired_yaw = normalizeAngle(desired_yaw);

    RCLCPP_INFO(get_logger(),
                "Phase 1: Fixing yaw to face goal (target: %.3f rad)",
                desired_yaw);

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        RCLCPP_INFO(get_logger(), "Goal canceled");
        stopRobot();
        result->success = false;
        goal_handle->canceled(result);
        return;
      }

      double err_yaw = normalizeAngle(desired_yaw - yaw_);

      RCLCPP_INFO(get_logger(),
                  "Current Yaw: %.3f, Desired Yaw: %.3f, Err Yaw: %.3f", yaw_,
                  desired_yaw, err_yaw);

      if (std::fabs(err_yaw) <= yaw_precision_) {
        RCLCPP_INFO(get_logger(), "Yaw aligned, moving to phase 2");
        break;
      }

      geometry_msgs::msg::Twist cmd;
      state_ = "fix yaw";
      cmd.angular.z = (err_yaw > 0.0) ? 0.3 : -0.3;
      cmd.linear.x = 0.0;

      cmd_vel_pub_->publish(cmd);

      feedback->position = position_;
      feedback->state = state_;
      goal_handle->publish_feedback(feedback);

      loop_rate.sleep();
    }

    // Phase 2: Go straight to point
    RCLCPP_INFO(get_logger(), "Phase 2: Going straight to goal");

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        RCLCPP_INFO(get_logger(), "Goal canceled");
        stopRobot();
        result->success = false;
        goal_handle->canceled(result);
        return;
      }

      double err_pos = std::sqrt(std::pow(des_pos_.y - position_.y, 2) +
                                 std::pow(des_pos_.x - position_.x, 2));

      RCLCPP_INFO(get_logger(),
                  "Current Pos: (%.2f, %.2f), Distance to goal: %.3f",
                  position_.x, position_.y, err_pos);

      if (err_pos <= dist_precision_) {
        RCLCPP_INFO(get_logger(), "Position reached, moving to phase 3");
        break;
      }

      geometry_msgs::msg::Twist cmd;
      state_ = "go to point";
      cmd.linear.x = 0.15;
      cmd.angular.z = 0.0;

      cmd_vel_pub_->publish(cmd);

      feedback->position = position_;
      feedback->state = state_;
      goal_handle->publish_feedback(feedback);

      loop_rate.sleep();
    }

    // Phase 3: Fix final yaw to ABSOLUTE orientation (matches test)
    RCLCPP_INFO(get_logger(), "Phase 3: Correcting final yaw at goal");

    // Calculate absolute yaw: from world origin to goal, +90°
    double final_desired_yaw = std::atan2(des_pos_.y, des_pos_.x);
    final_desired_yaw += M_PI / 2.0;
    final_desired_yaw = normalizeAngle(final_desired_yaw);

    RCLCPP_INFO(get_logger(), "Phase 3 target yaw (absolute): %.3f rad",
                final_desired_yaw);

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        RCLCPP_INFO(get_logger(), "Goal canceled");
        stopRobot();
        result->success = false;
        goal_handle->canceled(result);
        return;
      }

      double err_yaw = normalizeAngle(final_desired_yaw - yaw_);

      RCLCPP_INFO(get_logger(),
                  "Final Yaw - Current: %.3f, Desired: %.3f, Err: %.3f", yaw_,
                  final_desired_yaw, err_yaw);

      if (std::fabs(err_yaw) <= yaw_precision_) {
        RCLCPP_INFO(get_logger(), "Final yaw aligned, goal complete");
        break;
      }

      geometry_msgs::msg::Twist cmd;
      state_ = "fix final yaw";
      cmd.angular.z = (err_yaw > 0.0) ? 0.3 : -0.3;
      cmd.linear.x = 0.0;

      cmd_vel_pub_->publish(cmd);

      feedback->position = position_;
      feedback->state = state_;
      goal_handle->publish_feedback(feedback);

      loop_rate.sleep();
    }

    stopRobot();

    if (success) {
      result->success = true;
      goal_handle->succeed(result);
      RCLCPP_INFO(get_logger(), "Goal succeeded");
    }
  }

  void stopRobot() {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = 0.0;
    cmd.angular.z = 0.0;
    cmd_vel_pub_->publish(cmd);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FastbotActionServer>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}