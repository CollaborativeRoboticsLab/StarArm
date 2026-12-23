#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "geometry_msgs/msg/pose.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "stararm_msgs/msg/gripper_command.hpp"
#include "stararm_msgs/msg/set_angle.hpp"

using moveit::planning_interface::MoveGroupInterface;
using namespace std::chrono_literals;

class StararmTools : public rclcpp::Node
{
public:
  StararmTools() : Node("stararm_tools")
  {
    rcl_interfaces::msg::ParameterDescriptor motion_descriptor;
    motion_descriptor.read_only = true;
    motion_descriptor.description = "Enable pose and gripper commands at startup";
    enable_motion_ = declare_parameter<bool>("enable_motion", false, motion_descriptor);
    rcl_interfaces::msg::ParameterDescriptor feature_descriptor;
    feature_descriptor.read_only = true;
    enable_pose_monitoring_ = declare_parameter<bool>("enable_pose_monitoring", true, feature_descriptor);
    const bool enable_gripper_monitoring =
      declare_parameter<bool>("enable_gripper_monitoring", true, feature_descriptor);
    enable_pose_commands_ =
      declare_parameter<bool>("enable_pose_commands", true, feature_descriptor) && enable_motion_;
    const bool enable_gripper_commands =
      declare_parameter<bool>("enable_gripper_commands", true, feature_descriptor) && enable_motion_;
    declare_parameter<bool>("log_pose", false);

    if (enable_pose_monitoring_) {
      pose_pub_ = create_publisher<geometry_msgs::msg::Pose>("real_position_orientation", 10);
    }
    if (enable_gripper_monitoring) {
      gripper_pub_ = create_publisher<stararm_msgs::msg::GripperCommand>("real_gripper_command", 10);
      joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", 10,
        std::bind(&StararmTools::joint_callback, this, std::placeholders::_1));
    }
    if (enable_pose_commands_) {
      pose_sub_ = create_subscription<geometry_msgs::msg::Pose>(
        "position_orientation_topic", 10,
        std::bind(&StararmTools::pose_callback, this, std::placeholders::_1));
    }
    if (enable_gripper_commands) {
      set_angle_pub_ = create_publisher<stararm_msgs::msg::SetAngle>("set_angle_topic", 10);
      gripper_sub_ = create_subscription<stararm_msgs::msg::GripperCommand>(
        "gripper_command_topic", 10,
        std::bind(&StararmTools::gripper_callback, this, std::placeholders::_1));
    }
    if (enable_pose_commands_ || enable_gripper_commands) {
      RCLCPP_WARN(get_logger(), "Motion commands enabled; incoming targets can move the robot");
    } else {
      RCLCPP_INFO(get_logger(), "Motion commands are disabled");
    }

    if (enable_pose_monitoring_ || enable_pose_commands_) {
      monitor_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      init_timer_ = create_wall_timer(1ms, std::bind(&StararmTools::initialize_moveit, this));
    }
  }

  ~StararmTools() override
  {
    stop();
  }

  void stop()
  {
    stop_ = true;
    target_cv_.notify_all();
    if (motion_thread_.joinable()) {
      motion_thread_.join();
    }
    motion_move_group_.reset();
    monitor_move_group_.reset();
  }

private:
  void initialize_moveit()
  {
    init_timer_->cancel();
    try {
      const MoveGroupInterface::Options options(
        "arm", MoveGroupInterface::ROBOT_DESCRIPTION, get_namespace());
      if (enable_pose_monitoring_) {
        monitor_move_group_ = std::make_shared<MoveGroupInterface>(shared_from_this(), options);
        pose_timer_ = create_wall_timer(
          100ms, std::bind(&StararmTools::publish_pose, this), monitor_group_);
      }
      if (enable_pose_commands_) {
        motion_move_group_ = std::make_shared<MoveGroupInterface>(shared_from_this(), options);
        motion_move_group_->setMaxVelocityScalingFactor(1.0);
        motion_move_group_->setMaxAccelerationScalingFactor(0.5);
        motion_move_group_->setNumPlanningAttempts(10);
        motion_move_group_->allowReplanning(true);
        motion_thread_ = std::thread(&StararmTools::motion_loop, this);
      }
    } catch (const std::exception & error) {
      RCLCPP_FATAL(get_logger(), "Failed to initialize MoveIt: %s", error.what());
      rclcpp::shutdown();
    }
  }

  void joint_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    auto it = std::find(msg->name.begin(), msg->name.end(), "joint7_left");
    if (it == msg->name.end()) {
      return;
    }
    const auto index = static_cast<std::size_t>(std::distance(msg->name.begin(), it));
    if (index >= msg->position.size()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Missing gripper joint position");
      return;
    }
    const double degrees = ((msg->position[index] / 0.032) * 100) + 100;
    stararm_msgs::msg::GripperCommand gripper;
    gripper.command = degrees >= 80 ? "open" : "close";
    gripper_pub_->publish(gripper);
  }

  void publish_pose()
  {
    try {
      if (!monitor_move_group_->getCurrentState(1.0)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Current joint state unavailable; not publishing a pose");
        return;
      }
      const auto pose = monitor_move_group_->getCurrentPose().pose;
      pose_pub_->publish(pose);
      if (get_parameter("log_pose").as_bool()) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
          "position = x:%.3f,y:%.3f,z:%.3f / orientation = x:%.3f,y:%.3f,z:%.3f,w:%.3f",
          pose.position.x, pose.position.y, pose.position.z, pose.orientation.x,
          pose.orientation.y, pose.orientation.z, pose.orientation.w);
      }
    } catch (const std::exception & error) {
      RCLCPP_WARN(get_logger(), "Failed to get pose: %s", error.what());
    }
  }

  void pose_callback(const geometry_msgs::msg::Pose::SharedPtr msg)
  {
    {
      std::lock_guard<std::mutex> lock(target_mutex_);
      target_ = *msg;
      has_target_ = true;
    }
    target_cv_.notify_one();
  }

  void gripper_callback(const stararm_msgs::msg::GripperCommand::SharedPtr msg)
  {
    if (msg->command != "open" && msg->command != "close") {
      RCLCPP_WARN(get_logger(), "Ignoring invalid gripper command: %s", msg->command.c_str());
      return;
    }
    if (msg->command == last_gripper_state_) {
      return;
    }
    stararm_msgs::msg::SetAngle command;
    command.servo_id = {6};
    command.time = {1000};
    command.target_angle = {msg->command == "open" ? 90.0 : 0.0};
    set_angle_pub_->publish(command);
    last_gripper_state_ = msg->command;
    RCLCPP_INFO(get_logger(), "Gripper command: %s", msg->command.c_str());
  }

  void motion_loop()
  {
    while (rclcpp::ok() && !stop_) {
      geometry_msgs::msg::Pose goal;
      {
        std::unique_lock<std::mutex> lock(target_mutex_);
        target_cv_.wait(lock, [this] {return stop_ || has_target_;});
        if (stop_) {
          break;
        }
        goal = target_;
        has_target_ = false;
      }
      const auto & q = goal.orientation;
      const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
      if (std::abs(norm - 1.0) > 1e-3 && norm > 1e-6) {
        goal.orientation.x /= norm;
        goal.orientation.y /= norm;
        goal.orientation.z /= norm;
        goal.orientation.w /= norm;
      } else if (norm <= 1e-6) {
        goal.orientation.w = 1.0;
      }
      motion_move_group_->setStartStateToCurrentState();
      motion_move_group_->setPoseTarget(goal);
      motion_move_group_->setGoalPositionTolerance(0.001);
      motion_move_group_->setGoalOrientationTolerance(0.01);
      motion_move_group_->setPlanningTime(5.0);
      const auto result = motion_move_group_->move();
      if (result == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(get_logger(), "Move executed successfully to target pose");
      } else {
        RCLCPP_WARN(get_logger(), "Move failed with error code: %d", result.val);
      }
    }
  }

  bool enable_motion_ = false;
  bool enable_pose_monitoring_ = true;
  bool enable_pose_commands_ = false;
  std::atomic<bool> stop_{false};
  std::mutex target_mutex_;
  std::condition_variable target_cv_;
  geometry_msgs::msg::Pose target_;
  bool has_target_ = false;
  std::string last_gripper_state_;
  std::thread motion_thread_;
  std::shared_ptr<MoveGroupInterface> monitor_move_group_;
  std::shared_ptr<MoveGroupInterface> motion_move_group_;
  rclcpp::CallbackGroup::SharedPtr monitor_group_;
  rclcpp::TimerBase::SharedPtr init_timer_;
  rclcpp::TimerBase::SharedPtr pose_timer_;
  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pose_pub_;
  rclcpp::Publisher<stararm_msgs::msg::GripperCommand>::SharedPtr gripper_pub_;
  rclcpp::Publisher<stararm_msgs::msg::SetAngle>::SharedPtr set_angle_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr pose_sub_;
  rclcpp::Subscription<stararm_msgs::msg::GripperCommand>::SharedPtr gripper_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<StararmTools>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  node->stop();
  rclcpp::shutdown();
  return 0;
}
