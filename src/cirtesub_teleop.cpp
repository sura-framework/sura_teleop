#include <algorithm>
#include <array>
#include <stdexcept>
#include "controller_manager_msgs/srv/configure_controller.hpp"
#include "task_priority_kinematic_control/srv/set_task_enabled.hpp"
#include "task_priority_kinematic_control/msg/task_state.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rcl_interfaces/msg/parameter_type.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/wrench.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"

class CirtesubTeleop : public rclcpp::Node
{
public:
  explicit CirtesubTeleop(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("cirtesub_teleop", options)
  {
    declare_parameter<double>("rate", 20.0);
    declare_parameter<std::string>("joy_topic", "/joy");
    declare_parameter<std::string>(
      "controller_switch_service", "/cirtesub/controller/controller_manager/switch_controller");
    declare_parameter<std::string>(
      "controller_list_service", "/cirtesub/controller/controller_manager/list_controllers");
    declare_parameter<std::string>(
      "alpha_controller_switch_service",
      "/cirtesub/alpha/controller/controller_manager/switch_controller");
    declare_parameter<std::string>(
      "alpha_controller_list_service",
      "/cirtesub/alpha/controller/controller_manager/list_controllers");
    declare_parameter<std::string>("task_priority_controller.name", "task_priority_controller");
    declare_parameter<std::string>("task_priority_controller.task_topic_prefix", "/cirtesub/alpha/controller/task_priority/tasks");
    declare_parameter<std::string>("task_priority_controller.set_task_enabled_service", "/set_task_enabled");
    // Task priority service calls may wait while the controller replans the posture.
    declare_parameter<double>("task_priority_controller.service_timeout", 3.0);
    declare_parameter<std::string>("task_priority_controller.world_frame", "world_ned");
    declare_parameter<std::string>("task_priority_controller.command_frame", "cirtesub/base_link");
    declare_parameter<std::string>("task_priority_controller.stabilize_task_id", "stabilize");
    declare_parameter<std::string>("task_priority_controller.joint_states_topic", "/cirtesub/alpha/joint_states");
    declare_parameter<std::string>("task_priority_controller.parameters_service", "");
    declare_parameter<double>("task_priority_controller.joy_timeout", 0.5);
    declare_parameter<double>("task_priority_controller.feedforward_linear_gain", 0.2);
    declare_parameter<double>("task_priority_controller.feedforward_angular_gain", 0.2);
    declare_parameter<std::string>("body_force_controller.name", "body_force");
    declare_parameter<std::string>(
      "body_force_controller.command_topic",
      "/cirtesub/controller/body_force/command");
    declare_parameter<double>("body_force_controller.feedforward_gain_x", 20.0);
    declare_parameter<double>("body_force_controller.feedforward_gain_y", 20.0);
    declare_parameter<double>("body_force_controller.feedforward_gain_z", 90.0);
    declare_parameter<double>("body_force_controller.feedforward_gain_roll", 20.0);
    declare_parameter<double>("body_force_controller.feedforward_gain_pitch", 20.0);
    declare_parameter<double>("body_force_controller.feedforward_gain_yaw", 1.0);
    declare_parameter<std::string>("body_velocity_controller.name", "body_velocity");
    declare_parameter<std::string>(
      "body_velocity_controller.setpoint_topic",
      "/cirtesub/controller/body_velocity/setpoint");
    declare_parameter<std::string>("position_hold_controller.name", "position_hold");
    declare_parameter<std::string>(
      "position_hold_controller.feedforward_topic",
      "/cirtesub/controller/position_hold/feedforward");
    declare_parameter<std::string>("stabilize_controller.name", "stabilize");
    declare_parameter<std::string>(
      "stabilize_controller.feedforward_topic",
      "/cirtesub/controller/stabilize/feedforward");
    declare_parameter<double>("stabilize_controller.feedforward_gain_x", 20.0);
    declare_parameter<double>("stabilize_controller.feedforward_gain_y", 20.0);
    declare_parameter<double>("stabilize_controller.feedforward_gain_z", 90.0);
    declare_parameter<double>("stabilize_controller.feedforward_gain_roll", 20.0);
    declare_parameter<double>("stabilize_controller.feedforward_gain_pitch", 20.0);
    declare_parameter<double>("stabilize_controller.feedforward_gain_yaw", 1.0);
    declare_parameter<std::string>(
      "stabilize_controller.enable_roll_pitch_service",
      "/cirtesub/controller/stabilize/enable_roll_pitch");
    declare_parameter<std::string>(
      "stabilize_controller.disable_roll_pitch_service",
      "/cirtesub/controller/stabilize/disable_roll_pitch");
    declare_parameter<std::string>("depth_hold_controller.name", "depth_hold");
    declare_parameter<std::string>(
      "depth_hold_controller.feedforward_topic",
      "/cirtesub/controller/depth_hold/feedforward");
    declare_parameter<double>("depth_hold_controller.feedforward_gain_x", 20.0);
    declare_parameter<double>("depth_hold_controller.feedforward_gain_y", 20.0);
    declare_parameter<double>("depth_hold_controller.feedforward_gain_z", 90.0);
    declare_parameter<double>("depth_hold_controller.feedforward_gain_roll", 20.0);
    declare_parameter<double>("depth_hold_controller.feedforward_gain_pitch", 20.0);
    declare_parameter<double>("depth_hold_controller.feedforward_gain_yaw", 1.0);
    declare_parameter<std::string>(
      "depth_hold_controller.enable_roll_pitch_service",
      "/cirtesub/controller/depth_hold/enable_roll_pitch");
    declare_parameter<std::string>(
      "depth_hold_controller.disable_roll_pitch_service",
      "/cirtesub/controller/depth_hold/disable_roll_pitch");
    declare_parameter<int>("buttons.a", 0);
    declare_parameter<int>("buttons.b", 1);
    declare_parameter<int>("buttons.x", 2);
    declare_parameter<int>("buttons.lb", 4);
    declare_parameter<int>("buttons.rb", 5);
    declare_parameter<int>("buttons.y", 3);
    declare_parameter<int>("buttons.left_stick", 9);
    declare_parameter<int>("buttons.right_stick", 10);
    declare_parameter<int>("axes.hat_horizontal", 6);
    declare_parameter<int>("axes.hat_vertical", 7);
    declare_parameter<int>("axes.surge", 1);
    declare_parameter<int>("axes.sway", 0);
    declare_parameter<int>("axes.yaw", 3);
    declare_parameter<int>("axes.heave", 4);
    declare_parameter<int>("axes.roll", 3);
    declare_parameter<int>("axes.pitch", 4);
    declare_parameter<int>("axes.lt", 2);
    declare_parameter<int>("axes.rt", 5);
    declare_parameter<int>("axes.alpha_axis_b", 3);
    declare_parameter<int>("axes.alpha_axis_c", 4);
    declare_parameter<int>("axes.alpha_axis_d", 0);
    declare_parameter<int>("axes.alpha_axis_e", 1);
    declare_parameter<double>("scales.surge", 1.0);
    declare_parameter<double>("scales.sway", 1.0);
    declare_parameter<double>("scales.yaw", 1.0);
    declare_parameter<double>("scales.heave", 1.0);
    declare_parameter<double>("scales.roll", 1.0);
    declare_parameter<double>("scales.pitch", 1.0);
    declare_parameter<double>("deadzone", 0.05);

    rate_ = get_parameter("rate").as_double();
    joy_topic_ = get_parameter("joy_topic").as_string();
    controller_switch_service_ = get_parameter("controller_switch_service").as_string();
    controller_list_service_ = get_parameter("controller_list_service").as_string();
    arm_controller_switch_service_ = declare_parameter<std::string>(
      "arm_controller_switch_service", get_parameter("alpha_controller_switch_service").as_string());
    arm_controller_list_service_ = declare_parameter<std::string>(
      "arm_controller_list_service", get_parameter("alpha_controller_list_service").as_string());
    body_force_controller_name_ = get_parameter("body_force_controller.name").as_string();
    body_force_command_topic_ = get_parameter("body_force_controller.command_topic").as_string();
    body_force_feedforward_gain_x_ =
      get_parameter("body_force_controller.feedforward_gain_x").as_double();
    body_force_feedforward_gain_y_ =
      get_parameter("body_force_controller.feedforward_gain_y").as_double();
    body_force_feedforward_gain_z_ =
      get_parameter("body_force_controller.feedforward_gain_z").as_double();
    body_force_feedforward_gain_roll_ =
      get_parameter("body_force_controller.feedforward_gain_roll").as_double();
    body_force_feedforward_gain_pitch_ =
      get_parameter("body_force_controller.feedforward_gain_pitch").as_double();
    body_force_feedforward_gain_yaw_ =
      get_parameter("body_force_controller.feedforward_gain_yaw").as_double();
    body_velocity_controller_name_ = get_parameter("body_velocity_controller.name").as_string();
    body_velocity_setpoint_topic_ =
      get_parameter("body_velocity_controller.setpoint_topic").as_string();
    position_hold_controller_name_ = get_parameter("position_hold_controller.name").as_string();
    position_hold_feedforward_topic_ =
      get_parameter("position_hold_controller.feedforward_topic").as_string();
    stabilize_controller_name_ = get_parameter("stabilize_controller.name").as_string();
    stabilize_feedforward_topic_ =
      get_parameter("stabilize_controller.feedforward_topic").as_string();
    stabilize_feedforward_gain_x_ =
      get_parameter("stabilize_controller.feedforward_gain_x").as_double();
    stabilize_feedforward_gain_y_ =
      get_parameter("stabilize_controller.feedforward_gain_y").as_double();
    stabilize_feedforward_gain_z_ =
      get_parameter("stabilize_controller.feedforward_gain_z").as_double();
    stabilize_feedforward_gain_roll_ =
      get_parameter("stabilize_controller.feedforward_gain_roll").as_double();
    stabilize_feedforward_gain_pitch_ =
      get_parameter("stabilize_controller.feedforward_gain_pitch").as_double();
    stabilize_feedforward_gain_yaw_ =
      get_parameter("stabilize_controller.feedforward_gain_yaw").as_double();
    stabilize_enable_roll_pitch_service_name_ =
      get_parameter("stabilize_controller.enable_roll_pitch_service").as_string();
    stabilize_disable_roll_pitch_service_name_ =
      get_parameter("stabilize_controller.disable_roll_pitch_service").as_string();
    depth_hold_controller_name_ = get_parameter("depth_hold_controller.name").as_string();
    depth_hold_feedforward_topic_ =
      get_parameter("depth_hold_controller.feedforward_topic").as_string();
    depth_hold_feedforward_gain_x_ =
      get_parameter("depth_hold_controller.feedforward_gain_x").as_double();
    depth_hold_feedforward_gain_y_ =
      get_parameter("depth_hold_controller.feedforward_gain_y").as_double();
    depth_hold_feedforward_gain_z_ =
      get_parameter("depth_hold_controller.feedforward_gain_z").as_double();
    depth_hold_feedforward_gain_roll_ =
      get_parameter("depth_hold_controller.feedforward_gain_roll").as_double();
    depth_hold_feedforward_gain_pitch_ =
      get_parameter("depth_hold_controller.feedforward_gain_pitch").as_double();
    depth_hold_feedforward_gain_yaw_ =
      get_parameter("depth_hold_controller.feedforward_gain_yaw").as_double();
    depth_hold_enable_roll_pitch_service_name_ =
      get_parameter("depth_hold_controller.enable_roll_pitch_service").as_string();
    depth_hold_disable_roll_pitch_service_name_ =
      get_parameter("depth_hold_controller.disable_roll_pitch_service").as_string();
    a_button_ = get_parameter("buttons.a").as_int();
    b_button_ = get_parameter("buttons.b").as_int();
    x_button_ = get_parameter("buttons.x").as_int();
    lb_button_ = get_parameter("buttons.lb").as_int();
    rb_button_ = get_parameter("buttons.rb").as_int();
    y_button_ = get_parameter("buttons.y").as_int();
    left_stick_button_ = get_parameter("buttons.left_stick").as_int();
    right_stick_button_ = get_parameter("buttons.right_stick").as_int();
    hat_horizontal_axis_ = get_parameter("axes.hat_horizontal").as_int();
    hat_vertical_axis_ = get_parameter("axes.hat_vertical").as_int();
    surge_axis_ = get_parameter("axes.surge").as_int();
    sway_axis_ = get_parameter("axes.sway").as_int();
    yaw_axis_ = get_parameter("axes.yaw").as_int();
    heave_axis_ = get_parameter("axes.heave").as_int();
    roll_axis_ = get_parameter("axes.roll").as_int();
    pitch_axis_ = get_parameter("axes.pitch").as_int();
    lt_axis_ = get_parameter("axes.lt").as_int();
    rt_axis_ = get_parameter("axes.rt").as_int();
    alpha_axis_b_axis_ = get_parameter("axes.alpha_axis_b").as_int();
    alpha_axis_c_axis_ = get_parameter("axes.alpha_axis_c").as_int();
    alpha_axis_d_axis_ = get_parameter("axes.alpha_axis_d").as_int();
    alpha_axis_e_axis_ = get_parameter("axes.alpha_axis_e").as_int();
    arm_forward_command_rate_ = declare_parameter<double>("arm_forward_command_rate",
      declare_parameter<double>("alpha_forward_command_rate", 10.0));
    arm_cartesian_command_rate_ = declare_parameter<double>("arm_cartesian_command_rate",
      declare_parameter<double>("alpha_cartesian_command_rate", 10.0));
    arms_.push_back(loadArmParameters("left", {1.0, 1.0, -1.0, 1.0}));
    if (declare_parameter<bool>("arms.right.enabled", true)) {
      arms_.push_back(loadArmParameters("right", {1.0, 1.0, 1.0, -1.0}));
    }
    surge_scale_ = get_parameter("scales.surge").as_double();
    sway_scale_ = get_parameter("scales.sway").as_double();
    yaw_scale_ = get_parameter("scales.yaw").as_double();
    heave_scale_ = get_parameter("scales.heave").as_double();
    roll_scale_ = get_parameter("scales.roll").as_double();
    pitch_scale_ = get_parameter("scales.pitch").as_double();
    deadzone_ = std::max(0.0, get_parameter("deadzone").as_double());

    if (rate_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "Invalid rate %.3f Hz, using 20.0 Hz.", rate_);
      rate_ = 20.0;
    }

    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      joy_topic_,
      rclcpp::SystemDefaultsQoS(),
      std::bind(&CirtesubTeleop::joyCallback, this, std::placeholders::_1));

    updateWrenchPublisher(stabilize_feedforward_topic_);

    switch_controller_client_ =
      create_client<controller_manager_msgs::srv::SwitchController>(controller_switch_service_);
    list_controllers_client_ =
      create_client<controller_manager_msgs::srv::ListControllers>(controller_list_service_);
    arm_switch_controller_client_ =
      create_client<controller_manager_msgs::srv::SwitchController>(
        arm_controller_switch_service_);
    arm_list_controllers_client_ =
      create_client<controller_manager_msgs::srv::ListControllers>(arm_controller_list_service_);
    task_priority_controller_name_ = get_parameter("task_priority_controller.name").as_string();
    const std::string arm_switch_service = arm_switch_controller_client_->get_service_name();
    const auto manager_path = arm_switch_service.substr(0, arm_switch_service.rfind('/'));
    const auto manager_prefix = manager_path.substr(0, manager_path.rfind('/'));
    task_active_sub_ = create_subscription<std_msgs::msg::Bool>(
      manager_prefix + "/" + task_priority_controller_name_ + "/active",
      rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        task_owns_vehicle_ = msg->data;
        if (!msg->data && task_session_active_ && !task_transition_in_progress_) {
          requestTaskPriorityExit();
        }
      });
    task_command_frame_ = get_parameter("task_priority_controller.command_frame").as_string();
    task_world_frame_ = get_parameter("task_priority_controller.world_frame").as_string();
    task_joy_timeout_ = get_parameter("task_priority_controller.joy_timeout").as_double();
    task_feedforward_linear_gain_ = get_parameter("task_priority_controller.feedforward_linear_gain").as_double();
    task_feedforward_angular_gain_ = get_parameter("task_priority_controller.feedforward_angular_gain").as_double();
    if (!std::isfinite(task_feedforward_linear_gain_) || task_feedforward_linear_gain_ < 0.0 ||
      !std::isfinite(task_feedforward_angular_gain_) || task_feedforward_angular_gain_ < 0.0) {
      throw std::invalid_argument("Task priority feedforward gains must be finite and non-negative");
    }
    const bool dual_arm = arms_.size() == 2;
    const auto task_ids = declare_parameter<std::vector<std::string>>(
      "task_priority_controller.task_ids", dual_arm ?
      std::vector<std::string>{"left_pose", "right_pose", "base_pose"} :
      std::vector<std::string>{"left_pose", "base_pose"});
    const auto frame_ids = declare_parameter<std::vector<std::string>>(
      "task_priority_controller.frame_ids", dual_arm ?
      std::vector<std::string>{"cirtesub/alpha_left/ee_base_link", "cirtesub/alpha_right/ee_base_link", "cirtesub/base_link"} :
      std::vector<std::string>{"cirtesub/alpha_left/ee_base_link", "cirtesub/base_link"});
    if (task_ids.size() != arms_.size() + 1 || frame_ids.size() != task_ids.size() ||
      !std::isfinite(task_joy_timeout_) || task_joy_timeout_ <= 0.0) {
      throw std::invalid_argument("Task priority teleop needs a pose task and frame for each arm and the base, and a positive joy_timeout");
    }
    const auto task_prefix = get_parameter("task_priority_controller.task_topic_prefix").as_string();
    for (size_t i = 0; i < task_ids.size(); ++i) {
      if (task_ids[i].empty() || std::count(task_ids.begin(), task_ids.end(), task_ids[i]) != 1) {
        throw std::invalid_argument("Pose tasks must have distinct non-empty task IDs");
      }
      TaskPoseControl task;
      task.id = task_ids[i];
      task.frame = frame_ids[i];
      task.publisher = create_publisher<TwistStampedMsg>(task_prefix + "/" + task.id + "/feedforward", rclcpp::QoS(1));
      task_pose_controls_.push_back(std::move(task));
    }
    task_stabilize_control_.id = get_parameter("task_priority_controller.stabilize_task_id").as_string();
    if (task_stabilize_control_.id.empty() ||
      std::find(task_ids.begin(), task_ids.end(), task_stabilize_control_.id) != task_ids.end()) {
      throw std::invalid_argument("Stabilize task must have a distinct non-empty task ID");
    }
    task_stabilize_control_.frame = frame_ids.back();
    task_stabilize_control_.publisher = create_publisher<TwistStampedMsg>(
      task_prefix + "/" + task_stabilize_control_.id + "/feedforward", rclcpp::QoS(1));
    task_stabilize_enable_client_ = create_client<std_srvs::srv::Trigger>(
      task_prefix + "/" + task_stabilize_control_.id + "/enable_roll_pitch");
    task_stabilize_disable_client_ = create_client<std_srvs::srv::Trigger>(
      task_prefix + "/" + task_stabilize_control_.id + "/disable_roll_pitch");
    const auto nominal_ids = declare_parameter<std::vector<std::string>>(
      "task_priority_controller.nominal_task_ids", dual_arm ?
      std::vector<std::string>{"left_arm_nominal", "right_arm_nominal"} :
      std::vector<std::string>{"left_arm_nominal"});
    if (nominal_ids.size() != arms_.size()) {
      throw std::invalid_argument("Teleop requires one nominal task ID per arm");
    }
    for (size_t i = 0; i < nominal_ids.size(); ++i) {
      if (nominal_ids[i].empty() ||
        std::count(nominal_ids.begin(), nominal_ids.end(), nominal_ids[i]) != 1 ||
        nominal_ids[i] == task_stabilize_control_.id ||
        std::find(task_ids.begin(), task_ids.end(), nominal_ids[i]) != task_ids.end()) {
        throw std::invalid_argument("Nominal tasks must have distinct non-empty IDs, separate from pose and stabilize tasks");
      }
      TaskNominalControl nominal;
      nominal.id = nominal_ids[i];
      nominal.publisher = create_publisher<sensor_msgs::msg::JointState>(
        task_prefix + "/" + nominal.id + "/joint_command", rclcpp::QoS(1));
      nominal.state_sub = create_subscription<task_priority_kinematic_control::msg::TaskState>(
        task_prefix + "/" + nominal.id + "/state", rclcpp::QoS(10),
        [this, i](task_priority_kinematic_control::msg::TaskState::SharedPtr msg) {
          if (task_nominal_restore_done_ && task_nominal_restore_index_ == static_cast<int>(i) &&
            msg->target == task_nominal_controls_[i].target) {
            auto done = std::move(task_nominal_restore_done_);
            task_nominal_restore_done_ = {};
            done(true);
          }
        });
      task_nominal_controls_.push_back(std::move(nominal));
    }
    task_joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      get_parameter("task_priority_controller.joint_states_topic").as_string(), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::SharedPtr msg) {
        cacheTaskJointState(msg);
      });
    auto parameters_service = get_parameter("task_priority_controller.parameters_service").as_string();
    if (parameters_service.empty()) {
      parameters_service = manager_prefix + "/" + task_priority_controller_name_ + "/get_parameters";
    }
    task_parameters_client_ = create_client<rcl_interfaces::srv::GetParameters>(parameters_service);
    task_enabled_client_ = create_client<TaskEnabledSrv>(
      get_parameter("task_priority_controller.set_task_enabled_service").as_string());
    task_configure_client_ = create_client<ConfigureControllerSrv>(
      manager_path + "/configure_controller");
    task_tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    task_tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*task_tf_buffer_);
    task_base_zero_pub_ = create_publisher<TwistMsg>(body_velocity_setpoint_topic_, rclcpp::QoS(1));
    task_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_),
      std::bind(&CirtesubTeleop::taskPriorityTimerCallback, this));
    stabilize_enable_roll_pitch_client_ =
      create_client<std_srvs::srv::Trigger>(stabilize_enable_roll_pitch_service_name_);
    stabilize_disable_roll_pitch_client_ =
      create_client<std_srvs::srv::Trigger>(stabilize_disable_roll_pitch_service_name_);
    depth_hold_enable_roll_pitch_client_ =
      create_client<std_srvs::srv::Trigger>(depth_hold_enable_roll_pitch_service_name_);
    depth_hold_disable_roll_pitch_client_ =
      create_client<std_srvs::srv::Trigger>(depth_hold_disable_roll_pitch_service_name_);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_),
      std::bind(&CirtesubTeleop::timerCallback, this));

    if (!std::isfinite(arm_forward_command_rate_) || arm_forward_command_rate_ <= 0.0) {
      RCLCPP_WARN(
        get_logger(),
        "Invalid arm forward command rate %.3f Hz, using 10.0 Hz.",
        arm_forward_command_rate_);
      arm_forward_command_rate_ = 10.0;
    }

    arm_forward_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / arm_forward_command_rate_),
      std::bind(&CirtesubTeleop::armForwardTimerCallback, this));

    if (!std::isfinite(arm_cartesian_command_rate_) || arm_cartesian_command_rate_ <= 0.0) {
      RCLCPP_WARN(
        get_logger(),
        "Invalid arm cartesian command rate %.3f Hz, using 10.0 Hz.",
        arm_cartesian_command_rate_);
      arm_cartesian_command_rate_ = 10.0;
    }

    arm_cartesian_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / arm_cartesian_command_rate_),
      std::bind(&CirtesubTeleop::armCartesianTimerCallback, this));

    RCLCPP_INFO(
      get_logger(),
      "Teleop ready. R3 selects AUV mode, L3 selects arm mode, AUV RB+X toggles '%s', AUV RB+B toggles '%s', AUV RB+Y toggles '%s', AUV RB+A toggles '%s', AUV RB+LB toggles '%s'. In arm mode RB+Y toggles task priority (RB+hat left/right/down enables/selects left/right/base pose, LB+hat disables the corresponding task, LT/RT drives the selected arm gripper); RB+X selects cartesian, RB+A selects trajectory, RB+B selects joint, RB+hat left/right activates the selected mode for the left/right arm. Active command topic='%s'.",
      body_velocity_controller_name_.c_str(),
      position_hold_controller_name_.c_str(),
      stabilize_controller_name_.c_str(),
      depth_hold_controller_name_.c_str(),
      body_force_controller_name_.c_str(),
      active_command_topic_.c_str());
  }

private:
  friend class TaskPriorityTeleopTest;

  using JoyMsg = sensor_msgs::msg::Joy;
  using TwistMsg = geometry_msgs::msg::Twist;
  using TwistStampedMsg = geometry_msgs::msg::TwistStamped;
  using WrenchMsg = geometry_msgs::msg::Wrench;
  using Float64MultiArrayMsg = std_msgs::msg::Float64MultiArray;
  using ListControllersSrv = controller_manager_msgs::srv::ListControllers;
  using SwitchControllerSrv = controller_manager_msgs::srv::SwitchController;

  enum class ArmSelection
  {
    Left,
    Right,
    None
  };

  enum class ArmControllerMode
  {
    Cartesian,
    Trajectory,
    Joint
  };

  struct ArmControl
  {
    std::string forward_velocity_controller;
    std::string forward_position_controller;
    std::string gripper_velocity_controller;
    std::string gripper_position_controller;
    std::string trajectory_controller;
    std::string cartesian_controller;
    std::string cartesian_frame;
    std::vector<int64_t> joint_axes;
    std::vector<double> joint_scales;
    std::vector<std::string> joint_modifiers;
    std::unordered_set<int64_t> lb_joint_axes;
    size_t joints_per_group;
    double gripper_scale;
    bool gripper_in_trajectory;
    std::array<double, 5> cartesian_scales;
    rclcpp::Publisher<Float64MultiArrayMsg>::SharedPtr joint_publisher;
    rclcpp::Publisher<Float64MultiArrayMsg>::SharedPtr gripper_publisher;
    rclcpp::Publisher<TwistStampedMsg>::SharedPtr cartesian_publisher;
  };

  ArmControl loadArmParameters(
    const std::string & side, const std::vector<double> & legacy_joint_defaults)
  {
    ArmControl arm;
    const std::string prefix = "arms." + side + ".";
    const std::string legacy = "alpha_" + side + "_";
    const auto legacy_controller_prefix = "/cirtesub/alpha/controller/" + legacy;
    const auto controller = [this, &prefix, &legacy](const std::string & type) {
        const auto key = type + "_controller.name";
        return declare_parameter<std::string>(prefix + key,
          declare_parameter<std::string>(legacy + key, legacy + type + "_controller"));
      };
    const auto topic = [this, &prefix, &legacy, &legacy_controller_prefix](
        const std::string & type, const std::string & suffix) {
        const auto key = type + "_controller.command_topic";
        return declare_parameter<std::string>(prefix + key, declare_parameter<std::string>(
          legacy + key, legacy_controller_prefix + type + "_controller/" + suffix));
      };
    arm.forward_velocity_controller = controller("forward_velocity");
    arm.forward_position_controller = controller("forward_position");
    arm.gripper_velocity_controller = controller("gripper_velocity");
    arm.gripper_position_controller = controller("gripper_position");
    arm.trajectory_controller = controller("joint_trajectory");
    arm.cartesian_controller = controller("cartesian_velocity");

    std::vector<double> legacy_joint_scales;
    const std::array<std::string, 4> joints{"b", "c", "d", "e"};
    for (size_t i = 0; i < joints.size(); ++i) {
      legacy_joint_scales.push_back(declare_parameter<double>(
        "scales." + legacy + "axis_" + joints[i] + "_velocity", legacy_joint_defaults[i]));
    }
    arm.joint_axes = declare_parameter<std::vector<int64_t>>(prefix + "joint_axes",
      {alpha_axis_b_axis_, alpha_axis_c_axis_, alpha_axis_d_axis_, alpha_axis_e_axis_});
    arm.joint_scales = declare_parameter<std::vector<double>>(prefix + "joint_scales", legacy_joint_scales);
    arm.joint_modifiers = declare_parameter<std::vector<std::string>>(
      prefix + "joint_modifiers", std::vector<std::string>{});
    const auto joints_per_group = declare_parameter<int64_t>(
      prefix + "joints_per_group", arm.joint_axes.size());
    if (arm.joint_axes.empty() || arm.joint_axes.size() != arm.joint_scales.size() ||
      std::any_of(arm.joint_axes.begin(), arm.joint_axes.end(),
        [](int64_t axis) {return axis < 0 || axis > std::numeric_limits<int>::max();}) ||
      !std::all_of(arm.joint_scales.begin(), arm.joint_scales.end(),
        [](double scale) {return std::isfinite(scale);})) {
      throw std::invalid_argument(prefix + "joint mapping requires an axis and finite scale per joint");
    }
    if (arm.joint_modifiers.empty()) {
      if (joints_per_group <= 0 || joints_per_group > static_cast<int64_t>(arm.joint_axes.size()) ||
        (arm.joint_axes.size() - 1) / joints_per_group >= 3) {
        throw std::invalid_argument(prefix + "joints_per_group must split the joint mapping into up to three groups");
      }
    } else {
      if (arm.joint_modifiers.size() != arm.joint_axes.size() ||
        std::any_of(arm.joint_modifiers.begin(), arm.joint_modifiers.end(),
          [](const std::string & modifier) {return modifier != "none" && modifier != "lb";})) {
        throw std::invalid_argument(prefix + "joint_modifiers requires one 'none' or 'lb' per joint");
      }
      for (size_t i = 0; i < arm.joint_axes.size(); ++i) {
        if (arm.joint_modifiers[i] == "lb") {arm.lb_joint_axes.insert(arm.joint_axes[i]);}
      }
    }
    arm.joints_per_group = static_cast<size_t>(joints_per_group);
    arm.gripper_scale = declare_parameter<double>(prefix + "gripper_scale",
      declare_parameter<double>("scales." + legacy + "axis_a_velocity", 0.01));
    if (!std::isfinite(arm.gripper_scale)) {
      throw std::invalid_argument(prefix + "gripper_scale must be finite");
    }
    arm.gripper_in_trajectory = declare_parameter<bool>(prefix + "gripper_in_trajectory", false);

    const auto joint_topic = topic("forward_velocity", "commands");
    const auto gripper_topic = topic("gripper_velocity", "commands");
    const auto cartesian_topic = topic("cartesian_velocity", "twist");
    arm.cartesian_frame = declare_parameter<std::string>(
      prefix + "cartesian_velocity_controller.frame_id",
      declare_parameter<std::string>(legacy + "cartesian_velocity_controller.frame_id",
        "cirtesub/alpha_" + side + "/base_link"));
    const std::array<std::string, 5> components{"linear_x", "linear_y", "linear_z", "angular_y", "angular_z"};
    for (size_t i = 0; i < components.size(); ++i) {
      const auto key = "cartesian_" + components[i];
      arm.cartesian_scales[i] = declare_parameter<double>(prefix + key,
        declare_parameter<double>("scales." + legacy + key, i == 3 ? 0.01 : 1.0));
    }
    if (!arm.forward_velocity_controller.empty()) {
      arm.joint_publisher = create_publisher<Float64MultiArrayMsg>(joint_topic, rclcpp::SystemDefaultsQoS());
    }
    if (!arm.gripper_velocity_controller.empty()) {
      arm.gripper_publisher = create_publisher<Float64MultiArrayMsg>(gripper_topic, rclcpp::SystemDefaultsQoS());
    }
    if (!arm.cartesian_controller.empty()) {
      arm.cartesian_publisher = create_publisher<TwistStampedMsg>(cartesian_topic, rclcpp::SystemDefaultsQoS());
    }
    return arm;
  }

  const ArmControl * armControl(ArmSelection selection) const
  {
    const auto index = static_cast<size_t>(selection);
    return index < arms_.size() ? &arms_[index] : nullptr;
  }

  enum class TeleopMode
  {
    Auv,
    Arm
  };

  enum class CommandOutputMode
  {
    None,
    Twist,
    Wrench
  };

  void updateTwistPublisher(const std::string & topic_name)
  {
    active_command_topic_ = topic_name;
    wrench_command_pub_.reset();
    twist_command_pub_ = create_publisher<TwistMsg>(
      active_command_topic_,
      rclcpp::SystemDefaultsQoS());
    command_output_mode_ = CommandOutputMode::Twist;
  }

  void updateWrenchPublisher(const std::string & topic_name)
  {
    active_command_topic_ = topic_name;
    twist_command_pub_.reset();
    wrench_command_pub_ = create_publisher<WrenchMsg>(
      active_command_topic_,
      rclcpp::SystemDefaultsQoS());
    command_output_mode_ = CommandOutputMode::Wrench;
  }

  void publishZeroFeedforward()
  {
    if (command_output_mode_ == CommandOutputMode::Twist && twist_command_pub_) {
      twist_command_pub_->publish(TwistMsg{});
    }
    if (command_output_mode_ == CommandOutputMode::Wrench && wrench_command_pub_) {
      wrench_command_pub_->publish(WrenchMsg{});
    }
  }

  void joyCallback(const JoyMsg::SharedPtr msg)
  {
    if (
      !isValidButtonIndex(msg->buttons, a_button_) ||
      !isValidButtonIndex(msg->buttons, b_button_) ||
      !isValidButtonIndex(msg->buttons, x_button_) ||
      !isValidButtonIndex(msg->buttons, lb_button_) ||
      !isValidButtonIndex(msg->buttons, rb_button_) ||
      !isValidButtonIndex(msg->buttons, y_button_) ||
      !isValidButtonIndex(msg->buttons, left_stick_button_) ||
      !isValidButtonIndex(msg->buttons, right_stick_button_))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Configured button indices are out of range for the current joystick message.");
      if (task_session_active_) {zeroAllTaskCommands();}
      last_joy_msg_.reset();
      return;
    }

    last_joy_msg_ = msg;
    task_last_joy_time_ = std::chrono::steady_clock::now();

    const bool a_pressed = msg->buttons[static_cast<size_t>(a_button_)] != 0;
    const bool b_pressed = msg->buttons[static_cast<size_t>(b_button_)] != 0;
    const bool x_pressed = msg->buttons[static_cast<size_t>(x_button_)] != 0;
    const bool lb_pressed = msg->buttons[static_cast<size_t>(lb_button_)] != 0;
    const bool rb_pressed = msg->buttons[static_cast<size_t>(rb_button_)] != 0;
    const bool y_pressed = msg->buttons[static_cast<size_t>(y_button_)] != 0;
    const bool left_stick_pressed =
      msg->buttons[static_cast<size_t>(left_stick_button_)] != 0;
    const bool right_stick_pressed =
      msg->buttons[static_cast<size_t>(right_stick_button_)] != 0;

    if (left_stick_pressed && !last_left_stick_button_state_) {
      setTeleopMode(TeleopMode::Arm);
    }

    if (right_stick_pressed && !last_right_stick_button_state_) {
      setTeleopMode(TeleopMode::Auv);
    }

    const bool body_velocity_combo_pressed = rb_pressed && x_pressed;
    const bool position_hold_combo_pressed = rb_pressed && b_pressed;
    const bool stabilize_combo_pressed = rb_pressed && y_pressed;
    const bool depth_hold_combo_pressed = rb_pressed && a_pressed;
    const bool body_force_combo_pressed = rb_pressed && lb_pressed;

    if (teleop_mode_ == TeleopMode::Auv &&
      body_velocity_combo_pressed && !last_body_velocity_combo_state_)
    {
      requestBodyVelocityToggle();
    }

    if (teleop_mode_ == TeleopMode::Auv &&
      position_hold_combo_pressed && !last_position_hold_combo_state_)
    {
      requestPositionHoldToggle();
    }

    if (teleop_mode_ == TeleopMode::Auv &&
      stabilize_combo_pressed && !last_stabilize_combo_state_)
    {
      requestStabilizeToggle();
    }

    if (teleop_mode_ == TeleopMode::Auv &&
      depth_hold_combo_pressed && !last_depth_hold_combo_state_)
    {
      requestDepthHoldToggle();
    }

    if (teleop_mode_ == TeleopMode::Auv &&
      body_force_combo_pressed && !last_body_force_combo_state_)
    {
      requestBodyForceToggle();
    }

    if (teleop_mode_ == TeleopMode::Arm) {
      if (stabilize_combo_pressed && !last_stabilize_combo_state_) {
        requestTaskPriorityToggle();
      }
      if (body_velocity_combo_pressed && !last_body_velocity_combo_state_) {
        setArmControllerMode(ArmControllerMode::Cartesian);
      }
      if (depth_hold_combo_pressed && !last_depth_hold_combo_state_) {
        setArmControllerMode(ArmControllerMode::Trajectory);
      }
      if (position_hold_combo_pressed && !last_position_hold_combo_state_) {
        setArmControllerMode(ArmControllerMode::Joint);
      }
      if (task_session_active_ || task_transition_in_progress_) {
        processTaskPoseSelection(*msg, rb_pressed, lb_pressed);
        processTaskManualButtons(*msg, rb_pressed, lb_pressed, x_pressed, b_pressed);
      } else {
        processArmControllerSelection(*msg, rb_pressed);
      }
      processJointGroupSelection(*msg, rb_pressed || lb_pressed);
    } else {
      last_hat_horizontal_state_ = 0;
    }

    if (teleop_mode_ == TeleopMode::Auv && !task_transition_in_progress_ && !task_owns_vehicle_) {
      processHatCommands(*msg);
    } else if (!task_session_active_ && !task_transition_in_progress_) {
      last_hat_vertical_state_ = 0;
    }

    last_body_velocity_combo_state_ = body_velocity_combo_pressed;
    last_position_hold_combo_state_ = position_hold_combo_pressed;
    last_stabilize_combo_state_ = stabilize_combo_pressed;
    last_depth_hold_combo_state_ = depth_hold_combo_pressed;
    last_body_force_combo_state_ = body_force_combo_pressed;
    last_left_stick_button_state_ = left_stick_pressed;
    last_right_stick_button_state_ = right_stick_pressed;
  }

  void timerCallback()
  {
    if (teleop_mode_ != TeleopMode::Auv || task_owns_vehicle_ || task_transition_in_progress_ || switch_in_progress_) {
      return;
    }

    const bool direct_body_force_enabled = body_force_enabled_ && !body_velocity_enabled_ &&
      !position_hold_enabled_ && !stabilize_enabled_ && !depth_hold_enabled_;

    if (!direct_body_force_enabled && !body_velocity_enabled_ && !position_hold_enabled_ &&
      !stabilize_enabled_ && !depth_hold_enabled_)
    {
      return;
    }

    TwistMsg twist_cmd;
    WrenchMsg wrench_cmd;
    if (last_joy_msg_ != nullptr) {
      const bool lb_pressed = isValidButtonIndex(last_joy_msg_->buttons, lb_button_) &&
        last_joy_msg_->buttons[static_cast<size_t>(lb_button_)] != 0;

      if (lb_pressed) {
        twist_cmd.angular.x = readAxis(last_joy_msg_->axes, roll_axis_) * roll_scale_;
        twist_cmd.angular.y = readAxis(last_joy_msg_->axes, pitch_axis_) * pitch_scale_;
        wrench_cmd.torque.x = twist_cmd.angular.x;
        wrench_cmd.torque.y = twist_cmd.angular.y;
      } else {
        twist_cmd.linear.x = readAxis(last_joy_msg_->axes, surge_axis_) * surge_scale_;
        twist_cmd.linear.y = readAxis(last_joy_msg_->axes, sway_axis_) * sway_scale_;
        twist_cmd.linear.z = -readAxis(last_joy_msg_->axes, heave_axis_) * heave_scale_;
        twist_cmd.angular.z = readAxis(last_joy_msg_->axes, yaw_axis_) * yaw_scale_;
        wrench_cmd.force.x = twist_cmd.linear.x;
        wrench_cmd.force.y = twist_cmd.linear.y;
        wrench_cmd.force.z = twist_cmd.linear.z;
        wrench_cmd.torque.z = twist_cmd.angular.z;
      }
    }

    if (direct_body_force_enabled && active_command_topic_ != body_force_command_topic_) {
      updateWrenchPublisher(body_force_command_topic_);
    }

    if (command_output_mode_ == CommandOutputMode::Twist && twist_command_pub_) {
      twist_command_pub_->publish(twist_cmd);
    } else if (command_output_mode_ == CommandOutputMode::Wrench && wrench_command_pub_) {
      if (direct_body_force_enabled) {
        wrench_cmd.force.x *= body_force_feedforward_gain_x_;
        wrench_cmd.force.y *= body_force_feedforward_gain_y_;
        wrench_cmd.force.z *= body_force_feedforward_gain_z_;
        wrench_cmd.torque.x *= body_force_feedforward_gain_roll_;
        wrench_cmd.torque.y *= body_force_feedforward_gain_pitch_;
        wrench_cmd.torque.z *= body_force_feedforward_gain_yaw_;
        wrench_command_pub_->publish(wrench_cmd);
        return;
      }

      double feedforward_gain_x = stabilize_feedforward_gain_x_;
      double feedforward_gain_y = stabilize_feedforward_gain_y_;
      double feedforward_gain_z = stabilize_feedforward_gain_z_;
      double feedforward_gain_roll = stabilize_feedforward_gain_roll_;
      double feedforward_gain_pitch = stabilize_feedforward_gain_pitch_;
      double feedforward_gain_yaw = stabilize_feedforward_gain_yaw_;

      if (depth_hold_enabled_ && !position_hold_enabled_) {
        feedforward_gain_x = depth_hold_feedforward_gain_x_;
        feedforward_gain_y = depth_hold_feedforward_gain_y_;
        feedforward_gain_z = depth_hold_feedforward_gain_z_;
        feedforward_gain_roll = depth_hold_feedforward_gain_roll_;
        feedforward_gain_pitch = depth_hold_feedforward_gain_pitch_;
        feedforward_gain_yaw = depth_hold_feedforward_gain_yaw_;
      }

      wrench_cmd.force.x *= feedforward_gain_x;
      wrench_cmd.force.y *= feedforward_gain_y;
      wrench_cmd.force.z *= feedforward_gain_z;
      wrench_cmd.torque.x *= feedforward_gain_roll;
      wrench_cmd.torque.y *= feedforward_gain_pitch;
      wrench_cmd.torque.z *= feedforward_gain_yaw;
      wrench_command_pub_->publish(wrench_cmd);
    }
  }

  std::vector<double> jointVelocities(const ArmControl & arm, const JoyMsg & joy) const
  {
    std::vector<double> velocity(arm.joint_axes.size(), 0.0);
    const bool grouped = arm.joint_modifiers.empty();
    const size_t first = grouped ? joint_group_ * arm.joints_per_group : 0;
    const size_t end = grouped ? std::min(first + arm.joints_per_group, velocity.size()) : velocity.size();
    const bool lb = isValidButtonIndex(joy.buttons, lb_button_) && joy.buttons[lb_button_] != 0;
    for (size_t i = first; i < end; ++i) {
      const auto axis = static_cast<int>(arm.joint_axes[i]);
      // LB replaces the unmodified binding only on axes with an LB binding.
      const bool use_lb_binding = lb && arm.lb_joint_axes.count(axis) != 0;
      if (!grouped && (arm.joint_modifiers[i] == "lb") != use_lb_binding) {
        continue;
      }
      if (!isValidAxisIndex(joy.axes, axis) || !std::isfinite(joy.axes[static_cast<size_t>(axis)])) {
        return {};
      }
      velocity[i] = readAxis(joy.axes, axis) * arm.joint_scales[i];
    }
    return velocity;
  }

  double gripperTriggerDifference(const std::vector<float> & axes) const
  {
    if (!isValidAxisIndex(axes, lt_axis_) || !isValidAxisIndex(axes, rt_axis_) ||
      !std::isfinite(axes[static_cast<size_t>(lt_axis_)]) ||
      !std::isfinite(axes[static_cast<size_t>(rt_axis_)])) {
      return 0.0;
    }
    return readTriggerAxis(axes, rt_axis_) - readTriggerAxis(axes, lt_axis_);
  }

  void publishGripperVelocity(const ArmControl & arm, double speed)
  {
    if (arm.gripper_publisher) {
      Float64MultiArrayMsg command;
      command.data = {speed};
      arm.gripper_publisher->publish(command);
    }
  }

  bool joystickIsFresh() const
  {
    return last_joy_msg_ && std::chrono::duration<double>(
      std::chrono::steady_clock::now() - task_last_joy_time_).count() <= task_joy_timeout_;
  }

  void armForwardTimerCallback()
  {
    const auto * arm = armControl(arm_selection_);
    if (teleop_mode_ != TeleopMode::Arm || !arm || task_owns_vehicle_ ||
      task_transition_in_progress_ || switch_in_progress_) {
      return;
    }
    const bool fresh = joystickIsFresh();
    if (arm_controller_mode_ == ArmControllerMode::Joint && arm->joint_publisher) {
      Float64MultiArrayMsg command;
      if (fresh) {command.data = jointVelocities(*arm, *last_joy_msg_);}
      if (command.data.empty()) {command.data.resize(arm->joint_axes.size(), 0.0);}
      arm->joint_publisher->publish(command);
    }
    if (!getArmGripperControllerName(arm_controller_mode_, *arm).empty()) {
      publishGripperVelocity(*arm,
        fresh ? gripperTriggerDifference(last_joy_msg_->axes) * arm->gripper_scale : 0.0);
    }
  }

  void armCartesianTimerCallback()
  {
    const auto * arm = armControl(arm_selection_);
    if (teleop_mode_ != TeleopMode::Arm || task_owns_vehicle_ || task_transition_in_progress_ ||
      arm_controller_mode_ != ArmControllerMode::Cartesian ||
      !arm || !arm->cartesian_publisher || last_joy_msg_ == nullptr)
    {
      return;
    }

    const auto & axes = last_joy_msg_->axes;
    const auto & scales = arm->cartesian_scales;
    TwistStampedMsg command;
    command.header.stamp = now();
    command.header.frame_id = arm->cartesian_frame;
    command.twist.linear.x = readAxis(axes, alpha_axis_d_axis_) * scales[0];
    command.twist.linear.y = readAxis(axes, alpha_axis_e_axis_) * scales[1];
    command.twist.linear.z = readAxis(axes, alpha_axis_c_axis_) * scales[2];
    command.twist.angular.y = gripperTriggerDifference(axes) * scales[3];
    command.twist.angular.z = readAxis(axes, alpha_axis_b_axis_) * scales[4];
    arm->cartesian_publisher->publish(command);
  }

  using ControllerStateMap = std::unordered_map<std::string, std::string>;

  using TaskEnabledSrv = task_priority_kinematic_control::srv::SetTaskEnabled;
  using ConfigureControllerSrv = controller_manager_msgs::srv::ConfigureController;

  struct TaskPoseControl
  {
    std::string id;
    std::string frame;
    bool enabled{false};
    rclcpp::Publisher<TwistStampedMsg>::SharedPtr publisher;
  };

  struct TaskNominalControl
  {
    std::string id;
    bool enabled{false};
    // True only while the last published command contains nonzero velocities.
    bool moving{false};
    std::vector<std::string> joints;
    std::vector<double> initial_target;
    std::vector<double> target;
    sensor_msgs::msg::JointState::SharedPtr joint_state;
    std::chrono::steady_clock::time_point joint_state_time;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher;
    rclcpp::Subscription<task_priority_kinematic_control::msg::TaskState>::SharedPtr state_sub;
  };

  // All service steps use the node's mutually exclusive callback group. A
  // deadline invalidates late replies, so they cannot finish an obsolete switch.
  template<typename ServiceT, typename Callback>
  void taskCall(const std::shared_ptr<rclcpp::Client<ServiceT>> & client,
    const std::shared_ptr<typename ServiceT::Request> & request, Callback done)
  {
    if (!client->service_is_ready() && !client->wait_for_service(std::chrono::milliseconds(200))) {
      RCLCPP_ERROR(get_logger(), "Task priority service '%s' is unavailable", client->get_service_name());
      done(nullptr);
      return;
    }
    const auto operation = ++task_operation_;
    switch_in_progress_ = true;
    task_operation_deadline_ = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(
        get_parameter("task_priority_controller.service_timeout").as_double()));
    try {
      const auto pending = client->async_send_request(request,
        [this, operation, done](typename rclcpp::Client<ServiceT>::SharedFuture future) {
          if (operation != task_operation_) {return;}
          ++task_operation_;
          switch_in_progress_ = false;
          task_operation_failure_ = {};
          typename ServiceT::Response::SharedPtr response;
          try {response = future.get();}
          catch (const std::exception & error) {
            RCLCPP_ERROR(get_logger(), "Task priority service failed: %s", error.what());
          }
          done(response);
        });
      task_operation_failure_ = [client, request_id = pending.request_id, done]() {
        client->remove_pending_request(request_id);
        done(nullptr);
      };
    } catch (const std::exception & error) {
      switch_in_progress_ = false;
      RCLCPP_ERROR(get_logger(), "Task priority request failed: %s", error.what());
      done(nullptr);
    }
  }

  void queryTaskControllers(bool arm_manager, std::function<void(bool, ControllerStateMap)> done)
  {
    taskCall(arm_manager ? arm_list_controllers_client_ : list_controllers_client_,
      std::make_shared<ListControllersSrv::Request>(),
      [done](ListControllersSrv::Response::SharedPtr response) {
        ControllerStateMap states;
        if (response) {
          for (const auto & controller : response->controller) {states[controller.name] = controller.state;}
        }
        done(response != nullptr, std::move(states));
      });
  }

  ControllerStateMap taskVehicleSnapshot(const ControllerStateMap & states) const
  {
    ControllerStateMap snapshot;
    for (const auto & name : {body_force_controller_name_, depth_hold_controller_name_,
      body_velocity_controller_name_, stabilize_controller_name_, position_hold_controller_name_})
    {
      snapshot[name] = isControllerActive(states, name) ? "active" : "inactive";
    }
    return snapshot;
  }

  void applyTaskControllerStates(bool arm_manager, const ControllerStateMap & desired,
    std::function<void(bool)> done)
  {
    if (desired.empty()) {done(true); return;}
    queryTaskControllers(arm_manager, [this, arm_manager, desired, done](bool ok, ControllerStateMap states) {
      if (!ok) {done(false); return;}
      auto request = std::make_shared<SwitchControllerSrv::Request>();
      request->strictness = SwitchControllerSrv::Request::STRICT;
      request->activate_asap = true;
      request->timeout.sec = 2;
      for (const auto & entry : desired) {
        const bool want_active = entry.second == "active";
        const bool active = isControllerActive(states, entry.first);
        if (want_active && !active) {request->activate_controllers.push_back(entry.first);}
        if (!want_active && active) {request->deactivate_controllers.push_back(entry.first);}
      }
      auto verify = [this, arm_manager, desired, done]() {
        queryTaskControllers(arm_manager, [this, desired, done](bool ok, ControllerStateMap actual) {
          for (const auto & entry : desired) {
            ok = ok && (isControllerActive(actual, entry.first) == (entry.second == "active"));
          }
          done(ok);
        });
      };
      if (request->activate_controllers.empty() && request->deactivate_controllers.empty()) {
        verify(); return;
      }
      taskCall(arm_manager ? arm_switch_controller_client_ : switch_controller_client_, request,
        [verify, done](SwitchControllerSrv::Response::SharedPtr response) {
          if (!response || !response->ok) {done(false); return;}
          verify();
        });
    });
  }

  void publishTaskZero(TaskPoseControl & task)
  {
    TwistStampedMsg message;
    message.header.frame_id = task_command_frame_;
    task.publisher->publish(message);
  }

  void zeroAllTaskCommands()
  {
    publishTaskGripperCommands(0.0);
    for (auto & task : task_pose_controls_) {publishTaskZero(task);}
    publishTaskZero(task_stabilize_control_);
    stopTaskNominals();
    task_base_zero_pub_->publish(TwistMsg{});
  }

  void finishTaskTransition()
  {
    task_transition_in_progress_ = false;
    if (task_exit_requested_) {
      task_exit_requested_ = false;
      requestTaskPriorityExit();
    }
  }

  void disableInitialPoseTasks(size_t index, std::function<void(bool)> done)
  {
    if (index == task_pose_controls_.size()) {
      // Stabilization stays enabled independently of the selectable base task.
      publishTaskZero(task_stabilize_control_);
      auto request = std::make_shared<TaskEnabledSrv::Request>();
      request->task_id = task_stabilize_control_.id;
      request->enabled = true;
      taskCall(task_enabled_client_, request,
        [done](TaskEnabledSrv::Response::SharedPtr response) {
          done(response && response->success);
        });
      return;
    }
    auto request = std::make_shared<TaskEnabledSrv::Request>();
    request->task_id = task_pose_controls_[index].id;
    request->enabled = false;
    taskCall(task_enabled_client_, request,
      [this, index, done](TaskEnabledSrv::Response::SharedPtr response) {
        if (!response || !response->success) {done(false); return;}
        task_pose_controls_[index].enabled = false;
        disableInitialPoseTasks(index + 1, done);
      });
  }

  void loadTaskNominalParameters(std::function<void(bool)> done)
  {
    auto request = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
    for (const auto & task : task_nominal_controls_) {
      request->names.push_back("tasks." + task.id + ".joint_names");
      request->names.push_back("tasks." + task.id + ".target");
    }
    taskCall(task_parameters_client_, request,
      [this, done](rcl_interfaces::srv::GetParameters::Response::SharedPtr response) {
        if (!response || response->values.size() != 2 * task_nominal_controls_.size()) {
          done(false); return;
        }
        for (size_t i = 0; i < task_nominal_controls_.size(); ++i) {
          const auto joint_count = arms_[i].joint_axes.size();
          const auto & joints = response->values[2 * i];
          const auto & target = response->values[2 * i + 1];
          if (joints.type != rcl_interfaces::msg::ParameterType::PARAMETER_STRING_ARRAY ||
            target.type != rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE_ARRAY ||
            joints.string_array_value.size() != joint_count || target.double_array_value.size() != joint_count ||
            !std::all_of(target.double_array_value.begin(), target.double_array_value.end(),
              [](double value) {return std::isfinite(value);})) {
            RCLCPP_ERROR(get_logger(), "Nominal task '%s' requires %zu joint names and finite targets",
              task_nominal_controls_[i].id.c_str(), joint_count);
            done(false); return;
          }
          auto & nominal = task_nominal_controls_[i];
          nominal.joints = joints.string_array_value;
          for (const auto & joint : nominal.joints) {
            if (joint.empty() || std::count(nominal.joints.begin(), nominal.joints.end(), joint) != 1) {
              RCLCPP_ERROR(get_logger(), "Nominal joint names must be distinct and non-empty");
              done(false); return;
            }
          }
          nominal.initial_target = target.double_array_value;
          nominal.target = nominal.initial_target;
          nominal.moving = false;
          nominal.joint_state.reset();
        }
        done(true);
      });
  }

  void disableInitialNominalTasks(size_t index, std::function<void(bool)> done)
  {
    if (index == task_nominal_controls_.size()) {done(true); return;}
    auto request = std::make_shared<TaskEnabledSrv::Request>();
    request->task_id = task_nominal_controls_[index].id;
    request->enabled = false;
    taskCall(task_enabled_client_, request,
      [this, index, done](TaskEnabledSrv::Response::SharedPtr response) {
        if (!response || !response->success) {done(false); return;}
        task_nominal_controls_[index].enabled = false;
        disableInitialNominalTasks(index + 1, done);
      });
  }

  void startTaskPriorityControllers()
  {
    loadTaskNominalParameters([this](bool ok) {
      if (!ok) {rollbackTaskPriorityEntry(); return;}
      startTaskPriorityControllersWithParameters();
    });
  }

  void startTaskPriorityControllersWithParameters()
  {
    disableInitialPoseTasks(0, [this](bool ok) {
      if (!ok) {rollbackTaskPriorityEntry(); return;}
      publishZeroFeedforward();
      zeroAllTaskCommands();
      ControllerStateMap vehicle = {
        {body_force_controller_name_, "active"}, {depth_hold_controller_name_, "active"},
        {body_velocity_controller_name_, "active"}, {stabilize_controller_name_, "inactive"},
        {position_hold_controller_name_, "inactive"}};
      applyTaskControllerStates(false, vehicle, [this](bool ok) {
        if (!ok) {rollbackTaskPriorityEntry(); return;}
        taskCall(depth_hold_enable_roll_pitch_client_, std::make_shared<std_srvs::srv::Trigger::Request>(),
          [this](std_srvs::srv::Trigger::Response::SharedPtr response) {
            if (!response || !response->success) {rollbackTaskPriorityEntry(); return;}
            initializeTaskManualControls();
          });
      });
    });
  }

  void initializeTaskManualControls()
  {
    disableInitialNominalTasks(0, [this](bool ok) {
      if (!ok) {rollbackTaskPriorityEntry(); return;}
      taskCall(task_stabilize_disable_client_, std::make_shared<std_srvs::srv::Trigger::Request>(),
        [this](std_srvs::srv::Trigger::Response::SharedPtr response) {
          if (!response || !response->success) {rollbackTaskPriorityEntry(); return;}
          task_allow_roll_pitch_ = false;
          ControllerStateMap arms;
          for (const auto & name : getAllArmControllerNames()) {
            if (!name.empty()) {arms[name] = "inactive";}
          }
          arms[task_priority_controller_name_] = "active";
          task_activation_attempted_ = true;
          applyTaskControllerStates(true, arms, [this](bool ok) {
            if (!ok) {rollbackTaskPriorityEntry(); return;}
            task_session_active_ = true;
            task_owns_vehicle_ = true;
            arm_selection_ = ArmSelection::None;
            task_selected_pose_.clear();
            task_selected_nominal_ = -1;
            task_gripper_selection_ = ArmSelection::None;
            resetTaskPoseSelectionEdges();
            RCLCPP_INFO(get_logger(), "Task priority enabled; selectable pose tasks disabled, stabilization enabled");
            finishTaskTransition();
          });
        });
    });
  }

  void requestTaskPriorityToggle()
  {
    if (task_session_active_ || task_owns_vehicle_ || task_transition_in_progress_) {
      requestTaskPriorityExit(); return;
    }
    if (switch_in_progress_) {return;}
    task_transition_in_progress_ = true;
    task_vehicle_snapshot_.clear();
    task_arm_snapshot_.clear();
    task_activation_attempted_ = false;
    stopManualArmCommands();
    queryTaskControllers(false, [this](bool ok, ControllerStateMap vehicle) {
      if (!ok) {rollbackTaskPriorityEntry(); return;}
      task_vehicle_snapshot_ = taskVehicleSnapshot(vehicle);
      queryTaskControllers(true, [this](bool ok, ControllerStateMap arms) {
        if (!ok || !arms.count(task_priority_controller_name_)) {rollbackTaskPriorityEntry(); return;}
        for (const auto & name : getAllArmControllerNames()) {
          if (!name.empty() && arms.count(name)) {
            task_arm_snapshot_[name] = isControllerActive(arms, name) ? "active" : "inactive";
          }
        }
        if (arms.at(task_priority_controller_name_) == "unconfigured") {
          auto request = std::make_shared<ConfigureControllerSrv::Request>();
          request->name = task_priority_controller_name_;
          taskCall(task_configure_client_, request,
            [this](ConfigureControllerSrv::Response::SharedPtr response) {
              if (!response || !response->ok) {rollbackTaskPriorityEntry(); return;}
              startTaskPriorityControllers();
            });
        } else if (arms.at(task_priority_controller_name_) == "inactive") {
          startTaskPriorityControllers();
        } else {
          RCLCPP_ERROR(get_logger(), "Unexpected task priority controller state");
          rollbackTaskPriorityEntry();
        }
      });
    });
  }

  void syncTaskVehicleOutput(const ControllerStateMap & states)
  {
    syncAuvControllerStates(states);
    if (position_hold_enabled_) {updateTwistPublisher(position_hold_feedforward_topic_);}
    else if (body_velocity_enabled_) {updateTwistPublisher(body_velocity_setpoint_topic_);}
    else if (depth_hold_enabled_) {updateWrenchPublisher(depth_hold_feedforward_topic_);}
    else if (stabilize_enabled_) {updateWrenchPublisher(stabilize_feedforward_topic_);}
    else if (body_force_enabled_) {updateWrenchPublisher(body_force_command_topic_);}
    else {
      command_output_mode_ = CommandOutputMode::None;
      twist_command_pub_.reset();
      wrench_command_pub_.reset();
    }
  }

  void finishTaskPriorityExit(bool restored)
  {
    queryTaskControllers(false, [this, restored](bool ok, ControllerStateMap states) {
      if (ok) {syncTaskVehicleOutput(states);}
      else {command_output_mode_ = CommandOutputMode::None;}
      queryTaskControllers(true, [this, restored, ok](bool arm_ok, ControllerStateMap arms) {
        if (arm_ok) {
          task_owns_vehicle_ = isControllerActive(arms, task_priority_controller_name_);
        } else {
          // Ownership is unknown: suppress manual commands until a later exit
          // request can confirm that task priority has stopped.
          task_owns_vehicle_ = task_owns_vehicle_ || task_activation_attempted_;
        }
        task_session_active_ = task_owns_vehicle_;
        if (!task_owns_vehicle_) {task_gripper_selection_ = ArmSelection::None;}
        task_transition_in_progress_ = false;
        task_exit_requested_ = false;
        task_exiting_ = false;
        if (!restored || !ok || !arm_ok || task_owns_vehicle_) {
          RCLCPP_ERROR(get_logger(), "Task priority exit/rollback incomplete; controller state must be checked");
        } else {
          task_vehicle_snapshot_.clear();
          task_arm_snapshot_.clear();
          RCLCPP_INFO(get_logger(), "Task priority stopped; previous vehicle controllers restored");
        }
        if (pending_arm_selection_ != ArmSelection::None && !task_owns_vehicle_) {
          const auto selection = pending_arm_selection_;
          pending_arm_selection_ = ArmSelection::None;
          requestArmControllerSelection(selection);
        }
      });
    });
  }

  void rollbackTaskPriorityEntry()
  {
    RCLCPP_ERROR(get_logger(), "Task priority activation failed; restoring controller states");
    zeroAllTaskCommands();
    task_exiting_ = true;
    applyTaskControllerStates(true, task_arm_snapshot_, [this](bool arms_ok) {
      if (arms_ok) {task_activation_attempted_ = false;}
      applyTaskControllerStates(false, task_vehicle_snapshot_, [this, arms_ok](bool vehicle_ok) {
        finishTaskPriorityExit(arms_ok && vehicle_ok);
      });
    });
  }

  void requestTaskPriorityExit()
  {
    if (task_exiting_) {return;}
    if (task_transition_in_progress_ || switch_in_progress_) {
      task_exit_requested_ = true;
      zeroAllTaskCommands();
      return;
    }
    if (!task_session_active_ && !task_owns_vehicle_) {return;}
    task_transition_in_progress_ = true;
    task_exiting_ = true;
    zeroAllTaskCommands();
    task_selected_pose_.clear();
    task_selected_nominal_ = -1;
    resetTaskPoseSelectionEdges();
    for (auto & task : task_pose_controls_) {task.enabled = false;}
    for (auto & task : task_nominal_controls_) {task.enabled = false;}
    arm_selection_ = ArmSelection::None;
    auto arms = taskGripperControllerStates(ArmSelection::None);
    arms[task_priority_controller_name_] = "inactive";
    applyTaskControllerStates(true, arms, [this](bool ok) {
      if (!ok) {finishTaskPriorityExit(false); return;}
      task_owns_vehicle_ = false;
      task_session_active_ = false;
      task_activation_attempted_ = false;
      task_gripper_selection_ = ArmSelection::None;
      applyTaskControllerStates(false, task_vehicle_snapshot_, [this](bool ok) {
        finishTaskPriorityExit(ok);
      });
    });
  }

  bool taskPoseAvailable(const TaskPoseControl & task)
  {
    try {
      const auto pose = task_tf_buffer_->lookupTransform(task_world_frame_, task.frame, tf2::TimePointZero);
      const auto & p = pose.transform.translation;
      const auto & q = pose.transform.rotation;
      const bool finite = std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
        std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w);
      const double age = (now() - rclcpp::Time(pose.header.stamp)).seconds();
      const bool timeless = pose.header.stamp.sec == 0 && pose.header.stamp.nanosec == 0;
      return finite && (q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w > 1e-12) && (timeless || (age >= -0.05 && age <= task_joy_timeout_));
    } catch (const std::exception &) {return false;}
  }

  ArmSelection taskPoseArm(size_t index) const
  {
    return index < arms_.size() ? static_cast<ArmSelection>(index) : ArmSelection::None;
  }

  ControllerStateMap taskGripperControllerStates(ArmSelection selection) const
  {
    ControllerStateMap states;
    for (size_t i = 0; i < arms_.size(); ++i) {
      const auto & arm = arms_[i];
      if (!arm.gripper_velocity_controller.empty()) {
        states[arm.gripper_velocity_controller] =
          selection == static_cast<ArmSelection>(i) ? "active" : "inactive";
      }
      if (!arm.gripper_position_controller.empty()) {
        states[arm.gripper_position_controller] = "inactive";
      }
    }
    return states;
  }

  void publishTaskGripperCommands(double speed)
  {
    for (size_t i = 0; i < arms_.size(); ++i) {
      const bool selected = task_gripper_selection_ == static_cast<ArmSelection>(i) &&
        (task_selected_pose_ == task_pose_controls_[i].id || task_selected_nominal_ == static_cast<int>(i));
      publishGripperVelocity(arms_[i], selected && std::isfinite(speed) ? speed : 0.0);
    }
  }

  double taskGripperVelocity() const
  {
    const auto * arm = armControl(task_gripper_selection_);
    if (!last_joy_msg_ || !arm) {return 0.0;}
    const double command = gripperTriggerDifference(last_joy_msg_->axes);
    return std::fabs(command) < deadzone_ ? 0.0 : command * arm->gripper_scale;
  }

  void cacheTaskJointState(const sensor_msgs::msg::JointState::SharedPtr & msg)
  {
    if (!msg) {return;}
    const auto received = std::chrono::steady_clock::now();
    for (auto & task : task_nominal_controls_) {
      // A shared topic can interleave vehicle, left-arm and right-arm samples.
      // Unrelated samples must neither replace nor refresh this arm's feedback.
      const bool relevant = std::any_of(task.joints.begin(), task.joints.end(),
        [&msg](const std::string & joint) {
          return std::find(msg->name.begin(), msg->name.end(), joint) != msg->name.end();
        });
      if (relevant) {
        task.joint_state = msg;
        task.joint_state_time = received;
      }
    }
  }

  bool taskJointPositions(const TaskNominalControl & task, std::vector<double> & positions) const
  {
    if (!task.joint_state || std::chrono::duration<double>(std::chrono::steady_clock::now() -
      task.joint_state_time).count() > task_joy_timeout_) {return false;}
    const auto & state = *task.joint_state;
    if (state.header.stamp.sec != 0 || state.header.stamp.nanosec != 0) {
      const double age = (now() - rclcpp::Time(state.header.stamp)).seconds();
      if (age < -0.05 || age > task_joy_timeout_) {return false;}
    }
    positions.clear();
    for (const auto & name : task.joints) {
      const auto found = std::find(state.name.begin(), state.name.end(), name);
      if (found == state.name.end() || std::count(state.name.begin(), state.name.end(), name) != 1) {return false;}
      const auto index = static_cast<size_t>(found - state.name.begin());
      if (index >= state.position.size() || !std::isfinite(state.position[index])) {return false;}
      positions.push_back(state.position[index]);
    }
    return positions.size() == task.joints.size();
  }

  void publishTaskNominal(TaskNominalControl & task, const std::vector<double> & velocity)
  {
    if (task.joints.empty() || task.target.size() != task.joints.size() ||
      velocity.size() != task.joints.size()) {return;}
    sensor_msgs::msg::JointState command;
    command.header.stamp = now();
    command.name = task.joints;
    command.position = task.target;
    command.velocity = velocity;
    task.publisher->publish(command);
    task.moving = std::any_of(velocity.begin(), velocity.end(), [](double v) {return v != 0.0;});
  }

  void stopTaskNominals()
  {
    for (auto & task : task_nominal_controls_) {
      if (!task.moving) {continue;}
      std::vector<double> measured;
      if (taskJointPositions(task, measured)) {task.target = measured;}
      publishTaskNominal(task, std::vector<double>(task.joints.size(), 0.0));
    }
  }

  void publishTaskNominalJoystick()
  {
    auto & task = task_nominal_controls_.at(static_cast<size_t>(task_selected_nominal_));
    std::vector<double> measured;
    if (!task.enabled || !joystickIsFresh()) {
      stopTaskNominals(); publishTaskGripperCommands(0.0); return;
    }
    if (!taskJointPositions(task, measured)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Manual control of '%s' blocked: waiting for complete, finite and recent joint positions on '%s'",
        task.id.c_str(), task_joint_state_sub_->get_topic_name());
      stopTaskNominals(); publishTaskGripperCommands(0.0); return;
    }
    const auto velocity = jointVelocities(arms_.at(static_cast<size_t>(task_selected_nominal_)), *last_joy_msg_);
    if (velocity.empty()) {
      stopTaskNominals(); publishTaskGripperCommands(0.0); return;
    }
    const bool moving = std::any_of(velocity.begin(), velocity.end(), [](double v) {return v != 0.0;});
    // Refresh the measured target while moving, then capture it once on release.
    // Idle cycles must not resend the preset or overwrite a retained target.
    if (moving || task.moving) {
      task.target = measured;
      publishTaskNominal(task, velocity);
    }
    publishTaskGripperCommands(taskGripperVelocity());
  }

  void requestTaskRollPitchToggle()
  {
    if (!task_session_active_ || task_transition_in_progress_ || switch_in_progress_) {return;}
    task_transition_in_progress_ = true;
    zeroAllTaskCommands();
    const bool allow = !task_allow_roll_pitch_;
    taskCall(allow ? task_stabilize_enable_client_ : task_stabilize_disable_client_,
      std::make_shared<std_srvs::srv::Trigger::Request>(),
      [this, allow](std_srvs::srv::Trigger::Response::SharedPtr response) {
        if (response && response->success) {task_allow_roll_pitch_ = allow;}
        else {RCLCPP_ERROR(get_logger(), "Stabilize roll/pitch permission request failed");}
        finishTaskTransition();
      });
  }

  void selectTaskNominal(size_t index)
  {
    const auto previous_arm = task_gripper_selection_;
    const auto arm = static_cast<ArmSelection>(index);
    applyTaskControllerStates(true, taskGripperControllerStates(arm),
      [this, index, arm, previous_arm](bool ok) {
        if (ok) {
          task_selected_pose_.clear();
          task_selected_nominal_ = static_cast<int>(index);
          task_gripper_selection_ = arm;
          joint_group_ = 0;
          finishTaskTransition();
          return;
        }
        RCLCPP_ERROR(get_logger(), "Nominal gripper switch failed; restoring previous selection");
        applyTaskControllerStates(true, taskGripperControllerStates(previous_arm),
          [this](bool restored) {
            if (!restored) {
              task_selected_pose_.clear(); task_selected_nominal_ = -1;
              task_gripper_selection_ = ArmSelection::None;
            }
            finishTaskTransition();
          });
      });
  }

  void requestTaskNominalToggle(size_t index)
  {
    if (index >= task_nominal_controls_.size()) {return;}
    if (!task_session_active_ || task_transition_in_progress_ || switch_in_progress_) {return;}
    auto & task = task_nominal_controls_.at(index);
    const bool enable = !task.enabled;
    task_transition_in_progress_ = true;
    zeroAllTaskCommands();
    auto change_state = [this, index, enable](bool confirmed) {
      if (!confirmed) {finishTaskTransition(); return;}
      auto request = std::make_shared<TaskEnabledSrv::Request>();
      request->task_id = task_nominal_controls_[index].id;
      request->enabled = enable;
      taskCall(task_enabled_client_, request,
        [this, index, enable](TaskEnabledSrv::Response::SharedPtr response) {
          if (!response || !response->success) {
            RCLCPP_ERROR(get_logger(), "Nominal enable/disable failed"); finishTaskTransition(); return;
          }
          task_nominal_controls_[index].enabled = enable;
          if (enable) {selectTaskNominal(index); return;}
          if (task_selected_nominal_ == static_cast<int>(index)) {
            task_selected_nominal_ = -1;
            task_selected_pose_.clear();
            applyTaskControllerStates(true, taskGripperControllerStates(ArmSelection::None),
              [this](bool ok) {
                if (ok) {task_gripper_selection_ = ArmSelection::None;}
                else {RCLCPP_ERROR(get_logger(), "Failed to stop nominal gripper; zero maintained");}
                finishTaskTransition();
              });
          } else {finishTaskTransition();}
        });
    };
    if (!enable) {change_state(true); return;}
    task.target = task.initial_target;
    task_nominal_restore_index_ = static_cast<int>(index);
    task_nominal_restore_deadline_ = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(
        get_parameter("task_priority_controller.service_timeout").as_double()));
    task_nominal_restore_done_ = change_state;
    publishTaskNominal(task, std::vector<double>(task.joints.size(), 0.0));
  }

  void processTaskManualButtons(const JoyMsg & msg, bool rb, bool lb, bool x, bool b)
  {
    const bool roll_pitch = rb && !lb && hatState(readAxis(msg.axes, hat_vertical_axis_)) > 0;
    const bool nominal_x = x && !b && !rb && !lb;
    const bool nominal_b = b && !x && !rb && !lb;
    if (roll_pitch && !last_task_roll_pitch_combo_) {requestTaskRollPitchToggle();}
    if (nominal_x && !last_task_nominal_x_) {requestTaskNominalToggle(0);}
    if (nominal_b && !last_task_nominal_b_) {requestTaskNominalToggle(1);}
    last_task_roll_pitch_combo_ = roll_pitch;
    last_task_nominal_x_ = nominal_x;
    last_task_nominal_b_ = nominal_b;
  }

  void selectTaskPose(size_t index)
  {
    const auto & task = task_pose_controls_.at(index);
    const auto arm = taskPoseArm(index);
    if (!task.enabled || (task_selected_pose_ == task.id && task_gripper_selection_ == arm)) {
      finishTaskTransition();
      return;
    }
    task_transition_in_progress_ = true;
    publishTaskZero(task_stabilize_control_);
    stopTaskNominals();
    for (auto & previous : task_pose_controls_) {
      if (previous.id == task_selected_pose_) {publishTaskZero(previous);}
    }
    publishTaskGripperCommands(0.0);
    const auto previous_arm = task_gripper_selection_;
    applyTaskControllerStates(true, taskGripperControllerStates(arm),
      [this, index, arm, previous_arm](bool ok) {
        if (ok) {
          task_selected_pose_ = task_pose_controls_.at(index).id;
          task_selected_nominal_ = -1;
          task_gripper_selection_ = arm;
          RCLCPP_INFO(get_logger(), "Joystick feedforward selected for '%s'; gripper: %s",
            task_selected_pose_.c_str(), getArmSelectionLabel(arm).c_str());
          finishTaskTransition();
          return;
        }
        RCLCPP_ERROR(get_logger(), "Gripper controller switch failed; preserving previous task selection");
        publishTaskGripperCommands(0.0);
        applyTaskControllerStates(true, taskGripperControllerStates(previous_arm),
          [this](bool restored) {
            if (!restored) {
              task_selected_pose_.clear();
              task_selected_nominal_ = -1;
              task_gripper_selection_ = ArmSelection::None;
              publishTaskGripperCommands(0.0);
              RCLCPP_ERROR(get_logger(), "Gripper state restoration failed; joystick selection cleared");
            }
            finishTaskTransition();
          });
      });
  }

  void requestTaskPoseState(size_t index, bool enable)
  {
    if (!task_session_active_ || task_transition_in_progress_ || switch_in_progress_) {return;}
    auto & task = task_pose_controls_.at(index);
    if (enable && task.enabled) {
      // Selecting an already enabled task must not reinitialize its pose goal.
      selectTaskPose(index);
      return;
    }
    if (!enable && !task.enabled) {return;}
    if (enable && !taskPoseAvailable(task)) {
      RCLCPP_WARN(get_logger(), "Cannot enable '%s': current pose unavailable", task.id.c_str());
      return;
    }
    task_transition_in_progress_ = true;
    publishTaskZero(task_stabilize_control_);
    stopTaskNominals();
    publishTaskGripperCommands(0.0);
    // The command timer pauses during a service request, so clear its latched
    // velocity until the response arrives, without changing the selected topic.
    for (auto & control : task_pose_controls_) {
      if (control.id == task_selected_pose_) {publishTaskZero(control);}
    }
    publishTaskZero(task);
    auto request = std::make_shared<TaskEnabledSrv::Request>();
    request->task_id = task.id;
    request->enabled = enable;
    taskCall(task_enabled_client_, request,
      [this, index, enable](TaskEnabledSrv::Response::SharedPtr response) {
        if (response && response->success) {
          auto & task = task_pose_controls_[index];
          task.enabled = enable;
          RCLCPP_INFO(get_logger(), "Pose task '%s' %s", task.id.c_str(), enable ? "enabled" : "disabled");
          if (enable) {
            selectTaskPose(index);
            return;
          }
          if (task_selected_pose_ == task.id) {
            task_selected_pose_.clear();
            publishTaskGripperCommands(0.0);
            applyTaskControllerStates(true, taskGripperControllerStates(ArmSelection::None),
              [this](bool ok) {
                if (ok) {task_gripper_selection_ = ArmSelection::None;}
                else {RCLCPP_ERROR(get_logger(), "Failed to deactivate gripper; zero command maintained");}
                finishTaskTransition();
              });
            return;
          }
        } else {RCLCPP_ERROR(get_logger(), "Pose task state request failed");}
        finishTaskTransition();
      });
  }

  void resetTaskPoseSelectionEdges()
  {
    last_task_enable_hat_horizontal_state_ = 0;
    last_task_enable_hat_vertical_state_ = 0;
    last_task_disable_hat_horizontal_state_ = 0;
    last_task_disable_hat_vertical_state_ = 0;
    last_task_roll_pitch_combo_ = false;
    last_task_nominal_x_ = false;
    last_task_nominal_b_ = false;
  }

  void processTaskPoseCombination(int horizontal, int vertical, bool enable,
    int & last_horizontal, int & last_vertical)
  {
    if (horizontal != last_horizontal) {
      if (horizontal > 0) {requestTaskPoseState(0, enable);}
      else if (horizontal < 0 && arms_.size() == 2) {requestTaskPoseState(1, enable);}
    }
    if (vertical != last_vertical && vertical < 0) {
      requestTaskPoseState(task_pose_controls_.size() - 1, enable);
    }
    last_horizontal = horizontal;
    last_vertical = vertical;
  }

  void processTaskPoseSelection(const JoyMsg & msg, bool rb, bool lb)
  {
    const int horizontal = hatState(readAxis(msg.axes, hat_horizontal_axis_));
    const int vertical = hatState(readAxis(msg.axes, hat_vertical_axis_));
    // Independent edges allow changing RB to LB while keeping the hat held.
    // Pressing both modifiers at once performs neither action.
    processTaskPoseCombination(rb && !lb ? horizontal : 0, rb && !lb ? vertical : 0, true,
      last_task_enable_hat_horizontal_state_, last_task_enable_hat_vertical_state_);
    processTaskPoseCombination(lb && !rb ? horizontal : 0, lb && !rb ? vertical : 0, false,
      last_task_disable_hat_horizontal_state_, last_task_disable_hat_vertical_state_);
  }

  static int hatState(double value) {return value > 0.5 ? 1 : (value < -0.5 ? -1 : 0);}

  void taskPriorityTimerCallback()
  {
    if (task_nominal_restore_done_ && std::chrono::steady_clock::now() >= task_nominal_restore_deadline_) {
      auto done = std::move(task_nominal_restore_done_);
      task_nominal_restore_done_ = {};
      RCLCPP_ERROR(get_logger(), "Nominal target confirmation timed out");
      done(false);
    }
    if (task_operation_failure_ && std::chrono::steady_clock::now() >= task_operation_deadline_) {
      auto failure = std::move(task_operation_failure_);
      task_operation_failure_ = {};
      ++task_operation_;
      switch_in_progress_ = false;
      RCLCPP_ERROR(get_logger(), "Task priority service request timed out");
      failure();
    }
    if (task_exit_requested_ && !switch_in_progress_ && !task_transition_in_progress_) {
      task_exit_requested_ = false;
      requestTaskPriorityExit();
    }
    if (!task_session_active_ || !task_owns_vehicle_ || task_transition_in_progress_ ||
      teleop_mode_ != TeleopMode::Arm || (task_selected_pose_.empty() && task_selected_nominal_ < 0)) {
      if (task_session_active_ || task_gripper_selection_ != ArmSelection::None) {
        publishTaskGripperCommands(0.0);
        publishTaskZero(task_stabilize_control_);
        stopTaskNominals();
      }
      return;
    }
    if (task_selected_nominal_ >= 0) {
      publishTaskZero(task_stabilize_control_);
      publishTaskNominalJoystick();
      return;
    }
    for (auto & task : task_pose_controls_) {
      if (task.id != task_selected_pose_) {continue;}
      TwistStampedMsg command;
      TwistStampedMsg stabilize_command;
      // Zero stamp asks TF for the latest available reference orientation.
      command.header.frame_id = task_command_frame_;
      stabilize_command.header.frame_id = task_command_frame_;
      double gripper_velocity = 0.0;
      if (joystickIsFresh() && taskPoseAvailable(task)) {
        gripper_velocity = taskGripperVelocity();
        const bool lb = isValidButtonIndex(last_joy_msg_->buttons, lb_button_) &&
          last_joy_msg_->buttons[static_cast<size_t>(lb_button_)] != 0;
        if (lb) {
          command.twist.angular.x = readAxis(last_joy_msg_->axes, roll_axis_) * roll_scale_;
          command.twist.angular.y = readAxis(last_joy_msg_->axes, pitch_axis_) * pitch_scale_;
          if (task.id != task_pose_controls_.back().id) {
            command.twist.angular.y = -command.twist.angular.y;
          }
        } else {
          command.twist.linear.x = readAxis(last_joy_msg_->axes, surge_axis_) * surge_scale_;
          command.twist.linear.y = readAxis(last_joy_msg_->axes, sway_axis_) * sway_scale_;
          command.twist.linear.z = -readAxis(last_joy_msg_->axes, heave_axis_) * heave_scale_;
          command.twist.angular.z = readAxis(last_joy_msg_->axes, yaw_axis_) * yaw_scale_;
        }
      }
      command.twist.linear.x *= task_feedforward_linear_gain_;
      command.twist.linear.y *= task_feedforward_linear_gain_;
      command.twist.linear.z *= task_feedforward_linear_gain_;
      command.twist.angular.x *= task_feedforward_angular_gain_;
      command.twist.angular.y *= task_feedforward_angular_gain_;
      command.twist.angular.z *= task_feedforward_angular_gain_;
      if (task.id == task_pose_controls_.back().id) {
        stabilize_command.twist.angular.x = command.twist.angular.x;
        stabilize_command.twist.angular.y = command.twist.angular.y;
        command.twist.angular.x = 0.0;
        command.twist.angular.y = 0.0;
      }
      task.publisher->publish(command);
      task_stabilize_control_.publisher->publish(stabilize_command);
      publishTaskGripperCommands(gripper_velocity);
    }
  }

  bool isControllerActive(
    const ControllerStateMap & controller_states,
    const std::string & controller_name) const
  {
    const auto iterator = controller_states.find(controller_name);
    return iterator != controller_states.end() && iterator->second == "active";
  }

  void syncAuvControllerStates(const ControllerStateMap & controller_states)
  {
    body_force_enabled_ = isControllerActive(controller_states, body_force_controller_name_);
    body_velocity_enabled_ = isControllerActive(controller_states, body_velocity_controller_name_);
    position_hold_enabled_ = isControllerActive(controller_states, position_hold_controller_name_);
    stabilize_enabled_ = isControllerActive(controller_states, stabilize_controller_name_);
    depth_hold_enabled_ = isControllerActive(controller_states, depth_hold_controller_name_);
  }

  void requestControllerStates(
    std::function<void(const ControllerStateMap &)> response_callback,
    const char * busy_message)
  {
    if (switch_in_progress_) {
      RCLCPP_WARN(get_logger(), "%s", busy_message);
      return;
    }
    if (task_session_active_ || task_transition_in_progress_) {
      requestTaskPriorityExit();
      return;
    }
    // A vehicle without arms has no second manager.
    if (!arm_list_controllers_client_->wait_for_service(std::chrono::milliseconds(200))) {
      if (task_owns_vehicle_) {
        RCLCPP_ERROR(get_logger(), "Cannot take manual control while the arm manager is unavailable");
        return;
      }
      requestVehicleControllerStates(response_callback, busy_message);
      return;
    }
    switch_in_progress_ = true;
    arm_list_controllers_client_->async_send_request(
      std::make_shared<ListControllersSrv::Request>(),
      [this, response_callback, busy_message](rclcpp::Client<ListControllersSrv>::SharedFuture future) {
        switch_in_progress_ = false;
        bool active = false;
        for (const auto & controller : future.get()->controller) {
          if (controller.name == task_priority_controller_name_) {
            active = controller.state == "active";
          }
        }
        task_owns_vehicle_ = active;
        if (!active) {
          requestVehicleControllerStates(response_callback, busy_message);
          return;
        }
        sendSwitchRequest(arm_switch_controller_client_, arm_controller_switch_service_,
          {}, {task_priority_controller_name_},
          [this, response_callback, busy_message](rclcpp::Client<SwitchControllerSrv>::SharedFuture stopped) {
            if (!stopped.get()->ok) {
              RCLCPP_ERROR(get_logger(), "Failed to stop task priority before manual vehicle control");
              return;
            }
            task_owns_vehicle_ = false;
            requestVehicleControllerStates(response_callback, busy_message);
          });
      });
  }

  void requestVehicleControllerStates(
    std::function<void(const ControllerStateMap &)> response_callback,
    const char * busy_message)
  {
    if (switch_in_progress_) {
      RCLCPP_WARN(get_logger(), "%s", busy_message);
      return;
    }

    if (!list_controllers_client_->wait_for_service(std::chrono::milliseconds(200))) {
      RCLCPP_WARN(
        get_logger(),
        "Controller list service '%s' is not available.",
        controller_list_service_.c_str());
      return;
    }

    switch_in_progress_ = true;
    auto request = std::make_shared<ListControllersSrv::Request>();
    const auto future = list_controllers_client_->async_send_request(
      request,
      [this, response_callback](rclcpp::Client<ListControllersSrv>::SharedFuture future_response)
      {
        switch_in_progress_ = false;

        ControllerStateMap controller_states;
        for (const auto & controller : future_response.get()->controller) {
          controller_states[controller.name] = controller.state;
        }

        syncAuvControllerStates(controller_states);
        response_callback(controller_states);
      });

    (void)future;
  }

  void deduplicateControllers(std::vector<std::string> & controller_names) const
  {
    std::sort(controller_names.begin(), controller_names.end());
    controller_names.erase(
      std::unique(controller_names.begin(), controller_names.end()),
      controller_names.end());
  }

  void requestStabilizeToggle()
  {
    requestControllerStates(
      [this](const ControllerStateMap & controller_states)
      {
        requestStabilizeState(
          !isControllerActive(controller_states, stabilize_controller_name_),
          controller_states);
      },
      "Ignoring toggle request because a controller query is already in progress.");
  }

  void requestStabilizeState(bool enable, const ControllerStateMap & controller_states)
  {
    std::vector<std::string> activate_controllers;
    std::vector<std::string> deactivate_controllers;

    if (enable) {
      if (!isControllerActive(controller_states, body_force_controller_name_)) {
        activate_controllers.push_back(body_force_controller_name_);
      }
      if (isControllerActive(controller_states, body_velocity_controller_name_)) {
        deactivate_controllers.push_back(body_velocity_controller_name_);
      }
      if (isControllerActive(controller_states, position_hold_controller_name_)) {
        deactivate_controllers.push_back(position_hold_controller_name_);
        deactivate_controllers.push_back(body_velocity_controller_name_);
      }
      if (isControllerActive(controller_states, depth_hold_controller_name_)) {
        deactivate_controllers.push_back(depth_hold_controller_name_);
      }
      if (!isControllerActive(controller_states, stabilize_controller_name_)) {
        activate_controllers.push_back(stabilize_controller_name_);
      }
    } else {
      if (isControllerActive(controller_states, body_velocity_controller_name_)) {
        deactivate_controllers.push_back(body_velocity_controller_name_);
      }
      if (isControllerActive(controller_states, stabilize_controller_name_)) {
        deactivate_controllers.push_back(stabilize_controller_name_);
      }
    }

    deduplicateControllers(activate_controllers);
    deduplicateControllers(deactivate_controllers);

    if (activate_controllers.empty() && deactivate_controllers.empty()) {
      syncAuvControllerStates(controller_states);
      RCLCPP_INFO(
        get_logger(),
        "Controller '%s' already matches the requested state.",
        stabilize_controller_name_.c_str());
      return;
    }

    sendSwitchRequest(
      switch_controller_client_,
      controller_switch_service_,
      activate_controllers,
      deactivate_controllers,
      [this, enable](rclcpp::Client<SwitchControllerSrv>::SharedFuture future_response)
      {
        const auto response = future_response.get();
        if (!response->ok) {
          RCLCPP_ERROR(
            get_logger(),
            "Failed to %s controller '%s'.",
            enable ? "activate" : "deactivate",
            stabilize_controller_name_.c_str());
          return;
        }

        if (enable) {
          body_force_enabled_ = true;
          body_velocity_enabled_ = false;
          position_hold_enabled_ = false;
          depth_hold_enabled_ = false;
          updateWrenchPublisher(stabilize_feedforward_topic_);
        } else {
          body_velocity_enabled_ = false;
        }
        stabilize_enabled_ = enable;
        RCLCPP_INFO(
          get_logger(),
          "Controller '%s' %s.",
          stabilize_controller_name_.c_str(),
          stabilize_enabled_ ? "activated" : "deactivated");

        if (!stabilize_enabled_) {
          publishZeroFeedforward();
        }
      });
  }

  void requestDepthHoldToggle()
  {
    requestControllerStates(
      [this](const ControllerStateMap & controller_states)
      {
        requestDepthHoldState(
          !isControllerActive(controller_states, depth_hold_controller_name_),
          controller_states);
      },
      "Ignoring toggle request because a controller query is already in progress.");
  }

  void requestDepthHoldState(bool enable, const ControllerStateMap & controller_states)
  {
    std::vector<std::string> activate_controllers;
    std::vector<std::string> deactivate_controllers;

    if (enable) {
      if (!isControllerActive(controller_states, body_force_controller_name_)) {
        activate_controllers.push_back(body_force_controller_name_);
      }
      if (isControllerActive(controller_states, body_velocity_controller_name_)) {
        deactivate_controllers.push_back(body_velocity_controller_name_);
      }
      if (isControllerActive(controller_states, position_hold_controller_name_)) {
        deactivate_controllers.push_back(position_hold_controller_name_);
        deactivate_controllers.push_back(body_velocity_controller_name_);
      }
      if (isControllerActive(controller_states, stabilize_controller_name_)) {
        deactivate_controllers.push_back(stabilize_controller_name_);
      }
      if (!isControllerActive(controller_states, depth_hold_controller_name_)) {
        activate_controllers.push_back(depth_hold_controller_name_);
      }
    } else {
      if (isControllerActive(controller_states, depth_hold_controller_name_)) {
        deactivate_controllers.push_back(depth_hold_controller_name_);
      }
    }

    deduplicateControllers(activate_controllers);
    deduplicateControllers(deactivate_controllers);

    if (activate_controllers.empty() && deactivate_controllers.empty()) {
      syncAuvControllerStates(controller_states);
      RCLCPP_INFO(
        get_logger(),
        "Controller '%s' already matches the requested state.",
        depth_hold_controller_name_.c_str());
      return;
    }

    sendSwitchRequest(
      switch_controller_client_,
      controller_switch_service_,
      activate_controllers,
      deactivate_controllers,
      [this, enable](rclcpp::Client<SwitchControllerSrv>::SharedFuture future_response)
      {
        const auto response = future_response.get();
        if (!response->ok) {
          RCLCPP_ERROR(
            get_logger(),
            "Failed to %s controller '%s'.",
            enable ? "activate" : "deactivate",
            depth_hold_controller_name_.c_str());
          return;
        }

        if (enable) {
          body_force_enabled_ = true;
          body_velocity_enabled_ = false;
          position_hold_enabled_ = false;
          stabilize_enabled_ = false;
          updateWrenchPublisher(depth_hold_feedforward_topic_);
        }
        depth_hold_enabled_ = enable;
        RCLCPP_INFO(
          get_logger(),
          "Controller '%s' %s.",
          depth_hold_controller_name_.c_str(),
          depth_hold_enabled_ ? "activated" : "deactivated");

        if (!depth_hold_enabled_) {
          publishZeroFeedforward();
          updateWrenchPublisher(stabilize_feedforward_topic_);
        }
      });
  }

  void requestBodyVelocityToggle()
  {
    requestControllerStates(
      [this](const ControllerStateMap & controller_states)
      {
        requestBodyVelocityState(
          !isControllerActive(controller_states, body_velocity_controller_name_),
          controller_states);
      },
      "Ignoring toggle request because a controller query is already in progress.");
  }

  void requestBodyVelocityState(bool enable, const ControllerStateMap & controller_states)
  {
    std::vector<std::string> activate_controllers;
    std::vector<std::string> deactivate_controllers;

    if (enable) {
      if (!isControllerActive(controller_states, body_force_controller_name_)) {
        activate_controllers.push_back(body_force_controller_name_);
      }
      if (isControllerActive(controller_states, position_hold_controller_name_)) {
        deactivate_controllers.push_back(position_hold_controller_name_);
      }
      if (!isControllerActive(controller_states, position_hold_controller_name_) &&
        !isControllerActive(controller_states, body_velocity_controller_name_))
      {
        activate_controllers.push_back(body_velocity_controller_name_);
      }
      if (isControllerActive(controller_states, stabilize_controller_name_)) {
        deactivate_controllers.push_back(stabilize_controller_name_);
      }
      if (!isControllerActive(controller_states, depth_hold_controller_name_)) {
        activate_controllers.push_back(depth_hold_controller_name_);
      }
    } else {
      if (isControllerActive(controller_states, body_velocity_controller_name_)) {
        deactivate_controllers.push_back(body_velocity_controller_name_);
      }
    }

    deduplicateControllers(activate_controllers);
    deduplicateControllers(deactivate_controllers);

    if (activate_controllers.empty() && deactivate_controllers.empty()) {
      syncAuvControllerStates(controller_states);
      RCLCPP_INFO(
        get_logger(),
        "Controller '%s' already matches the requested state.",
        body_velocity_controller_name_.c_str());
      return;
    }

    sendSwitchRequest(
      switch_controller_client_,
      controller_switch_service_,
      activate_controllers,
      deactivate_controllers,
      [this, enable](rclcpp::Client<SwitchControllerSrv>::SharedFuture future_response)
      {
        const auto response = future_response.get();
        if (!response->ok) {
          RCLCPP_ERROR(
            get_logger(),
            "Failed to %s controller '%s'.",
            enable ? "activate" : "deactivate",
            body_velocity_controller_name_.c_str());
          return;
        }

        if (enable) {
          body_force_enabled_ = true;
          stabilize_enabled_ = false;
          position_hold_enabled_ = false;
          depth_hold_enabled_ = true;
          updateTwistPublisher(body_velocity_setpoint_topic_);
        }
        body_velocity_enabled_ = enable;
        RCLCPP_INFO(
          get_logger(),
          "Controller '%s' %s.",
          body_velocity_controller_name_.c_str(),
          body_velocity_enabled_ ? "activated" : "deactivated");

        if (!body_velocity_enabled_) {
          publishZeroFeedforward();
          depth_hold_enabled_ = true;
          updateWrenchPublisher(depth_hold_feedforward_topic_);
        }
      });
  }

  void requestPositionHoldToggle()
  {
    requestControllerStates(
      [this](const ControllerStateMap & controller_states)
      {
        requestPositionHoldState(
          !isControllerActive(controller_states, position_hold_controller_name_),
          controller_states);
      },
      "Ignoring toggle request because a controller query is already in progress.");
  }

  void requestPositionHoldState(bool enable, const ControllerStateMap & controller_states)
  {
    std::vector<std::string> activate_controllers;
    std::vector<std::string> deactivate_controllers;

    if (enable) {
      if (!isControllerActive(controller_states, body_force_controller_name_)) {
        activate_controllers.push_back(body_force_controller_name_);
      }
      if (isControllerActive(controller_states, stabilize_controller_name_)) {
        deactivate_controllers.push_back(stabilize_controller_name_);
      }
      if (!isControllerActive(controller_states, depth_hold_controller_name_)) {
        activate_controllers.push_back(depth_hold_controller_name_);
      }
      if (!isControllerActive(controller_states, body_velocity_controller_name_)) {
        activate_controllers.push_back(body_velocity_controller_name_);
      }
      if (!isControllerActive(controller_states, position_hold_controller_name_)) {
        activate_controllers.push_back(position_hold_controller_name_);
      }
    } else {
      if (isControllerActive(controller_states, position_hold_controller_name_)) {
        deactivate_controllers.push_back(position_hold_controller_name_);
      }
      if (isControllerActive(controller_states, body_velocity_controller_name_)) {
        deactivate_controllers.push_back(body_velocity_controller_name_);
      }
    }

    deduplicateControllers(activate_controllers);
    deduplicateControllers(deactivate_controllers);

    if (activate_controllers.empty() && deactivate_controllers.empty()) {
      syncAuvControllerStates(controller_states);
      RCLCPP_INFO(
        get_logger(),
        "Controller '%s' already matches the requested state.",
        position_hold_controller_name_.c_str());
      return;
    }

    sendSwitchRequest(
      switch_controller_client_,
      controller_switch_service_,
      activate_controllers,
      deactivate_controllers,
      [this, enable](rclcpp::Client<SwitchControllerSrv>::SharedFuture future_response)
      {
        const auto response = future_response.get();
        if (!response->ok) {
          RCLCPP_ERROR(
            get_logger(),
            "Failed to %s controller '%s'.",
            enable ? "activate" : "deactivate",
            position_hold_controller_name_.c_str());
          return;
        }

        if (enable) {
          body_force_enabled_ = true;
          body_velocity_enabled_ = false;
          stabilize_enabled_ = false;
          depth_hold_enabled_ = true;
          position_hold_enabled_ = true;
          updateTwistPublisher(position_hold_feedforward_topic_);
        } else {
          position_hold_enabled_ = false;
          publishZeroFeedforward();
          depth_hold_enabled_ = true;
          updateWrenchPublisher(depth_hold_feedforward_topic_);
        }

        RCLCPP_INFO(
          get_logger(),
          "Controller '%s' %s.",
          position_hold_controller_name_.c_str(),
          position_hold_enabled_ ? "activated" : "deactivated");
      });
  }

  void requestBodyForceToggle()
  {
    requestControllerStates(
      [this](const ControllerStateMap & controller_states)
      {
        requestBodyForceState(
          !isControllerActive(controller_states, body_force_controller_name_),
          controller_states);
      },
      "Ignoring toggle request because a controller query is already in progress.");
  }

  void requestBodyForceState(bool enable, const ControllerStateMap & controller_states)
  {
    std::vector<std::string> activate_controllers;
    std::vector<std::string> deactivate_controllers;

    if (enable) {
      if (!isControllerActive(controller_states, body_force_controller_name_)) {
        activate_controllers.push_back(body_force_controller_name_);
      }
    } else {
      if (isControllerActive(controller_states, body_velocity_controller_name_)) {
        deactivate_controllers.push_back(body_velocity_controller_name_);
      }
      if (isControllerActive(controller_states, position_hold_controller_name_)) {
        deactivate_controllers.push_back(position_hold_controller_name_);
        deactivate_controllers.push_back(body_velocity_controller_name_);
      }
      if (isControllerActive(controller_states, stabilize_controller_name_)) {
        deactivate_controllers.push_back(stabilize_controller_name_);
      }
      if (isControllerActive(controller_states, depth_hold_controller_name_)) {
        deactivate_controllers.push_back(depth_hold_controller_name_);
      }
      if (isControllerActive(controller_states, body_force_controller_name_)) {
        deactivate_controllers.push_back(body_force_controller_name_);
      }
    }

    deduplicateControllers(activate_controllers);
    deduplicateControllers(deactivate_controllers);

    if (activate_controllers.empty() && deactivate_controllers.empty()) {
      syncAuvControllerStates(controller_states);
      RCLCPP_INFO(
        get_logger(),
        "Controller '%s' already matches the requested state.",
        body_force_controller_name_.c_str());
      return;
    }

    sendSwitchRequest(
      switch_controller_client_,
      controller_switch_service_,
      activate_controllers,
      deactivate_controllers,
      [this, enable](rclcpp::Client<SwitchControllerSrv>::SharedFuture future_response)
      {
        const auto response = future_response.get();
        if (!response->ok) {
          RCLCPP_ERROR(
            get_logger(),
            "Failed to %s controller '%s'.",
            enable ? "activate" : "deactivate",
            body_force_controller_name_.c_str());
          return;
        }

        body_force_enabled_ = enable;
        if (!enable) {
          body_velocity_enabled_ = false;
          position_hold_enabled_ = false;
          stabilize_enabled_ = false;
          depth_hold_enabled_ = false;
          publishZeroFeedforward();
          updateWrenchPublisher(stabilize_feedforward_topic_);
        }

        RCLCPP_INFO(
          get_logger(),
          "Controller '%s' %s.",
          body_force_controller_name_.c_str(),
          body_force_enabled_ ? "activated" : "deactivated");
      });
  }

  void sendSwitchRequest(
    const rclcpp::Client<SwitchControllerSrv>::SharedPtr & switch_controller_client,
    const std::string & controller_switch_service,
    const std::vector<std::string> & activate_controllers,
    const std::vector<std::string> & deactivate_controllers,
    std::function<void(rclcpp::Client<SwitchControllerSrv>::SharedFuture)> response_callback,
    bool activate_asap = true,
    int timeout_seconds = 2)
  {
    if (switch_in_progress_) {
      RCLCPP_WARN(get_logger(), "Ignoring toggle request because a switch is already in progress.");
      return;
    }

    if (!switch_controller_client->wait_for_service(std::chrono::milliseconds(200))) {
      RCLCPP_WARN(
        get_logger(),
        "Controller switch service '%s' is not available.",
        controller_switch_service.c_str());
      return;
    }

    auto request = std::make_shared<SwitchControllerSrv::Request>();
    request->activate_controllers = activate_controllers;
    request->deactivate_controllers = deactivate_controllers;
    request->strictness = SwitchControllerSrv::Request::STRICT;
    request->activate_asap = activate_asap;
    request->timeout.sec = timeout_seconds;
    request->timeout.nanosec = 0;

    switch_in_progress_ = true;
    const auto future = switch_controller_client->async_send_request(
      request,
      [this, response_callback](rclcpp::Client<SwitchControllerSrv>::SharedFuture future_response)
      {
        switch_in_progress_ = false;
        response_callback(future_response);
      });

    (void)future;
  }

  void processJointGroupSelection(const JoyMsg & msg, bool modifier)
  {
    const int horizontal = hatState(readAxis(msg.axes, hat_horizontal_axis_));
    const int vertical = hatState(readAxis(msg.axes, hat_vertical_axis_));
    const bool changed = horizontal != last_joint_hat_horizontal_ || vertical != last_joint_hat_vertical_;
    last_joint_hat_horizontal_ = horizontal;
    last_joint_hat_vertical_ = vertical;
    if (modifier || !changed || switch_in_progress_ || task_transition_in_progress_) {return;}

    const ArmControl * arm = nullptr;
    if (task_selected_nominal_ >= 0) {
      arm = &arms_[static_cast<size_t>(task_selected_nominal_)];
    } else if (!task_session_active_ && arm_controller_mode_ == ArmControllerMode::Joint) {
      arm = armControl(arm_selection_);
    }
    if (!arm || !arm->joint_modifiers.empty() || (horizontal == 0 && vertical <= 0)) {return;}
    const size_t group = horizontal > 0 ? 0 : (horizontal < 0 ? 2 : 1);
    if (group * arm->joints_per_group < arm->joint_axes.size()) {joint_group_ = group;}
  }

  void processArmControllerSelection(const JoyMsg & msg, bool rb_pressed)
  {
    const int horizontal = rb_pressed ? hatState(readAxis(msg.axes, hat_horizontal_axis_)) : 0;
    if (horizontal != last_hat_horizontal_state_) {
      if (horizontal > 0) {
        requestArmControllerSelection(ArmSelection::Left);
      } else if (horizontal < 0 && arms_.size() == 2) {
        requestArmControllerSelection(ArmSelection::Right);
      }
    }
    last_hat_horizontal_state_ = horizontal;
  }

  void stopManualArmCommands()
  {
    const auto * arm = armControl(arm_selection_);
    if (!arm) {return;}
    if (arm_controller_mode_ == ArmControllerMode::Joint && arm->joint_publisher) {
      Float64MultiArrayMsg command;
      command.data.resize(arm->joint_axes.size(), 0.0);
      arm->joint_publisher->publish(command);
    }
    if (arm_controller_mode_ == ArmControllerMode::Cartesian && arm->cartesian_publisher) {
      TwistStampedMsg command;
      command.header.stamp = now();
      command.header.frame_id = arm->cartesian_frame;
      arm->cartesian_publisher->publish(command);
    }
    if (!getArmGripperControllerName(arm_controller_mode_, *arm).empty()) {
      publishGripperVelocity(*arm, 0.0);
    }
  }

  void requestArmControllerSelection(ArmSelection selection)
  {
    const auto * arm = armControl(selection);
    if (!arm) {return;}
    const auto mode = arm_controller_mode_;
    const auto & target = getArmControllerName(mode, *arm);
    if (target.empty()) {
      RCLCPP_INFO(get_logger(), "No %s controller configured for the %s arm.",
        getArmControllerModeLabel(mode).c_str(), getArmSelectionLabel(selection).c_str());
      return;
    }
    if (task_session_active_ || task_owns_vehicle_ || task_transition_in_progress_) {
      pending_arm_selection_ = selection;
      requestTaskPriorityExit();
      return;
    }
    if (switch_in_progress_) {return;}

    stopManualArmCommands();
    ControllerStateMap desired;
    for (const auto & name : getAllArmControllerNames()) {desired[name] = "inactive";}
    desired[target] = "active";
    const auto & gripper = getArmGripperControllerName(mode, *arm);
    if (!gripper.empty()) {desired[gripper] = "active";}
    applyTaskControllerStates(true, desired, [this, selection, mode](bool ok) {
      if (!ok) {
        RCLCPP_ERROR(get_logger(), "Failed to verify arm controller switch.");
        return;
      }
      if (arm_controller_mode_ != mode) {return;}
      if (arm_selection_ != selection) {joint_group_ = 0;}
      arm_selection_ = selection;
      RCLCPP_INFO(get_logger(), "Active arm controller: %s %s.",
        getArmControllerModeLabel(mode).c_str(), getArmSelectionLabel(selection).c_str());
    });
  }

  void setArmControllerMode(ArmControllerMode mode)
  {
    if (std::none_of(arms_.begin(), arms_.end(),
      [this, mode](const ArmControl & arm) {return !getArmControllerName(mode, arm).empty();})) {
      RCLCPP_INFO(get_logger(), "No %s arm controller configured.", getArmControllerModeLabel(mode).c_str());
      return;
    }
    if (task_session_active_ || task_owns_vehicle_ || task_transition_in_progress_) {
      requestTaskPriorityExit();
    }
    if (arm_controller_mode_ == mode) {return;}

    stopManualArmCommands();
    arm_controller_mode_ = mode;
    arm_selection_ = ArmSelection::None;
    joint_group_ = 0;
    RCLCPP_INFO(get_logger(), "Arm control mode changed to %s.", getArmControllerModeLabel(mode).c_str());
  }

  void setTeleopMode(TeleopMode mode)
  {
    if (teleop_mode_ == mode) {
      return;
    }

    if (mode == TeleopMode::Auv) {
      stopManualArmCommands();
      pending_arm_selection_ = ArmSelection::None;
      requestTaskPriorityExit();
    }
    resetTaskPoseSelectionEdges();
    teleop_mode_ = mode;
    RCLCPP_INFO(
      get_logger(),
      "Teleop mode changed to %s.",
      teleop_mode_ == TeleopMode::Arm ? "arm" : "auv");
  }

  const std::string & getArmControllerName(ArmControllerMode mode, const ArmControl & arm) const
  {
    if (mode == ArmControllerMode::Cartesian) {return arm.cartesian_controller;}
    if (mode == ArmControllerMode::Trajectory) {return arm.trajectory_controller;}
    return arm.forward_velocity_controller;
  }

  const std::string & getArmGripperControllerName(ArmControllerMode mode, const ArmControl & arm) const
  {
    static const std::string none;
    if (mode == ArmControllerMode::Joint ||
      (mode == ArmControllerMode::Trajectory && arm.gripper_in_trajectory)) {
      return arm.gripper_velocity_controller;
    }
    return none;
  }

  std::vector<std::string> getAllArmControllerNames() const
  {
    std::vector<std::string> names{task_priority_controller_name_};
    for (const auto & arm : arms_) {
      for (const auto * name : {&arm.forward_velocity_controller, &arm.forward_position_controller,
        &arm.gripper_velocity_controller, &arm.gripper_position_controller, &arm.trajectory_controller,
        &arm.cartesian_controller}) {
        if (!name->empty()) {names.push_back(*name);}
      }
    }
    return names;
  }

  std::string getArmControllerModeLabel(ArmControllerMode mode) const
  {
    if (mode == ArmControllerMode::Cartesian) {
      return "cartesian";
    }
    if (mode == ArmControllerMode::Trajectory) {
      return "trajectory";
    }
    return "joint";
  }

  std::string getArmSelectionLabel(ArmSelection selection) const
  {
    if (selection == ArmSelection::Left) {
      return "left";
    }
    if (selection == ArmSelection::Right) {
      return "right";
    }
    return "none";
  }

  void processHatCommands(const JoyMsg & msg)
  {
    if (!stabilize_enabled_ && !depth_hold_enabled_) {
      last_hat_vertical_state_ = 0;
      return;
    }

    const double hat_value = readAxis(msg.axes, hat_vertical_axis_);
    int current_hat_vertical_state = 0;
    if (hat_value > 0.5) {
      current_hat_vertical_state = 1;
    } else if (hat_value < -0.5) {
      current_hat_vertical_state = -1;
    }

    if (current_hat_vertical_state != last_hat_vertical_state_) {
      if (current_hat_vertical_state > 0) {
        requestRollPitchService(getActiveEnableRollPitchClient(), "enable");
      } else if (current_hat_vertical_state < 0) {
        requestRollPitchService(getActiveDisableRollPitchClient(), "disable");
      }
    }

    last_hat_vertical_state_ = current_hat_vertical_state;
  }

  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr getActiveEnableRollPitchClient() const
  {
    if (depth_hold_enabled_) {
      return depth_hold_enable_roll_pitch_client_;
    }
    return stabilize_enable_roll_pitch_client_;
  }

  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr getActiveDisableRollPitchClient() const
  {
    if (depth_hold_enabled_) {
      return depth_hold_disable_roll_pitch_client_;
    }
    return stabilize_disable_roll_pitch_client_;
  }

  void requestRollPitchService(
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client,
    const std::string & action_name)
  {
    if (!client->wait_for_service(std::chrono::milliseconds(200))) {
      RCLCPP_WARN(
        get_logger(),
        "Roll/pitch %s service is not available.",
        action_name.c_str());
      return;
    }

    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    const auto future = client->async_send_request(
      request,
      [this, action_name](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future_response)
      {
        const auto response = future_response.get();
        if (!response->success) {
          RCLCPP_WARN(
            get_logger(),
            "Failed to %s roll/pitch: %s",
            action_name.c_str(),
            response->message.c_str());
          return;
        }

        RCLCPP_INFO(
          get_logger(),
          "Roll/pitch %s request accepted.",
          action_name.c_str());
      });

    (void)future;
  }

  double readAxis(const std::vector<float> & axes, int index) const
  {
    if (!isValidAxisIndex(axes, index)) {
      return 0.0;
    }

    const double value = static_cast<double>(axes[static_cast<size_t>(index)]);
    return std::fabs(value) < deadzone_ ? 0.0 : value;
  }

  double readTriggerAxis(const std::vector<float> & axes, int index) const
  {
    if (!isValidAxisIndex(axes, index)) {
      return 0.0;
    }

    const double value = static_cast<double>(axes[static_cast<size_t>(index)]);
    return std::clamp((1.0 - value) * 0.5, 0.0, 1.0);
  }

  bool isValidAxisIndex(const std::vector<float> & axes, int index) const
  {
    return index >= 0 && static_cast<size_t>(index) < axes.size();
  }

  bool isValidButtonIndex(const std::vector<int32_t> & buttons, int index) const
  {
    return index >= 0 && static_cast<size_t>(index) < buttons.size();
  }

  double rate_{20.0};
  double surge_scale_{1.0};
  double sway_scale_{1.0};
  double heave_scale_{1.0};
  double yaw_scale_{1.0};
  double roll_scale_{1.0};
  double pitch_scale_{1.0};
  double deadzone_{0.05};

  int lb_button_{4};
  int rb_button_{5};
  int a_button_{0};
  int b_button_{1};
  int x_button_{2};
  int y_button_{3};
  int left_stick_button_{9};
  int right_stick_button_{10};
  int hat_horizontal_axis_{6};
  int hat_vertical_axis_{7};
  int surge_axis_{4};
  int sway_axis_{3};
  int yaw_axis_{0};
  int heave_axis_{1};
  int roll_axis_{3};
  int pitch_axis_{4};
  int lt_axis_{2};
  int rt_axis_{5};
  int alpha_axis_b_axis_{3};
  int alpha_axis_c_axis_{4};
  int alpha_axis_d_axis_{0};
  int alpha_axis_e_axis_{1};

  bool body_force_enabled_{false};
  bool body_velocity_enabled_{false};
  bool position_hold_enabled_{false};
  bool stabilize_enabled_{false};
  bool depth_hold_enabled_{false};
  bool last_body_velocity_combo_state_{false};
  bool last_position_hold_combo_state_{false};
  bool last_stabilize_combo_state_{false};
  bool last_depth_hold_combo_state_{false};
  bool last_body_force_combo_state_{false};
  bool last_left_stick_button_state_{false};
  bool last_right_stick_button_state_{false};
  bool switch_in_progress_{false};
  bool task_owns_vehicle_{false};
  std::string task_priority_controller_name_;
  bool task_session_active_{false};
  bool task_activation_attempted_{false};
  bool task_transition_in_progress_{false};
  bool task_exit_requested_{false};
  bool task_exiting_{false};
  uint64_t task_operation_{0};
  std::chrono::steady_clock::time_point task_operation_deadline_;
  std::chrono::steady_clock::time_point task_last_joy_time_;
  std::function<void()> task_operation_failure_;
  double task_joy_timeout_{0.5};
  double task_feedforward_linear_gain_{0.2};
  double task_feedforward_angular_gain_{0.2};
  std::string task_command_frame_;
  std::string task_world_frame_;
  std::vector<TaskPoseControl> task_pose_controls_;
  TaskPoseControl task_stabilize_control_;
  std::vector<TaskNominalControl> task_nominal_controls_;
  int task_selected_nominal_ = -1;
  bool task_allow_roll_pitch_ = false;
  bool last_task_roll_pitch_combo_ = false;
  bool last_task_nominal_x_ = false;
  bool last_task_nominal_b_ = false;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr task_stabilize_enable_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr task_stabilize_disable_client_;
  rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr task_parameters_client_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr task_joint_state_sub_;
  std::function<void(bool)> task_nominal_restore_done_;
  int task_nominal_restore_index_ = -1;
  std::chrono::steady_clock::time_point task_nominal_restore_deadline_;
  std::string task_selected_pose_;
  ArmSelection task_gripper_selection_{ArmSelection::None};
  int last_task_enable_hat_horizontal_state_{0};
  int last_task_enable_hat_vertical_state_{0};
  int last_task_disable_hat_horizontal_state_{0};
  int last_task_disable_hat_vertical_state_{0};
  ControllerStateMap task_vehicle_snapshot_;
  ControllerStateMap task_arm_snapshot_;
  ArmSelection pending_arm_selection_{ArmSelection::None};
  rclcpp::Client<TaskEnabledSrv>::SharedPtr task_enabled_client_;
  rclcpp::Client<ConfigureControllerSrv>::SharedPtr task_configure_client_;
  std::unique_ptr<tf2_ros::Buffer> task_tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> task_tf_listener_;
  rclcpp::Publisher<TwistMsg>::SharedPtr task_base_zero_pub_;
  rclcpp::TimerBase::SharedPtr task_timer_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr task_active_sub_;
  int last_hat_horizontal_state_{0};
  int last_hat_vertical_state_{0};

  std::string joy_topic_;
  std::string controller_switch_service_;
  std::string controller_list_service_;
  std::string arm_controller_switch_service_;
  std::string arm_controller_list_service_;
  std::string body_force_controller_name_;
  std::string body_velocity_controller_name_;
  std::string position_hold_controller_name_;
  std::string stabilize_controller_name_;
  std::string depth_hold_controller_name_;
  std::string active_command_topic_;
  std::string body_force_command_topic_;
  std::string body_velocity_setpoint_topic_;
  std::string position_hold_feedforward_topic_;
  std::string stabilize_feedforward_topic_;
  std::string depth_hold_feedforward_topic_;
  std::string stabilize_enable_roll_pitch_service_name_;
  std::string stabilize_disable_roll_pitch_service_name_;
  std::string depth_hold_enable_roll_pitch_service_name_;
  std::string depth_hold_disable_roll_pitch_service_name_;
  double arm_forward_command_rate_{10.0};
  double body_force_feedforward_gain_x_{20.0};
  double body_force_feedforward_gain_y_{20.0};
  double body_force_feedforward_gain_z_{90.0};
  double body_force_feedforward_gain_roll_{20.0};
  double body_force_feedforward_gain_pitch_{20.0};
  double body_force_feedforward_gain_yaw_{1.0};
  double stabilize_feedforward_gain_x_{20.0};
  double stabilize_feedforward_gain_y_{20.0};
  double stabilize_feedforward_gain_z_{90.0};
  double stabilize_feedforward_gain_roll_{20.0};
  double stabilize_feedforward_gain_pitch_{20.0};
  double stabilize_feedforward_gain_yaw_{1.0};
  double depth_hold_feedforward_gain_x_{20.0};
  double depth_hold_feedforward_gain_y_{20.0};
  double depth_hold_feedforward_gain_z_{90.0};
  double depth_hold_feedforward_gain_roll_{20.0};
  double depth_hold_feedforward_gain_pitch_{20.0};
  double depth_hold_feedforward_gain_yaw_{1.0};
  double arm_cartesian_command_rate_{10.0};
  std::vector<ArmControl> arms_;
  size_t joint_group_{0};
  int last_joint_hat_horizontal_{0};
  int last_joint_hat_vertical_{0};

  JoyMsg::SharedPtr last_joy_msg_;
  TeleopMode teleop_mode_{TeleopMode::Auv};
  CommandOutputMode command_output_mode_{CommandOutputMode::None};
  ArmControllerMode arm_controller_mode_{ArmControllerMode::Joint};
  ArmSelection arm_selection_{ArmSelection::None};

  rclcpp::Subscription<JoyMsg>::SharedPtr joy_sub_;
  rclcpp::Publisher<TwistMsg>::SharedPtr twist_command_pub_;
  rclcpp::Publisher<WrenchMsg>::SharedPtr wrench_command_pub_;
  rclcpp::Client<ListControllersSrv>::SharedPtr list_controllers_client_;
  rclcpp::Client<SwitchControllerSrv>::SharedPtr switch_controller_client_;
  rclcpp::Client<ListControllersSrv>::SharedPtr arm_list_controllers_client_;
  rclcpp::Client<SwitchControllerSrv>::SharedPtr arm_switch_controller_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stabilize_enable_roll_pitch_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stabilize_disable_roll_pitch_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr depth_hold_enable_roll_pitch_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr depth_hold_disable_roll_pitch_client_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr arm_forward_timer_;
  rclcpp::TimerBase::SharedPtr arm_cartesian_timer_;
};

#ifndef SURA_TELEOP_NO_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CirtesubTeleop>());
  rclcpp::shutdown();
  return 0;
}

#endif
