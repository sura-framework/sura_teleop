#define SURA_TELEOP_NO_MAIN
#include "../src/cirtesub_teleop.cpp"
#include <gtest/gtest.h>
#include <filesystem>
#include <thread>
#include <limits>

// Fake controller managers exercise real async clients and controller state
// verification; no robot, hardware or controller plugins are needed.
class TaskPriorityTeleopTest : public ::testing::Test
{
protected:
  using States = std::unordered_map<std::string, std::string>;
  using List = controller_manager_msgs::srv::ListControllers;
  using Switch = controller_manager_msgs::srv::SwitchController;
  using Configure = controller_manager_msgs::srv::ConfigureController;
  using Enable = task_priority_kinematic_control::srv::SetTaskEnabled;
  std::shared_ptr<CirtesubTeleop> teleop;
  rclcpp::Node::SharedPtr server;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::vector<rclcpp::ServiceBase::SharedPtr> services;
  States vehicle, arms, original_vehicle, original_arms;
  std::map<std::string, bool> poses;
  int configure_calls{0};
  int pose_calls{0};
  bool fail_task_switch{false};
  bool fail_right_gripper_switch{false};
  bool exit_during_gripper_switch{false};
  int alpha_switch_calls{0};
  bool fail_pose{false};
  bool exit_during_configure{false};
  int depth_enable_calls{0};
  int tilt_enable_calls{0};
  int tilt_disable_calls{0};
  bool fail_depth_enable{false};
  bool fail_tilt_service{false};
  bool confirm_nominal_target{true};
  std::vector<rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr> nominal_subs;
  std::vector<rclcpp::Publisher<task_priority_kinematic_control::msg::TaskState>::SharedPtr> nominal_state_pubs;
  std::vector<sensor_msgs::msg::JointState> nominal_commands = std::vector<sensor_msgs::msg::JointState>(2);
  std::vector<int> nominal_messages{0,0};
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub;

  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  virtual std::string profile() const {return "";}
  virtual bool disableCartesian() const {return false;}

  void SetUp() override
  {
    server = std::make_shared<rclcpp::Node>("task_teleop_fake_managers");
    rclcpp::NodeOptions options;
    const auto config = profile();
    const std::string arm_namespace = config.empty() ? "alpha" : "bravo";
    const auto arm_manager = "/task_priority_teleop_test/" + arm_namespace + "/controller_manager";
    const std::string enable_service = config.empty() ? "/task_priority_teleop_test/set_task_enabled" :
      "/sura/bravo/controller/task_priority/set_task_enabled";
    if (!config.empty()) {
      const auto path = std::filesystem::path(__FILE__).parent_path().parent_path() / "config" / config;
      const std::string configured_manager = "/sura/bravo/controller/controller_manager";
      options.arguments({"--ros-args", "-r", "__node:=sura_teleop", "--params-file", path.string(),
        "-r", configured_manager + "/switch_controller:=" + arm_manager + "/switch_controller",
        "-r", configured_manager + "/list_controllers:=" + arm_manager + "/list_controllers"});
    }
    options.parameter_overrides({
      rclcpp::Parameter("joy_topic", "/task_priority_teleop_test/joy"),
      rclcpp::Parameter("controller_switch_service", "/task_priority_teleop_test/vehicle/controller_manager/switch_controller"),
      rclcpp::Parameter("controller_list_service", "/task_priority_teleop_test/vehicle/controller_manager/list_controllers"),
      rclcpp::Parameter("alpha_controller_switch_service", "/task_priority_teleop_test/alpha/controller_manager/switch_controller"),
      rclcpp::Parameter("alpha_controller_list_service", "/task_priority_teleop_test/alpha/controller_manager/list_controllers"),
      rclcpp::Parameter("task_priority_controller.task_topic_prefix", "/task_priority_teleop_test/tasks"),
      rclcpp::Parameter("task_priority_controller.joint_states_topic", "/task_priority_teleop_test/joint_states"),
      rclcpp::Parameter("depth_hold_controller.enable_roll_pitch_service", "/task_priority_teleop_test/depth_hold/enable_roll_pitch"),
      rclcpp::Parameter("body_force_controller.command_topic", "/task_priority_teleop_test/body_force"),
      rclcpp::Parameter("body_velocity_controller.setpoint_topic", "/task_priority_teleop_test/vehicle/setpoint"),
      rclcpp::Parameter("position_hold_controller.feedforward_topic", "/task_priority_teleop_test/position_hold"),
      rclcpp::Parameter("stabilize_controller.feedforward_topic", "/task_priority_teleop_test/stabilize"),
      rclcpp::Parameter("depth_hold_controller.feedforward_topic", "/task_priority_teleop_test/depth_hold"),
      rclcpp::Parameter("alpha_left_gripper_velocity_controller.command_topic", "/task_priority_teleop_test/gripper/left"),
      rclcpp::Parameter("alpha_right_gripper_velocity_controller.command_topic", "/task_priority_teleop_test/gripper/right")});
    if (config.empty()) {
      options.append_parameter_override("task_priority_controller.set_task_enabled_service", enable_service);
    }
    if (disableCartesian()) {
      options.append_parameter_override("arms.left.cartesian_velocity_controller.name", std::string{});
    }
    teleop = std::make_shared<CirtesubTeleop>(options);
    teleop->timer_->cancel();
    teleop->arm_forward_timer_->cancel();
    teleop->arm_cartesian_timer_->cancel();
    teleop->task_timer_->cancel();
    vehicle = {{"body_force", "active"}, {"depth_hold", "inactive"},
      {"body_velocity", "inactive"}, {"stabilize", "active"}, {"position_hold", "inactive"}};
    for (const auto & name : teleop->getAllArmControllerNames()) {arms[name] = "inactive";}
    arms["task_priority_controller"] = "unconfigured";
    arms[teleop->arms_.front().forward_velocity_controller] = "active";
    original_vehicle = vehicle;
    original_arms = arms;
    for (const auto & task : teleop->task_pose_controls_) {poses[task.id] = true;}
    addManager("/task_priority_teleop_test/vehicle/controller_manager", vehicle, false);
    addManager(arm_manager, arms, true);
    services.push_back(server->create_service<Configure>(
      arm_manager + "/configure_controller",
      [this](Configure::Request::SharedPtr request, Configure::Response::SharedPtr response) {
        ++configure_calls;
        arms[request->name] = "inactive";
        response->ok = true;
        if (exit_during_configure) {teleop->requestTaskPriorityExit();}
      }));
    services.push_back(server->create_service<Enable>(enable_service,
      [this](Enable::Request::SharedPtr request, Enable::Response::SharedPtr response) {
        ++pose_calls;
        response->success = !fail_pose;
        if (response->success) {poses[request->task_id] = request->enabled;}
      }));
    services.push_back(server->create_service<rcl_interfaces::srv::GetParameters>(
      "/task_priority_teleop_test/" + arm_namespace + "/task_priority_controller/get_parameters",
      [this](rcl_interfaces::srv::GetParameters::Request::SharedPtr request,
        rcl_interfaces::srv::GetParameters::Response::SharedPtr response) {
        std::vector<std::string> expected;
        for (size_t i = 0; i < teleop->task_nominal_controls_.size(); ++i) {
          const auto & task = teleop->task_nominal_controls_[i];
          expected.push_back("tasks." + task.id + ".joint_names");
          expected.push_back("tasks." + task.id + ".target");
          rcl_interfaces::msg::ParameterValue joints, target;
          joints.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING_ARRAY;
          target.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE_ARRAY;
          for (size_t joint = 0; joint < teleop->arms_[i].joint_axes.size(); ++joint) {
            joints.string_array_value.push_back(task.id + "/joint" + std::to_string(joint + 1));
            target.double_array_value.push_back(joint + 1);
          }
          response->values.push_back(joints);
          response->values.push_back(target);
        }
        EXPECT_EQ(request->names, expected);
      }));
    services.push_back(server->create_service<std_srvs::srv::Trigger>(
      "/task_priority_teleop_test/depth_hold/enable_roll_pitch",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response) {
        ++depth_enable_calls; response->success = !fail_depth_enable;
      }));
    for (const bool enable : {true, false}) {
      services.push_back(server->create_service<std_srvs::srv::Trigger>(
        std::string("/task_priority_teleop_test/tasks/stabilize/") + (enable ? "enable_roll_pitch" : "disable_roll_pitch"),
        [this, enable](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response) {
          if (enable) {++tilt_enable_calls;} else {++tilt_disable_calls;}
          response->success = !fail_tilt_service;
        }));
    }
    nominal_commands.resize(teleop->task_nominal_controls_.size());
    nominal_messages.resize(teleop->task_nominal_controls_.size());
    for (size_t i = 0; i < teleop->task_nominal_controls_.size(); ++i) {
      const auto prefix = "/task_priority_teleop_test/tasks/" + teleop->task_nominal_controls_[i].id;
      nominal_state_pubs.push_back(server->create_publisher<task_priority_kinematic_control::msg::TaskState>(prefix + "/state", 10));
      nominal_subs.push_back(server->create_subscription<sensor_msgs::msg::JointState>(prefix + "/joint_command", 10,
        [this, i](sensor_msgs::msg::JointState::SharedPtr msg) {
          nominal_commands[i] = *msg; ++nominal_messages[i];
          if (confirm_nominal_target) {
            task_priority_kinematic_control::msg::TaskState state;
            state.target = msg->position;
            nominal_state_pubs[i]->publish(state);
          }
        }));
    }
    executor.add_node(server);
    executor.add_node(teleop);
    joint_state_pub = server->create_publisher<sensor_msgs::msg::JointState>(
      "/task_priority_teleop_test/joint_states", rclcpp::SensorDataQoS());
    const auto feedback_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (joint_state_pub->get_subscription_count() == 0 &&
      std::chrono::steady_clock::now() < feedback_deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_GT(joint_state_pub->get_subscription_count(), 0U);
    ASSERT_TRUE(teleop->list_controllers_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->arm_list_controllers_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->arm_switch_controller_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->task_configure_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->task_enabled_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->switch_controller_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->task_parameters_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->depth_hold_enable_roll_pitch_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->task_stabilize_disable_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->task_stabilize_enable_client_->wait_for_service(std::chrono::seconds(2)));
    // Activation is a single publication, so both directions must be discovered.
    for (size_t i = 0; i < nominal_subs.size(); ++i) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      while ((teleop->task_nominal_controls_[i].publisher->get_subscription_count() == 0 ||
        nominal_state_pubs[i]->get_subscription_count() == 0) &&
        std::chrono::steady_clock::now() < deadline) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      ASSERT_GT(teleop->task_nominal_controls_[i].publisher->get_subscription_count(), 0U);
      ASSERT_GT(nominal_state_pubs[i]->get_subscription_count(), 0U);
    }
    teleop->setTeleopMode(CirtesubTeleop::TeleopMode::Arm);
  }

  void TearDown() override
  {
    executor.remove_node(teleop);
    executor.remove_node(server);
    teleop.reset();
    services.clear();
    server.reset();
  }

  void addManager(const std::string & prefix, States & states, bool alpha)
  {
    services.push_back(server->create_service<List>(prefix + "/list_controllers",
      [&states](List::Request::SharedPtr, List::Response::SharedPtr response) {
        for (const auto & entry : states) {
          controller_manager_msgs::msg::ControllerState state;
          state.name = entry.first;
          state.state = entry.second;
          response->controller.push_back(state);
        }
      }));
    services.push_back(server->create_service<Switch>(prefix + "/switch_controller",
      [this, &states, alpha](Switch::Request::SharedPtr request, Switch::Response::SharedPtr response) {
        if (alpha) {++alpha_switch_calls;}
        const bool right_gripper = std::find(request->activate_controllers.begin(), request->activate_controllers.end(),
          "alpha_right_gripper_velocity_controller") != request->activate_controllers.end();
        response->ok = !(alpha && fail_right_gripper_switch && right_gripper) && !(alpha && fail_task_switch &&
          std::find(request->activate_controllers.begin(), request->activate_controllers.end(),
          "task_priority_controller") != request->activate_controllers.end());
        if (!response->ok) {return;}
        for (const auto & name : request->deactivate_controllers) {states[name] = "inactive";}
        for (const auto & name : request->activate_controllers) {states[name] = "active";}
        if (alpha && right_gripper && exit_during_gripper_switch) {teleop->requestTaskPriorityExit();}
      }));
  }

  void settle()
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
    do {
      executor.spin_some();
      if (!teleop->task_transition_in_progress_ && !teleop->switch_in_progress_) {return;}
      teleop->taskPriorityTimerCallback();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    } while (std::chrono::steady_clock::now() < deadline);
    FAIL() << "Controller transition did not finish";
  }

  void unavailableConfigureService()
  {
    teleop->task_configure_client_ = teleop->create_client<Configure>(
      "/task_priority_teleop_test/unavailable/configure_controller");
  }
  void enter() {teleop->requestTaskPriorityToggle(); settle();}
  void exit() {teleop->requestTaskPriorityExit(); settle();}
  bool active() const {return teleop->task_session_active_;}
  void seedPoseTransforms()
  {
    for (const auto & task : teleop->task_pose_controls_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header.frame_id = "world_ned";
      transform.child_frame_id = task.frame;
      transform.transform.rotation.w = 1;
      // TF2 retains static transforms on clear(). A dynamic sample can model pose loss.
      teleop->task_tf_buffer_->setTransform(transform, "test");
    }
  }
  void select(size_t i) {teleop->requestTaskPoseState(i, true); settle();}
  void disable(size_t i) {teleop->requestTaskPoseState(i, false); settle();}
  void unavailableTaskEnabledService()
  {
    teleop->task_enabled_client_ = teleop->create_client<Enable>(
      "/task_priority_teleop_test/unavailable/set_task_enabled");
  }
  void clearPoseMeasurements() {teleop->task_tf_buffer_->clear();}
  std::string selected() const {return teleop->task_selected_pose_;}
  void hat(double horizontal, double vertical, bool rb = true, bool lb = false)
  {
    sensor_msgs::msg::Joy joy;
    joy.axes.resize(8);
    joy.axes[6] = horizontal;
    joy.axes[7] = vertical;
    teleop->processTaskPoseSelection(joy, rb, lb);
    settle();
  }
  void auv() {teleop->setTeleopMode(CirtesubTeleop::TeleopMode::Auv); settle();}
  void manual() {teleop->setArmControllerMode(CirtesubTeleop::ArmControllerMode::Joint); settle();}

  void expectSelectableTasksDisabled()
  {
    for (const auto & task : teleop->task_pose_controls_) {EXPECT_FALSE(poses[task.id]);}
    for (const auto & task : teleop->task_nominal_controls_) {EXPECT_FALSE(poses[task.id]);}
  }

  bool tiltAllowed() const {return teleop->task_allow_roll_pitch_;}
  int selectedNominal() const {return teleop->task_selected_nominal_;}
  void nominalToggle(size_t index) {teleop->requestTaskNominalToggle(index); settle();}
  void manualButtons(bool x = false, bool b = false, bool rb = false, bool lb = false, double up = 0)
  {
    sensor_msgs::msg::Joy joy;
    joy.axes.resize(8); joy.axes[7] = up;
    teleop->processTaskManualButtons(joy, rb, lb, x, b);
    settle();
  }
  void seedJoints(double offset = 0)
  {
    auto state = std::make_shared<sensor_msgs::msg::JointState>();
    for (const auto & task : teleop->task_nominal_controls_) {
      for (size_t i = 0; i < task.joints.size(); ++i) {
        state->name.push_back(task.joints[i]); state->position.push_back(offset + i * 0.1);
      }
    }
    teleop->cacheTaskJointState(state);
  }
  sensor_msgs::msg::JointState armJointSample(size_t arm, double offset)
  {
    sensor_msgs::msg::JointState state;
    state.name = teleop->task_nominal_controls_.at(arm).joints;
    for (size_t i = 0; i < state.name.size(); ++i) {state.position.push_back(offset + i * 0.1);}
    return state;
  }
  void publishJointSample(const sensor_msgs::msg::JointState & state)
  {
    joint_state_pub->publish(state);
    drainCallbacks();
  }
  void setNominalJoystick(bool moving, bool stale = false)
  {
    auto joy = std::make_shared<sensor_msgs::msg::Joy>();
    joy->axes.resize(8); joy->buttons.resize(11);
    joy->axes[2] = 1; joy->axes[5] = -1;  // RT only: gripper opens.
    joy->axes[3] = moving ? 0.3 : 0;  // B joint in the default mapping.
    teleop->last_joy_msg_ = joy;
    teleop->task_last_joy_time_ = std::chrono::steady_clock::now() -
      (stale ? std::chrono::seconds(1) : std::chrono::seconds(0));
  }
  void nominalTick(bool expect_message = false)
  {
    const auto before = nominal_messages;
    const int selected = selectedNominal();
    ASSERT_TRUE(!expect_message || selected >= 0);
    teleop->taskPriorityTimerCallback();
    if (expect_message) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
      while (nominal_messages.at(static_cast<size_t>(selected)) == before.at(static_cast<size_t>(selected)) &&
        std::chrono::steady_clock::now() < deadline) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
    drainCallbacks();
    for (size_t i = 0; i < nominal_messages.size(); ++i) {
      const int expected = expect_message && selected == static_cast<int>(i) ? 1 : 0;
      EXPECT_EQ(nominal_messages[i], before[i] + expected);
    }
  }
  void nominalJoystick(bool moving, bool stale = false, bool expect_message = true)
  {
    setNominalJoystick(moving, stale);
    nominalTick(expect_message);
  }
  void setNominalAxis(size_t joint, float value)
  {
    const auto & axes = teleop->arms_.at(static_cast<size_t>(selectedNominal())).joint_axes;
    teleop->last_joy_msg_->axes.at(static_cast<size_t>(axes[joint])) = value;
  }
  void repeatJoy(size_t count)
  {
    const auto joy = teleop->last_joy_msg_;
    for (size_t i = 0; i < count; ++i) {teleop->joyCallback(joy);}
    drainCallbacks();
  }
  enum class NominalFault
  {
    MissingJoints, StaleJoints, StaleJointStamp, FutureJointStamp, MissingJointName,
    DuplicateJointName, TruncatedJointPositions, NonfiniteJointPosition,
    MissingAxis, NonfiniteAxis, StaleJoy
  };
  void invalidateNominalInput(NominalFault fault)
  {
    const auto joint = static_cast<size_t>(selectedNominal()) * 4;
    auto & task = teleop->task_nominal_controls_.at(static_cast<size_t>(selectedNominal()));
    switch (fault) {
      case NominalFault::MissingJoints:
        loseJointMeasurements(); break;
      case NominalFault::StaleJoints:
        task.joint_state_time -= std::chrono::seconds(1); break;
      case NominalFault::StaleJointStamp:
        task.joint_state->header.stamp = teleop->now() - rclcpp::Duration::from_seconds(1); break;
      case NominalFault::FutureJointStamp:
        task.joint_state->header.stamp = teleop->now() + rclcpp::Duration::from_seconds(1); break;
      case NominalFault::MissingJointName:
        task.joint_state->name[joint] = "unknown_joint"; break;
      case NominalFault::DuplicateJointName:
        task.joint_state->name[joint + 1] = task.joint_state->name[joint]; break;
      case NominalFault::TruncatedJointPositions:
        task.joint_state->position.resize(joint); break;
      case NominalFault::NonfiniteJointPosition:
        task.joint_state->position[joint] = std::numeric_limits<double>::quiet_NaN(); break;
      case NominalFault::MissingAxis:
        teleop->last_joy_msg_->axes.clear(); break;
      case NominalFault::NonfiniteAxis:
        setNominalAxis(0, std::numeric_limits<float>::quiet_NaN()); break;
      case NominalFault::StaleJoy:
        teleop->task_last_joy_time_ -= std::chrono::seconds(1); break;
    }
  }
  void loseJointMeasurements()
  {
    for (auto & task : teleop->task_nominal_controls_) {task.joint_state.reset();}
  }
  void drainCallbacks()
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(40);
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  bool waitForStabilizeSubscriber()
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (teleop->task_stabilize_control_.publisher->get_subscription_count() == 0 &&
      std::chrono::steady_clock::now() < deadline) {executor.spin_some();}
    return teleop->task_stabilize_control_.publisher->get_subscription_count() > 0;
  }

  geometry_msgs::msg::Twist last_command;
  int command_count{0};
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr command_sub;
  void subscribeCommands(size_t index = 0)
  {
    command_sub = server->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/task_priority_teleop_test/tasks/" + teleop->task_pose_controls_.at(index).id + "/feedforward", 10,
      [this](geometry_msgs::msg::TwistStamped::SharedPtr msg) {last_command = msg->twist; ++command_count;});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (teleop->task_pose_controls_.at(index).publisher->get_subscription_count() == 0 &&
      std::chrono::steady_clock::now() < deadline) {executor.spin_some();}
    ASSERT_GT(teleop->task_pose_controls_.at(index).publisher->get_subscription_count(), 0U);
  }
  void command(bool stale = false, bool missing_pose = false, bool rotation = false)
  {
    sensor_msgs::msg::Joy joy;
    joy.buttons.resize(11);
    joy.axes.resize(8);
    joy.axes[1] = 0.4;  // default surge
    joy.axes[3] = 0.3;  // default roll/yaw
    joy.axes[4] = 0.2;  // default pitch/heave
    joy.axes[2] = 1.0;  // LT released
    joy.axes[5] = 1.0;  // RT released
    joy.buttons[4] = rotation;
    teleop->last_joy_msg_ = std::make_shared<sensor_msgs::msg::Joy>(joy);
    teleop->task_last_joy_time_ = std::chrono::steady_clock::now() -
      (stale ? std::chrono::seconds(1) : std::chrono::seconds(0));
    if (missing_pose) {teleop->task_tf_buffer_->clear();}
    const int before = command_count;
    teleop->taskPriorityTimerCallback();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (command_count == before && std::chrono::steady_clock::now() < deadline) {executor.spin_some();}
    ASSERT_GT(command_count, before);
  }
  double left_gripper_command{0.0};
  double right_gripper_command{0.0};
  int left_gripper_messages{0};
  int right_gripper_messages{0};
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr left_gripper_sub;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr right_gripper_sub;

  void subscribeGrippers()
  {
    left_gripper_sub = server->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/task_priority_teleop_test/gripper/left", 10,
      [this](std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() == 1) {left_gripper_command = msg->data[0]; ++left_gripper_messages;}
      });
    right_gripper_sub = server->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/task_priority_teleop_test/gripper/right", 10,
      [this](std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() == 1) {right_gripper_command = msg->data[0]; ++right_gripper_messages;}
      });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while ((teleop->arms_[0].gripper_publisher->get_subscription_count() == 0 ||
      teleop->arms_[1].gripper_publisher->get_subscription_count() == 0) &&
      std::chrono::steady_clock::now() < deadline) {executor.spin_some();}
    ASSERT_GT(teleop->arms_[0].gripper_publisher->get_subscription_count(), 0U);
    ASSERT_GT(teleop->arms_[1].gripper_publisher->get_subscription_count(), 0U);
  }

  void drainGrippers()
  {
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(40);
    while (std::chrono::steady_clock::now() < until) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  void triggers(double lt, double rt, bool stale = false, bool missing_pose = false,
    bool lb = false, bool missing_axis = false)
  {
    auto joy = std::make_shared<sensor_msgs::msg::Joy>();
    joy->buttons.resize(11);
    joy->buttons[4] = lb;
    joy->axes.resize(8);
    joy->axes[2] = static_cast<float>(1.0 - 2.0 * lt);
    joy->axes[5] = static_cast<float>(1.0 - 2.0 * rt);
    if (missing_axis) {joy->axes.resize(3);}
    teleop->last_joy_msg_ = joy;
    teleop->task_last_joy_time_ = std::chrono::steady_clock::now() -
      (stale ? std::chrono::seconds(1) : std::chrono::seconds(0));
    if (missing_pose) {teleop->task_tf_buffer_->clear();}
    const int left_before = left_gripper_messages;
    const int right_before = right_gripper_messages;
    teleop->taskPriorityTimerCallback();
    drainGrippers();
    ASSERT_GT(left_gripper_messages, left_before);
    ASSERT_GT(right_gripper_messages, right_before);
  }

  void expectAlphaDefaultsAndFallbacks()
  {
    EXPECT_EQ(teleop->get_parameter("arm_controller_switch_service").as_string(),
      "/task_priority_teleop_test/alpha/controller_manager/switch_controller");
    EXPECT_EQ(teleop->get_parameter("arm_controller_list_service").as_string(),
      "/task_priority_teleop_test/alpha/controller_manager/list_controllers");
    EXPECT_EQ(teleop->arms_[0].cartesian_controller, "alpha_left_cartesian_velocity_controller");
    EXPECT_EQ(teleop->arms_[0].gripper_publisher->get_topic_name(),
      std::string("/task_priority_teleop_test/gripper/left"));
    EXPECT_EQ(teleop->arms_[1].joint_axes, (std::vector<int64_t>{3, 4, 0, 1}));
    EXPECT_EQ(teleop->arms_[0].joint_scales, (std::vector<double>{1.0, 1.0, -1.0, 1.0}));
    EXPECT_EQ(teleop->arms_[0].gripper_scale, 0.01);
    EXPECT_EQ(teleop->arms_[1].gripper_scale, 0.01);

    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__node:=legacy_arm_parameters"});
    options.append_parameter_override("axes.alpha_axis_b", 4);
    options.append_parameter_override("scales.alpha_left_axis_b_velocity", -0.75);
    options.append_parameter_override("scales.alpha_left_axis_a_velocity", 0.03);
    options.append_parameter_override("scales.alpha_right_axis_a_velocity", 0.04);
    options.append_parameter_override("arms.right.gripper_scale", 0.05);
    options.append_parameter_override("alpha_forward_command_rate", 15.0);
    options.append_parameter_override(
      "alpha_left_joint_trajectory_controller.name", std::string("legacy_trajectory"));
    CirtesubTeleop legacy(options);
    EXPECT_EQ(legacy.arms_[0].joint_axes.front(), 4);
    EXPECT_DOUBLE_EQ(legacy.arms_[0].joint_scales.front(), -0.75);
    EXPECT_DOUBLE_EQ(legacy.arms_[0].gripper_scale, 0.03);
    EXPECT_DOUBLE_EQ(legacy.arms_[1].gripper_scale, 0.05);
    EXPECT_DOUBLE_EQ(legacy.arm_forward_command_rate_, 15.0);
    EXPECT_EQ(legacy.arms_[0].trajectory_controller, "legacy_trajectory");
  }

  void expectNoLeftCartesianPublisher()
  {
    EXPECT_FALSE(teleop->arms_.front().cartesian_publisher);
  }

  sensor_msgs::msg::Joy idleJoy() const
  {
    sensor_msgs::msg::Joy joy;
    joy.axes.resize(8, 0.0F);
    joy.buttons.resize(11, 0);
    joy.axes[2] = joy.axes[5] = 1.0F;
    return joy;
  }

  void sendJoy(const sensor_msgs::msg::Joy & joy)
  {
    teleop->joyCallback(std::make_shared<sensor_msgs::msg::Joy>(joy));
    settle();
  }

  void subscribeManualCommands()
  {
    using Command = std_msgs::msg::Float64MultiArray;
    const auto & arm = teleop->arms_.front();
    joint_command_sub = server->create_subscription<Command>(
      arm.joint_publisher->get_topic_name(), 10,
      [this](const Command & msg) {joint_command = msg.data;});
    left_gripper_sub = server->create_subscription<Command>(
      arm.gripper_publisher->get_topic_name(), 10,
      [this](const Command & msg) {left_gripper_command = msg.data.at(0);});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while ((arm.joint_publisher->get_subscription_count() == 0 ||
      arm.gripper_publisher->get_subscription_count() == 0) &&
      std::chrono::steady_clock::now() < deadline) {executor.spin_some();}
    ASSERT_GT(arm.joint_publisher->get_subscription_count(), 0U);
    ASSERT_GT(arm.gripper_publisher->get_subscription_count(), 0U);
  }

  void manualTick()
  {
    teleop->armForwardTimerCallback();
    drainCallbacks();
  }

  std::vector<double> joint_command;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr joint_command_sub;
};

TEST_F(TaskPriorityTeleopTest, AlphaArmParametersPreserveDefaultsAndLegacyOverrides)
{
  expectAlphaDefaultsAndFallbacks();
}

class SingleBravoTeleopTest : public TaskPriorityTeleopTest
{
  std::string profile() const override {return "teleop_params_girona500_single_sim.yaml";}
};

TEST_F(SingleBravoTeleopTest, TaskPriorityUsesOnlyTheLeftArmAndBase)
{
  auto joy = idleJoy();
  joy.buttons[5] = joy.buttons[3] = 1;  // RB + Y
  sendJoy(joy);
  ASSERT_TRUE(active());
  EXPECT_EQ(configure_calls, 1);
  EXPECT_EQ(arms.at("task_priority_controller"), "active");
  ASSERT_EQ(arms.size(), 7U);
  for (const auto & [name, state] : arms) {
    if (name != "task_priority_controller") {EXPECT_EQ(state, "inactive") << name;}
  }
  expectSelectableTasksDisabled();

  seedPoseTransforms();
  const int initial_calls = pose_calls;
  hat(-1, 0);
  EXPECT_EQ(pose_calls, initial_calls);
  manualButtons(false, true);  // B, the absent right nominal task.
  EXPECT_EQ(pose_calls, initial_calls);
  hat(0, -1);
  EXPECT_EQ(selected(), "base_pose");
  EXPECT_EQ(arms.at("bravo_gripper_velocity_controller"), "inactive");
  hat(1, 0);
  EXPECT_EQ(selected(), "left_pose");
  EXPECT_EQ(arms.at("bravo_gripper_velocity_controller"), "active");

  manualButtons(true);
  ASSERT_EQ(selectedNominal(), 0);
  EXPECT_TRUE(poses.at("left_arm_nominal"));
  EXPECT_EQ(poses.count("right_pose"), 0U);
  EXPECT_EQ(poses.count("right_arm_nominal"), 0U);
  seedJoints();
  joy = idleJoy();
  joy.axes[0] = 1.0F;
  joy.axes[1] = -1.0F;
  joy.axes[3] = -1.0F;
  joy.axes[4] = 1.0F;
  const int calls_before_motion = pose_calls;
  sendJoy(joy);
  nominalTick(true);
  EXPECT_EQ(nominal_commands[0].name.size(), 6U);
  EXPECT_EQ(nominal_commands[0].velocity, (std::vector<double>{0.2, 0.2, -0.2, 0.2, 0, 0}));
  joy.buttons[4] = 1;  // LB moves the left stick to joints 5–6.
  sendJoy(joy);
  nominalTick(true);
  EXPECT_EQ(nominal_commands[0].velocity, (std::vector<double>{0, 0, -0.2, 0.2, -0.2, 0.5}));
  EXPECT_EQ(pose_calls, calls_before_motion);
  EXPECT_TRUE(poses.at("left_pose"));
  joy = idleJoy();
  joy.buttons[5] = joy.buttons[2] = 1;  // RB + X exits TP and selects Cartesian mode.
  sendJoy(joy);
  EXPECT_FALSE(active());
  EXPECT_EQ(vehicle, original_vehicle);
  joy.buttons[2] = 0;
  joy.axes[6] = 1.0F;  // RB + D-pad left activates the Cartesian controller.
  sendJoy(joy);
  EXPECT_EQ(arms.at("bravo_cartesian_velocity_controller"), "active");
}

TEST_F(SingleBravoTeleopTest, JointSticksAndTrajectoryUseTheBravoGripper)
{
  subscribeManualCommands();
  auto joy = idleJoy();
  joy.buttons[5] = 1;
  joy.axes[6] = 1.0F;  // RB + D-pad left selects the single arm.
  sendJoy(joy);
  EXPECT_EQ(arms.at("bravo_forward_velocity_controller"), "active");
  EXPECT_EQ(arms.at("bravo_gripper_velocity_controller"), "active");
  joy = idleJoy();
  joy.axes[0] = 1.0F;
  joy.axes[1] = -1.0F;
  joy.axes[5] = -1.0F;  // RT
  sendJoy(joy);
  manualTick();
  EXPECT_EQ(joint_command, (std::vector<double>{0.2, 0.2, 0, 0, 0, 0}));
  EXPECT_DOUBLE_EQ(left_gripper_command, 1.0);
  joy.axes[3] = -1.0F;
  joy.axes[4] = 1.0F;
  joy.axes[6] = -1.0F;  // Unmodified D-pad right has no effect on the mapping.
  sendJoy(joy);
  manualTick();
  EXPECT_EQ(joint_command, (std::vector<double>{0.2, 0.2, -0.2, 0.2, 0, 0}));
  joy.axes.resize(6);  // Motion does not require the hat axes.
  joy.buttons[4] = 1;
  sendJoy(joy);
  manualTick();
  EXPECT_EQ(joint_command, (std::vector<double>{0, 0, -0.2, 0.2, -0.2, 0.5}));
  EXPECT_DOUBLE_EQ(left_gripper_command, 1.0);
  joy.buttons[4] = 0;
  sendJoy(joy);
  manualTick();
  EXPECT_EQ(joint_command, (std::vector<double>{0.2, 0.2, -0.2, 0.2, 0, 0}));

  joy = idleJoy();
  joy.buttons[5] = joy.buttons[0] = 1;  // RB + A selects trajectory.
  sendJoy(joy);
  joy.buttons[0] = 0;
  joy.axes[6] = 1.0F;
  sendJoy(joy);
  EXPECT_EQ(arms.at("bravo_forward_velocity_controller"), "inactive");
  EXPECT_EQ(arms.at("bravo_joint_trajectory_controller"), "active");
  EXPECT_EQ(arms.at("bravo_gripper_velocity_controller"), "active");
  joy = idleJoy();
  joy.axes[2] = -1.0F;  // LT
  sendJoy(joy);
  manualTick();
  EXPECT_DOUBLE_EQ(left_gripper_command, -1.0);
}

class DualBravoTeleopTest : public TaskPriorityTeleopTest
{
  std::string profile() const override {return "teleop_params_girona500_sim.yaml";}
};

TEST_F(DualBravoTeleopTest, TaskPrioritySelectsTheRightBravoGripperAndNominalJointMapping)
{
  arms.at("bravo_left_gripper_velocity_controller") = "active";
  arms.at("bravo_right_joint_trajectory_controller") = "active";
  arms.at("bravo_right_gripper_position_controller") = "active";
  enter();
  ASSERT_TRUE(active());
  for (const auto & [name, state] : arms) {
    EXPECT_EQ(state, name == "task_priority_controller" ? "active" : "inactive") << name;
  }
  seedPoseTransforms();
  hat(-1, 0);
  EXPECT_EQ(selected(), "right_pose");
  EXPECT_EQ(arms.at("bravo_right_gripper_velocity_controller"), "active");
  EXPECT_EQ(arms.at("bravo_left_gripper_velocity_controller"), "inactive");
  auto joy = idleJoy();
  joy.buttons[1] = 1;  // B selects the right nominal.
  sendJoy(joy);
  ASSERT_EQ(selectedNominal(), 1);
  seedJoints();
  joy = idleJoy();
  joy.axes[0] = 1.0F;
  joy.axes[1] = -1.0F;
  joy.axes[3] = 1.0F;
  joy.axes[4] = -1.0F;
  joy.buttons[4] = 1;
  sendJoy(joy);
  nominalTick(true);
  EXPECT_EQ(nominal_commands[1].velocity, (std::vector<double>{0, 0, 0.2, -0.2, -0.2, 0.5}));
  EXPECT_TRUE(poses.at("right_pose"));
}

class SingleBravoWithoutCartesianTest : public SingleBravoTeleopTest
{
  bool disableCartesian() const override {return true;}
};

TEST_F(SingleBravoWithoutCartesianTest, CartesianShortcutKeepsTaskPriorityActive)
{
  expectNoLeftCartesianPublisher();
  EXPECT_EQ(arms.count("bravo_cartesian_velocity_controller"), 0U);
  enter();
  ASSERT_TRUE(active());
  const int switches = alpha_switch_calls;
  auto joy = idleJoy();
  joy.buttons[5] = joy.buttons[2] = 1;  // RB + X
  sendJoy(joy);
  EXPECT_TRUE(active());
  EXPECT_EQ(alpha_switch_calls, switches);
}

TEST_F(TaskPriorityTeleopTest, ConfiguresAndActivatesChainThenRestoresVehicle)
{
  enter();
  EXPECT_TRUE(active());
  EXPECT_EQ(configure_calls, 1);
  EXPECT_EQ(depth_enable_calls, 1);
  EXPECT_EQ(tilt_disable_calls, 1);
  EXPECT_FALSE(tiltAllowed());
  expectSelectableTasksDisabled();
  EXPECT_TRUE(poses["stabilize"]);
  for (const auto & name : {"body_force", "depth_hold", "body_velocity"}) {EXPECT_EQ(vehicle[name], "active");}
  EXPECT_EQ(vehicle["stabilize"], "inactive");
  EXPECT_EQ(arms["alpha_left_forward_velocity_controller"], "inactive");
  exit();
  EXPECT_FALSE(active());
  EXPECT_EQ(vehicle, original_vehicle);
  EXPECT_EQ(arms["task_priority_controller"], "inactive");
  EXPECT_EQ(arms["alpha_left_forward_velocity_controller"], "inactive");
}

TEST_F(TaskPriorityTeleopTest, EnablesAndSelectsWithoutRepeatingActivationServices)
{
  enter(); seedPoseTransforms();
  hat(1, 0);
  EXPECT_TRUE(poses["left_pose"]);
  const int before = pose_calls;
  hat(1, 0);
  EXPECT_EQ(pose_calls, before);
  hat(0, 0); hat(-1, 0);
  EXPECT_TRUE(poses["left_pose"]);
  EXPECT_TRUE(poses["right_pose"]);
  EXPECT_EQ(selected(), "right_pose");
  hat(0, 0); hat(0, -1);
  EXPECT_TRUE(poses["base_pose"]);
  EXPECT_EQ(selected(), "base_pose");
  const int before_reselect = pose_calls;
  hat(0, 0); hat(1, 0);
  EXPECT_EQ(selected(), "left_pose");
  EXPECT_EQ(pose_calls, before_reselect);
  EXPECT_TRUE(poses["base_pose"]);
  EXPECT_TRUE(poses["right_pose"]);
  hat(0, 0); hat(1, 0);
  EXPECT_EQ(pose_calls, before_reselect);
  EXPECT_TRUE(poses["left_pose"]);
}

TEST_F(TaskPriorityTeleopTest, RollPitchToggleUsesEdgesAndPreservesStateOnFailure)
{
  enter();
  manualButtons(false, false, true, false, 1);
  EXPECT_TRUE(tiltAllowed());
  EXPECT_EQ(tilt_enable_calls, 1);
  manualButtons(false, false, true, false, 1);
  EXPECT_EQ(tilt_enable_calls, 1);
  manualButtons(); manualButtons(false, false, true, false, 1);
  EXPECT_FALSE(tiltAllowed());
  EXPECT_EQ(tilt_disable_calls, 2);
  fail_tilt_service = true;
  manualButtons(); manualButtons(false, false, true, false, 1);
  EXPECT_FALSE(tiltAllowed());
}

TEST_F(TaskPriorityTeleopTest, DepthPermissionFailureRestoresBothManagers)
{
  fail_depth_enable = true;
  enter();
  EXPECT_FALSE(active());
  EXPECT_EQ(vehicle, original_vehicle);
  EXPECT_EQ(arms["alpha_left_forward_velocity_controller"], "active");
}

TEST_F(TaskPriorityTeleopTest, NominalsCoexistAndKeepPoseTasksWhileButtonsToggle)
{
  enter(); seedPoseTransforms(); select(0);
  manualButtons(true);
  EXPECT_EQ(selectedNominal(), 0);
  EXPECT_TRUE(poses["left_arm_nominal"]);
  EXPECT_TRUE(poses["left_pose"]);
  EXPECT_EQ(arms["alpha_left_gripper_velocity_controller"], "active");
  const int calls = pose_calls;
  manualButtons(true);
  EXPECT_EQ(pose_calls, calls);
  manualButtons(); manualButtons(false, true);
  EXPECT_EQ(selectedNominal(), 1);
  EXPECT_TRUE(poses["left_arm_nominal"]);
  EXPECT_TRUE(poses["right_arm_nominal"]);
  EXPECT_EQ(arms["alpha_right_gripper_velocity_controller"], "active");
  manualButtons(); manualButtons(false, true);
  EXPECT_EQ(selectedNominal(), -1);
  EXPECT_TRUE(poses["left_arm_nominal"]);
  EXPECT_FALSE(poses["right_arm_nominal"]);
  EXPECT_EQ(arms["alpha_right_gripper_velocity_controller"], "inactive");
  manualButtons(); manualButtons(true, false, true);
  EXPECT_TRUE(poses["left_arm_nominal"]);  // RB+X must not toggle nominal.
}

TEST_F(TaskPriorityTeleopTest, NominalCapturesWholeArmHoldsOnReleaseAndRestoresConfiguredPosture)
{
  enter(); subscribeGrippers();
  EXPECT_EQ(nominal_messages, (std::vector<int>{0,0}));
  for (size_t arm = 0; arm < 2; ++arm) {
    SCOPED_TRACE(arm);
    const auto before = nominal_messages;
    nominalToggle(arm); drainCallbacks();
    EXPECT_EQ(nominal_messages[arm], before[arm] + 1);
    EXPECT_EQ(nominal_messages[1 - arm], before[1 - arm]);
    EXPECT_EQ(nominal_commands[arm].position, (std::vector<double>{1,2,3,4}));
    EXPECT_EQ(nominal_commands[arm].velocity, (std::vector<double>{0,0,0,0}));
    ASSERT_EQ(nominal_commands[arm].position.size(), 4U);
    ASSERT_EQ(nominal_commands[arm].velocity.size(), 4U);
    loseJointMeasurements();
    nominalTick();  // No measurements yet: do not repeat or replace the preset.
    seedJoints(0.1); nominalJoystick(false, false, false);
    EXPECT_EQ(nominal_commands[arm].position, (std::vector<double>{1,2,3,4}));
    seedJoints(0.2); nominalJoystick(true);
    for (size_t i = 0; i < 4; ++i) {EXPECT_NEAR(nominal_commands[arm].position[i], 0.2 + 0.1 * i, 1e-12);}
    EXPECT_NEAR(nominal_commands[arm].velocity[0], 0.3, 1e-7);
    EXPECT_GT(arm == 0 ? left_gripper_command : right_gripper_command, 0);
    EXPECT_DOUBLE_EQ(arm == 0 ? right_gripper_command : left_gripper_command, 0);
    // The same joystick input still refreshes all positions on the next tick.
    seedJoints(0.25); nominalTick(true);
    for (size_t i = 0; i < 4; ++i) {EXPECT_NEAR(nominal_commands[arm].position[i], 0.25 + 0.1 * i, 1e-12);}
    EXPECT_NEAR(nominal_commands[arm].velocity[0], 0.3, 1e-7);
    seedJoints(0.3); nominalJoystick(false);
    const auto held = nominal_commands[arm].position;
    for (size_t i = 0; i < 4; ++i) {EXPECT_NEAR(held[i], 0.3 + 0.1 * i, 1e-12);}
    EXPECT_EQ(nominal_commands[arm].velocity, (std::vector<double>{0,0,0,0}));
    seedJoints(0.7); nominalJoystick(false, false, false);
    EXPECT_EQ(nominal_commands[arm].position, held);
    nominalJoystick(true); nominalJoystick(true, true);
    EXPECT_EQ(nominal_commands[arm].velocity, (std::vector<double>{0,0,0,0}));
    EXPECT_DOUBLE_EQ(arm == 0 ? left_gripper_command : right_gripper_command, 0);
    nominalJoystick(true, true, false);  // Repeated timeout is silent.
    const auto stopped = nominal_messages;
    nominalToggle(arm); nominalToggle(arm); drainCallbacks();
    EXPECT_EQ(nominal_messages[arm], stopped[arm] + 1);
    EXPECT_EQ(nominal_messages[1 - arm], stopped[1 - arm]);
    EXPECT_EQ(nominal_commands[arm].position, (std::vector<double>{1,2,3,4}));
    nominalToggle(arm);
  }
  EXPECT_EQ(arms["alpha_left_forward_velocity_controller"], "inactive");
  EXPECT_EQ(arms["alpha_right_forward_velocity_controller"], "inactive");
}

TEST_F(TaskPriorityTeleopTest, InterleavedFeedbackKeepsEachArmUsableWithoutRefreshingStaleMeasurements)
{
  enter(); subscribeGrippers();
  sensor_msgs::msg::JointState vehicle;
  vehicle.name = {"cirtesub/Thruster_up_front"};
  vehicle.position = {std::numeric_limits<double>::quiet_NaN()};
  for (size_t arm = 0; arm < 2; ++arm) {
    SCOPED_TRACE(arm);
    nominalToggle(arm);
    const auto measured = armJointSample(arm, 0.2);
    publishJointSample(measured);
    publishJointSample(armJointSample(1 - arm, 0.8));
    publishJointSample(vehicle);  // Actual failure: the last sample has no arm joints.
    nominalJoystick(true);
    EXPECT_EQ(nominal_commands[arm].position, measured.position);
    EXPECT_NEAR(nominal_commands[arm].velocity[0], 0.3, 1e-7);
    EXPECT_GT(arm == 0 ? left_gripper_command : right_gripper_command, 0);

    // Relevant bad feedback must stop this arm rather than reuse an older sample.
    auto invalid = measured;
    invalid.position.pop_back();
    publishJointSample(invalid);
    nominalTick(true);
    EXPECT_EQ(nominal_commands[arm].position, measured.position);
    EXPECT_EQ(nominal_commands[arm].velocity, (std::vector<double>{0,0,0,0}));
    EXPECT_DOUBLE_EQ(arm == 0 ? left_gripper_command : right_gripper_command, 0);
    nominalTick();

    const auto recovered = armJointSample(arm, 0.4);
    publishJointSample(recovered);
    nominalJoystick(true);
    EXPECT_EQ(nominal_commands[arm].position, recovered.position);
    invalidateNominalInput(NominalFault::StaleJoints);
    publishJointSample(armJointSample(1 - arm, 0.9));
    publishJointSample(vehicle);
    nominalTick(true);
    EXPECT_EQ(nominal_commands[arm].position, recovered.position);
    EXPECT_EQ(nominal_commands[arm].velocity, (std::vector<double>{0,0,0,0}));
    EXPECT_DOUBLE_EQ(arm == 0 ? left_gripper_command : right_gripper_command, 0);
    nominalTick();
    nominalToggle(arm);
  }
}

TEST_F(TaskPriorityTeleopTest, NominalMappedAxesPublishOnlyOnTimerAndIgnoreDeadzoneNoise)
{
  enter();
  EXPECT_DOUBLE_EQ(teleop->get_parameter("rate").as_double(), 20.0);
  for (size_t arm = 0; arm < 2; ++arm) {
    SCOPED_TRACE(arm);
    nominalToggle(arm); drainCallbacks();
    ASSERT_EQ(nominal_commands[arm].velocity.size(), 4U);
    for (size_t joint = 0; joint < 4; ++joint) {
      SCOPED_TRACE(joint);
      seedJoints(0.2);
      setNominalJoystick(false);
      setNominalAxis(joint, 0.01F);
      nominalTick();
      setNominalAxis(joint, 0.4F);
      const auto before = nominal_messages;
      repeatJoy(100);
      EXPECT_EQ(nominal_messages, before);
      nominalTick(true);
      for (size_t i = 0; i < 4; ++i) {
        // Default left D and right E scales invert the velocity.
        const double sign = (arm == 0 && joint == 2) || (arm == 1 && joint == 3) ? -1.0 : 1.0;
        EXPECT_NEAR(nominal_commands[arm].velocity[i], i == joint ? sign * 0.4 : 0.0, 1e-7);
      }
      nominalJoystick(false);
      nominalTick();
    }
    nominalToggle(arm);
  }
}

TEST_F(TaskPriorityTeleopTest, InvalidNominalInputsStopOnceAndPreserveAValidPositionReference)
{
  enter(); subscribeGrippers();
  for (size_t arm = 0; arm < 2; ++arm) {
    SCOPED_TRACE(arm);
    nominalToggle(arm);
    for (const auto fault : {NominalFault::MissingJoints, NominalFault::StaleJoints,
      NominalFault::StaleJointStamp, NominalFault::FutureJointStamp, NominalFault::MissingJointName,
      NominalFault::DuplicateJointName, NominalFault::TruncatedJointPositions,
      NominalFault::NonfiniteJointPosition, NominalFault::MissingAxis,
      NominalFault::NonfiniteAxis, NominalFault::StaleJoy}) {
      SCOPED_TRACE(static_cast<int>(fault));
      seedJoints(0.2); nominalJoystick(true);
      auto expected = nominal_commands[arm].position;
      ASSERT_EQ(expected.size(), 4U);
      seedJoints(0.4);
      if (fault == NominalFault::MissingAxis || fault == NominalFault::NonfiniteAxis ||
        fault == NominalFault::StaleJoy) {
        for (size_t i = 0; i < 4; ++i) {expected[i] = 0.4 + 0.1 * i;}
      }
      invalidateNominalInput(fault);
      nominalTick(true);
      EXPECT_EQ(nominal_commands[arm].position, expected);
      EXPECT_EQ(nominal_commands[arm].velocity, (std::vector<double>{0,0,0,0}));
      EXPECT_DOUBLE_EQ(left_gripper_command, 0);
      EXPECT_DOUBLE_EQ(right_gripper_command, 0);
      nominalTick();
    }
    nominalToggle(arm);
  }
}

TEST_F(TaskPriorityTeleopTest, NominalActivationRequiresTargetConfirmation)
{
  enter();
  drainCallbacks();
  confirm_nominal_target = false;
  const auto before = nominal_messages;
  nominalToggle(0);
  EXPECT_FALSE(poses["left_arm_nominal"]);
  EXPECT_EQ(selectedNominal(), -1);
  EXPECT_EQ(nominal_messages[0], before[0] + 1);
  EXPECT_EQ(nominal_messages[1], before[1]);
  nominalTick();
}

TEST_F(TaskPriorityTeleopTest, FailedNominalEnableDoesNotRepeatThePreset)
{
  enter();
  fail_pose = true;
  const auto before = nominal_messages;
  nominalToggle(0); drainCallbacks();
  EXPECT_FALSE(poses["left_arm_nominal"]);
  EXPECT_EQ(selectedNominal(), -1);
  EXPECT_EQ(nominal_messages[0], before[0] + 1);
  EXPECT_EQ(nominal_messages[1], before[1]);
  nominalTick();
}

TEST_F(TaskPriorityTeleopTest, LostJointsStopNominalAndSelectingPoseStopsJointFeedforward)
{
  enter(); nominalToggle(0); subscribeGrippers();
  seedJoints(); nominalJoystick(true);
  const auto last_valid = nominal_commands[0].position;
  loseJointMeasurements(); nominalJoystick(true);
  EXPECT_EQ(nominal_commands[0].position, last_valid);
  EXPECT_EQ(nominal_commands[0].velocity, (std::vector<double>{0,0,0,0}));
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
  nominalTick();
  seedJoints(); nominalJoystick(true);
  seedJoints(0.5);
  const auto before = nominal_messages;
  seedPoseTransforms(); select(1); drainCallbacks();
  EXPECT_EQ(selectedNominal(), -1);
  EXPECT_EQ(selected(), "right_pose");
  EXPECT_TRUE(poses["left_arm_nominal"]);
  EXPECT_EQ(nominal_messages[0], before[0] + 1);
  EXPECT_EQ(nominal_messages[1], before[1]);
  for (size_t i = 0; i < 4; ++i) {EXPECT_NEAR(nominal_commands[0].position[i], 0.5 + 0.1 * i, 1e-12);}
  EXPECT_EQ(nominal_commands[0].velocity, (std::vector<double>{0,0,0,0}));
  nominalTick();
}

TEST_F(TaskPriorityTeleopTest, NominalSwitchDisableAndModeExitEachStopOnlyTheMovingArm)
{
  enter(); nominalToggle(0);
  seedJoints(); nominalJoystick(true);
  seedJoints(0.5);
  const auto before = nominal_messages;
  nominalToggle(1); drainCallbacks();
  EXPECT_EQ(nominal_messages[0], before[0] + 1);  // Stop previous arm once.
  EXPECT_EQ(nominal_messages[1], before[1] + 1);  // New preset once.
  EXPECT_EQ(nominal_commands[0].velocity, (std::vector<double>{0,0,0,0}));
  for (size_t i = 0; i < 4; ++i) {EXPECT_NEAR(nominal_commands[0].position[i], 0.5 + 0.1 * i, 1e-12);}
  EXPECT_EQ(nominal_commands[1].position, (std::vector<double>{1,2,3,4}));
  seedJoints(); nominalJoystick(true);
  const auto moving = nominal_messages;
  nominalToggle(1); drainCallbacks();
  EXPECT_EQ(nominal_messages[0], moving[0]);
  EXPECT_EQ(nominal_messages[1], moving[1] + 1);
  EXPECT_EQ(nominal_commands[1].velocity, (std::vector<double>{0,0,0,0}));
  nominalTick();
  nominalToggle(1);
  seedJoints(); nominalJoystick(true);
  const auto exiting = nominal_messages;
  auv(); drainCallbacks();
  EXPECT_FALSE(active());
  EXPECT_EQ(nominal_messages[0], exiting[0]);
  EXPECT_EQ(nominal_messages[1], exiting[1] + 1);
  EXPECT_EQ(nominal_commands[1].velocity, (std::vector<double>{0,0,0,0}));
  nominalTick();
}

TEST_F(TaskPriorityTeleopTest, FailedNominalGripperSelectionPreservesPreviousPose)
{
  enter(); seedPoseTransforms(); select(0);
  fail_right_gripper_switch = true;
  const auto before = nominal_messages;
  nominalToggle(1);
  EXPECT_EQ(selected(), "left_pose");
  EXPECT_EQ(selectedNominal(), -1);
  EXPECT_EQ(arms["alpha_left_gripper_velocity_controller"], "active");
  drainCallbacks();
  EXPECT_EQ(nominal_messages[0], before[0]);
  EXPECT_EQ(nominal_messages[1], before[1] + 1);
  nominalTick();
}

TEST_F(TaskPriorityTeleopTest, DisableDoesNotSelectAnotherEnabledTask)
{
  enter(); seedPoseTransforms();
  select(0); select(1); select(2); select(0);
  hat(0, -1, false, true);
  EXPECT_FALSE(poses["base_pose"]);
  EXPECT_TRUE(poses["stabilize"]);
  EXPECT_EQ(selected(), "left_pose");
  hat(0, 0, false, true); hat(1, 0, false, true);
  EXPECT_FALSE(poses["left_pose"]);
  EXPECT_TRUE(poses["right_pose"]);
  EXPECT_TRUE(selected().empty());
  const int before = pose_calls;
  hat(1, 0, false, true);
  EXPECT_EQ(pose_calls, before);
  hat(0, 0, false, true); hat(1, 0, false, true);
  EXPECT_EQ(pose_calls, before);  // Already disabled: no redundant request.
  hat(-1, 0);
  EXPECT_EQ(selected(), "right_pose");
  EXPECT_EQ(pose_calls, before);  // Enabled right task: select without service.
}

TEST_F(TaskPriorityTeleopTest, ChangingModifierWhileHoldingHatCreatesIndependentEdges)
{
  enter(); seedPoseTransforms();
  hat(1, 0); hat(-1, 0);
  EXPECT_EQ(selected(), "right_pose");
  hat(-1, 0, false, true);
  EXPECT_FALSE(poses["right_pose"]);
  EXPECT_TRUE(poses["left_pose"]);
  EXPECT_TRUE(selected().empty());
  const int before = pose_calls;
  hat(1, 0);
  EXPECT_EQ(selected(), "left_pose");
  EXPECT_EQ(pose_calls, before);
}

TEST_F(TaskPriorityTeleopTest, BothModifiersDoNothing)
{
  enter(); seedPoseTransforms();
  const int before = pose_calls;
  hat(1, 0, true, true);
  EXPECT_EQ(pose_calls, before);
  EXPECT_TRUE(selected().empty());
  EXPECT_FALSE(poses["left_pose"]);
  hat(1, 0);
  EXPECT_TRUE(poses["left_pose"]);
  EXPECT_EQ(selected(), "left_pose");
}

TEST_F(TaskPriorityTeleopTest, ActiveTaskSelectionDoesNotNeedAnActivationServiceOrFreshPose)
{
  enter(); seedPoseTransforms(); select(0); select(1);
  const int before = pose_calls;
  unavailableTaskEnabledService(); clearPoseMeasurements();
  hat(1, 0);
  EXPECT_EQ(selected(), "left_pose");
  EXPECT_TRUE(poses["left_pose"]);
  EXPECT_TRUE(poses["right_pose"]);
  EXPECT_EQ(pose_calls, before);
}

TEST_F(TaskPriorityTeleopTest, FailedStateRequestsPreserveSelectionAndEnabledTasks)
{
  enter(); seedPoseTransforms(); select(0);
  fail_pose = true;
  select(1);
  EXPECT_EQ(selected(), "left_pose");
  EXPECT_FALSE(poses["right_pose"]);
  disable(0);
  EXPECT_EQ(selected(), "left_pose");
  EXPECT_TRUE(poses["left_pose"]);
}

TEST_F(TaskPriorityTeleopTest, RefusesPoseActivationWithoutMeasurement)
{
  enter(); select(0);
  EXPECT_FALSE(poses["left_pose"]);
  EXPECT_TRUE(selected().empty());
}

TEST_F(TaskPriorityTeleopTest, FailedArmActivationRollsBackBothManagers)
{
  fail_task_switch = true;
  enter();
  EXPECT_FALSE(active());
  EXPECT_EQ(vehicle, original_vehicle);
  EXPECT_EQ(arms["alpha_left_forward_velocity_controller"], "active");
}

TEST_F(TaskPriorityTeleopTest, FailedPoseInitializationLeavesVehicleUnchanged)
{
  fail_pose = true;
  enter();
  EXPECT_FALSE(active());
  EXPECT_EQ(vehicle, original_vehicle);
}

TEST_F(TaskPriorityTeleopTest, UnavailableServiceAbortsAndRestoresState)
{
  unavailableConfigureService();
  enter();
  EXPECT_FALSE(active());
  EXPECT_EQ(vehicle, original_vehicle);
  EXPECT_EQ(arms["alpha_left_forward_velocity_controller"], "active");
}

TEST_F(TaskPriorityTeleopTest, QueuesExitDuringActivation)
{
  exit_during_configure = true;
  enter();
  EXPECT_FALSE(active());
  EXPECT_EQ(vehicle, original_vehicle);
  EXPECT_EQ(arms["task_priority_controller"], "inactive");
}

TEST_F(TaskPriorityTeleopTest, AuvAndManualArmModeExitTaskPriority)
{
  enter(); auv();
  EXPECT_FALSE(active());
  EXPECT_EQ(vehicle, original_vehicle);
  enter(); manual();
  EXPECT_FALSE(active());
  EXPECT_EQ(vehicle, original_vehicle);
}

TEST_F(TaskPriorityTeleopTest, ReducesTaskVelocitiesAndStopsOnLostJoystickOrPose)
{
  enter(); seedPoseTransforms(); select(0); subscribeCommands();
  command();
  EXPECT_NEAR(last_command.linear.x, 0.08, 1e-7);
  EXPECT_NEAR(last_command.linear.z, -0.04, 1e-7);
  EXPECT_NEAR(last_command.angular.z, 0.06, 1e-7);
  command(false, false, true);
  EXPECT_NEAR(last_command.angular.x, 0.06, 1e-7);
  EXPECT_NEAR(last_command.angular.y, -0.04, 1e-7);
  EXPECT_DOUBLE_EQ(last_command.linear.x, 0);
  command(true);
  EXPECT_DOUBLE_EQ(last_command.linear.x, 0);
  EXPECT_DOUBLE_EQ(last_command.angular.z, 0);
  command(false, true);
  EXPECT_DOUBLE_EQ(last_command.linear.x, 0);
}

TEST_F(TaskPriorityTeleopTest, BothArmsInvertPitchAndBaseRoutesRotationToStabilize)
{
  enter(); seedPoseTransforms();
  select(0); subscribeCommands(0); command(false, false, true);
  EXPECT_NEAR(last_command.angular.y, -0.04, 1e-7);
  select(1); subscribeCommands(1); command(false, false, true);
  EXPECT_NEAR(last_command.angular.y, -0.04, 1e-7);
  geometry_msgs::msg::Twist stabilization;
  int stabilization_messages = 0;
  auto stabilization_sub = server->create_subscription<geometry_msgs::msg::TwistStamped>(
    "/task_priority_teleop_test/tasks/stabilize/feedforward", 10,
    [&](geometry_msgs::msg::TwistStamped::SharedPtr msg) {
      stabilization = msg->twist;
      ++stabilization_messages;
    });
  ASSERT_TRUE(waitForStabilizeSubscriber());
  select(2); subscribeCommands(2); command(false, false, true);
  auto drain = [&]() {
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(20);
    while (std::chrono::steady_clock::now() < until) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  };
  drain();
  EXPECT_GT(stabilization_messages, 0);
  EXPECT_DOUBLE_EQ(last_command.angular.x, 0);
  EXPECT_DOUBLE_EQ(last_command.angular.y, 0);
  EXPECT_NEAR(stabilization.angular.x, 0.06, 1e-7);
  EXPECT_NEAR(stabilization.angular.y, 0.04, 1e-7);
  EXPECT_DOUBLE_EQ(stabilization.linear.x, 0);
  EXPECT_DOUBLE_EQ(stabilization.angular.z, 0);
  command(); drain();
  EXPECT_NEAR(last_command.linear.x, 0.08, 1e-7);
  EXPECT_NEAR(last_command.angular.z, 0.06, 1e-7);
  EXPECT_DOUBLE_EQ(stabilization.angular.x, 0);
  EXPECT_DOUBLE_EQ(stabilization.angular.y, 0);
  command(false, false, true); drain();
  command(true, false, true); drain();
  EXPECT_DOUBLE_EQ(stabilization.angular.x, 0);
  EXPECT_DOUBLE_EQ(stabilization.angular.y, 0);
  command(false, false, true); drain();
  command(false, true, true); drain();
  EXPECT_DOUBLE_EQ(stabilization.angular.x, 0);
  EXPECT_DOUBLE_EQ(stabilization.angular.y, 0);
  seedPoseTransforms(); command(false, false, true); drain();
  select(0); drain();
  EXPECT_DOUBLE_EQ(stabilization.angular.x, 0);
  EXPECT_DOUBLE_EQ(stabilization.angular.y, 0);
  select(2); command(false, false, true); drain();
  disable(2); drain();
  EXPECT_TRUE(poses["stabilize"]);
  EXPECT_FALSE(poses["base_pose"]);
  EXPECT_DOUBLE_EQ(stabilization.angular.x, 0);
  EXPECT_DOUBLE_EQ(stabilization.angular.y, 0);
}

TEST_F(TaskPriorityTeleopTest, GripperControllersFollowOnlySelectedArm)
{
  enter(); seedPoseTransforms();
  EXPECT_EQ(arms["alpha_left_gripper_velocity_controller"], "inactive");
  EXPECT_EQ(arms["alpha_right_gripper_velocity_controller"], "inactive");
  select(0);
  EXPECT_EQ(arms["task_priority_controller"], "active");
  EXPECT_EQ(arms["alpha_left_gripper_velocity_controller"], "active");
  EXPECT_EQ(arms["alpha_right_gripper_velocity_controller"], "inactive");
  const int switches = alpha_switch_calls;
  const int requests = pose_calls;
  select(0);
  EXPECT_EQ(alpha_switch_calls, switches);
  EXPECT_EQ(pose_calls, requests);
  select(1);
  EXPECT_TRUE(poses["left_pose"]);
  EXPECT_EQ(arms["alpha_left_gripper_velocity_controller"], "inactive");
  EXPECT_EQ(arms["alpha_right_gripper_velocity_controller"], "active");
  disable(0);  // Disabling a different task leaves the selected right gripper active.
  EXPECT_EQ(selected(), "right_pose");
  EXPECT_EQ(arms["alpha_right_gripper_velocity_controller"], "active");
  select(2);
  EXPECT_EQ(arms["alpha_left_gripper_velocity_controller"], "inactive");
  EXPECT_EQ(arms["alpha_right_gripper_velocity_controller"], "inactive");
}

TEST_F(TaskPriorityTeleopTest, TriggersDriveSelectedGripperInOppositeDirections)
{
  enter(); seedPoseTransforms(); select(0); subscribeGrippers();
  triggers(0, 1);
  EXPECT_NEAR(left_gripper_command, 0.01, 1e-9);
  EXPECT_DOUBLE_EQ(right_gripper_command, 0);
  triggers(1, 0);
  EXPECT_NEAR(left_gripper_command, -0.01, 1e-9);
  triggers(0.25, 0.75);
  EXPECT_NEAR(left_gripper_command, 0.005, 1e-9);
  triggers(1, 1);
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
  triggers(0, 0);
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
  triggers(0, 0.02);
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);  // Trigger deadzone.
  select(1); drainGrippers();
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
  triggers(0, 1, false, false, true);  // LB still permits independent gripper control.
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
  EXPECT_NEAR(right_gripper_command, 0.01, 1e-9);
  select(2); triggers(0, 1);
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
  EXPECT_DOUBLE_EQ(right_gripper_command, 0);
}

TEST_F(TaskPriorityTeleopTest, GripperStopsOnLostJoystickPoseInvalidTriggersAndDisable)
{
  enter(); seedPoseTransforms(); select(0); subscribeGrippers();
  triggers(0, 1);
  EXPECT_GT(left_gripper_command, 0);
  triggers(0, 1, true);
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
  triggers(0, 1, false, true);
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
  seedPoseTransforms();
  triggers(0, std::numeric_limits<double>::quiet_NaN());
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
  triggers(0, std::numeric_limits<double>::infinity());
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
  triggers(0, 1, false, false, false, true);
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
  triggers(0, 1);
  disable(0); drainGrippers();
  EXPECT_TRUE(selected().empty());
  EXPECT_EQ(arms["alpha_left_gripper_velocity_controller"], "inactive");
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
}

TEST_F(TaskPriorityTeleopTest, FailedGripperSwitchPreservesPreviousArmSelection)
{
  enter(); seedPoseTransforms(); select(0);
  fail_right_gripper_switch = true;
  select(1);
  EXPECT_EQ(selected(), "left_pose");
  EXPECT_EQ(arms["alpha_left_gripper_velocity_controller"], "active");
  EXPECT_EQ(arms["alpha_right_gripper_velocity_controller"], "inactive");
  fail_right_gripper_switch = false;
  const int requests = pose_calls;
  select(1);  // Pose is already enabled; retry only the gripper switch.
  EXPECT_EQ(selected(), "right_pose");
  EXPECT_EQ(pose_calls, requests);
}

TEST_F(TaskPriorityTeleopTest, ExitDuringGripperSwitchStopsBothGrippersAndRestoresVehicle)
{
  enter(); seedPoseTransforms(); select(0); subscribeGrippers(); triggers(0, 1);
  exit_during_gripper_switch = true;
  select(1); drainGrippers();
  EXPECT_FALSE(active());
  EXPECT_EQ(arms["task_priority_controller"], "inactive");
  EXPECT_EQ(arms["alpha_left_gripper_velocity_controller"], "inactive");
  EXPECT_EQ(arms["alpha_right_gripper_velocity_controller"], "inactive");
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
  EXPECT_DOUBLE_EQ(right_gripper_command, 0);
  EXPECT_EQ(vehicle, original_vehicle);
}

TEST_F(TaskPriorityTeleopTest, AuvModeStopsSelectedGripper)
{
  enter(); seedPoseTransforms(); select(1); subscribeGrippers(); triggers(0, 1);
  auv(); drainGrippers();
  EXPECT_FALSE(active());
  EXPECT_EQ(arms["alpha_right_gripper_velocity_controller"], "inactive");
  EXPECT_DOUBLE_EQ(right_gripper_command, 0);
}
