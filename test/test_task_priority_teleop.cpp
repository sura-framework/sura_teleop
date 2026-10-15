#define SURA_TELEOP_NO_MAIN
#include "../src/cirtesub_teleop.cpp"
#include <gtest/gtest.h>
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

  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    server = std::make_shared<rclcpp::Node>("task_teleop_fake_managers");
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      rclcpp::Parameter("joy_topic", "/task_priority_teleop_test/joy"),
      rclcpp::Parameter("controller_switch_service", "/task_priority_teleop_test/vehicle/controller_manager/switch_controller"),
      rclcpp::Parameter("controller_list_service", "/task_priority_teleop_test/vehicle/controller_manager/list_controllers"),
      rclcpp::Parameter("alpha_controller_switch_service", "/task_priority_teleop_test/alpha/controller_manager/switch_controller"),
      rclcpp::Parameter("alpha_controller_list_service", "/task_priority_teleop_test/alpha/controller_manager/list_controllers"),
      rclcpp::Parameter("task_priority_controller.set_task_enabled_service", "/task_priority_teleop_test/set_task_enabled"),
      rclcpp::Parameter("task_priority_controller.task_topic_prefix", "/task_priority_teleop_test/tasks"),
      rclcpp::Parameter("depth_hold_controller.enable_roll_pitch_service", "/task_priority_teleop_test/depth_hold/enable_roll_pitch"),
      rclcpp::Parameter("body_force_controller.command_topic", "/task_priority_teleop_test/body_force"),
      rclcpp::Parameter("body_velocity_controller.setpoint_topic", "/task_priority_teleop_test/vehicle/setpoint"),
      rclcpp::Parameter("position_hold_controller.feedforward_topic", "/task_priority_teleop_test/position_hold"),
      rclcpp::Parameter("stabilize_controller.feedforward_topic", "/task_priority_teleop_test/stabilize"),
      rclcpp::Parameter("depth_hold_controller.feedforward_topic", "/task_priority_teleop_test/depth_hold"),
      rclcpp::Parameter("alpha_left_gripper_velocity_controller.command_topic", "/task_priority_teleop_test/gripper/left"),
      rclcpp::Parameter("alpha_right_gripper_velocity_controller.command_topic", "/task_priority_teleop_test/gripper/right")});
    teleop = std::make_shared<CirtesubTeleop>(options);
    teleop->timer_->cancel();
    teleop->alpha_forward_timer_->cancel();
    teleop->alpha_cartesian_timer_->cancel();
    teleop->task_timer_->cancel();
    vehicle = {{"body_force", "active"}, {"depth_hold", "inactive"},
      {"body_velocity", "inactive"}, {"stabilize", "active"}, {"position_hold", "inactive"}};
    for (const auto & name : teleop->getAllAlphaControllerNames()) {arms[name] = "inactive";}
    arms["task_priority_controller"] = "unconfigured";
    arms["alpha_left_forward_velocity_controller"] = "active";
    original_vehicle = vehicle;
    original_arms = arms;
    for (const auto & task : teleop->task_pose_controls_) {poses[task.id] = true;}
    addManager("/task_priority_teleop_test/vehicle/controller_manager", vehicle, false);
    addManager("/task_priority_teleop_test/alpha/controller_manager", arms, true);
    services.push_back(server->create_service<Configure>(
      "/task_priority_teleop_test/alpha/controller_manager/configure_controller",
      [this](Configure::Request::SharedPtr request, Configure::Response::SharedPtr response) {
        ++configure_calls;
        arms[request->name] = "inactive";
        response->ok = true;
        if (exit_during_configure) {teleop->requestTaskPriorityExit();}
      }));
    services.push_back(server->create_service<Enable>("/task_priority_teleop_test/set_task_enabled",
      [this](Enable::Request::SharedPtr request, Enable::Response::SharedPtr response) {
        ++pose_calls;
        response->success = !fail_pose;
        if (response->success) {poses[request->task_id] = request->enabled;}
      }));
    services.push_back(server->create_service<rcl_interfaces::srv::GetParameters>(
      "/task_priority_teleop_test/alpha/task_priority_controller/get_parameters",
      [this](rcl_interfaces::srv::GetParameters::Request::SharedPtr,
        rcl_interfaces::srv::GetParameters::Response::SharedPtr response) {
        for (const auto & task : teleop->task_nominal_controls_) {
          rcl_interfaces::msg::ParameterValue joints, target;
          joints.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING_ARRAY;
          for (const auto * name : {"b", "c", "d", "e"}) {joints.string_array_value.push_back(task.id + "/" + name);}
          target.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE_ARRAY;
          target.double_array_value = {1,2,3,4};
          response->values.push_back(joints);
          response->values.push_back(target);
        }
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
    for (size_t i = 0; i < 2; ++i) {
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
    ASSERT_TRUE(teleop->list_controllers_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->alpha_list_controllers_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->alpha_switch_controller_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->task_configure_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->task_enabled_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->switch_controller_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->task_parameters_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->depth_hold_enable_roll_pitch_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->task_stabilize_disable_client_->wait_for_service(std::chrono::seconds(2)));
    ASSERT_TRUE(teleop->task_stabilize_enable_client_->wait_for_service(std::chrono::seconds(2)));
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
      teleop->task_tf_buffer_->setTransform(transform, "test", true);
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
  void manual() {teleop->setAlphaControllerMode(CirtesubTeleop::AlphaControllerMode::Joint); settle();}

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
    teleop->task_joint_state_ = state;
    teleop->task_joint_state_time_ = std::chrono::steady_clock::now();
  }
  void nominalJoystick(bool moving, bool stale = false)
  {
    auto joy = std::make_shared<sensor_msgs::msg::Joy>();
    joy->axes.resize(8); joy->buttons.resize(11);
    joy->axes[2] = 1; joy->axes[5] = -1;  // RT only: gripper opens.
    joy->axes[3] = moving ? 0.3 : 0;  // B joint in the default mapping.
    teleop->last_joy_msg_ = joy;
    teleop->task_last_joy_time_ = std::chrono::steady_clock::now() -
      (stale ? std::chrono::seconds(1) : std::chrono::seconds(0));
    const auto before = nominal_messages.at(static_cast<size_t>(selectedNominal()));
    teleop->taskPriorityTimerCallback();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (nominal_messages.at(static_cast<size_t>(selectedNominal())) == before &&
      std::chrono::steady_clock::now() < deadline) {executor.spin_some();}
    ASSERT_GT(nominal_messages.at(static_cast<size_t>(selectedNominal())), before);
    drainGrippers();
  }
  void loseJointMeasurements() {teleop->task_joint_state_.reset();}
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
    while ((teleop->alpha_left_gripper_velocity_command_pub_->get_subscription_count() == 0 ||
      teleop->alpha_right_gripper_velocity_command_pub_->get_subscription_count() == 0) &&
      std::chrono::steady_clock::now() < deadline) {executor.spin_some();}
    ASSERT_GT(teleop->alpha_left_gripper_velocity_command_pub_->get_subscription_count(), 0U);
    ASSERT_GT(teleop->alpha_right_gripper_velocity_command_pub_->get_subscription_count(), 0U);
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
};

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
  enter(); nominalToggle(1); subscribeGrippers();
  EXPECT_EQ(nominal_commands[1].position, (std::vector<double>{1,2,3,4}));
  seedJoints(0.2); nominalJoystick(true);
  for (size_t i = 0; i < 4; ++i) {EXPECT_NEAR(nominal_commands[1].position[i], 0.2 + 0.1 * i, 1e-12);}
  EXPECT_NEAR(nominal_commands[1].velocity[0], 0.3, 1e-7);
  EXPECT_GT(right_gripper_command, 0);
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
  seedJoints(0.3); nominalJoystick(false);
  const auto held = nominal_commands[1].position;
  EXPECT_EQ(nominal_commands[1].velocity, (std::vector<double>{0,0,0,0}));
  seedJoints(0.7); nominalJoystick(false);
  EXPECT_EQ(nominal_commands[1].position, held);
  nominalJoystick(true); nominalJoystick(true, true);
  EXPECT_EQ(nominal_commands[1].velocity, (std::vector<double>{0,0,0,0}));
  EXPECT_DOUBLE_EQ(right_gripper_command, 0);
  nominalToggle(1); nominalToggle(1);
  EXPECT_EQ(nominal_commands[1].position, (std::vector<double>{1,2,3,4}));
  EXPECT_EQ(arms["alpha_right_forward_velocity_controller"], "inactive");
}

TEST_F(TaskPriorityTeleopTest, NominalActivationRequiresTargetConfirmation)
{
  enter();
  drainCallbacks();
  confirm_nominal_target = false;
  nominalToggle(0);
  EXPECT_FALSE(poses["left_arm_nominal"]);
  EXPECT_EQ(selectedNominal(), -1);
}

TEST_F(TaskPriorityTeleopTest, LostJointsStopNominalAndSelectingPoseStopsJointFeedforward)
{
  enter(); nominalToggle(0); subscribeGrippers();
  seedJoints(); nominalJoystick(true);
  loseJointMeasurements(); nominalJoystick(true);
  EXPECT_EQ(nominal_commands[0].velocity, (std::vector<double>{0,0,0,0}));
  EXPECT_DOUBLE_EQ(left_gripper_command, 0);
  seedJoints(); nominalJoystick(true);
  seedPoseTransforms(); select(1); drainCallbacks();
  EXPECT_EQ(selectedNominal(), -1);
  EXPECT_EQ(selected(), "right_pose");
  EXPECT_TRUE(poses["left_arm_nominal"]);
  EXPECT_EQ(nominal_commands[0].velocity, (std::vector<double>{0,0,0,0}));
}

TEST_F(TaskPriorityTeleopTest, FailedNominalGripperSelectionPreservesPreviousPose)
{
  enter(); seedPoseTransforms(); select(0);
  fail_right_gripper_switch = true;
  nominalToggle(1);
  EXPECT_EQ(selected(), "left_pose");
  EXPECT_EQ(selectedNominal(), -1);
  EXPECT_EQ(arms["alpha_left_gripper_velocity_controller"], "active");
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
