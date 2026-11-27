#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/expand_topic_or_service_name.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <task_priority_kinematic_control/msg/task_state.hpp>
#include "sura_task_priority_actions/action/grasp.hpp"
#include "sura_task_priority_actions/grasp_logic.hpp"

namespace sura_task_priority_actions
{
using PoseStamped = geometry_msgs::msg::PoseStamped;
using TaskState = task_priority_kinematic_control::msg::TaskState;
using Action = action::Grasp;
using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
using GoalHandlePtr = std::shared_ptr<GoalHandle>;
using Steady = std::chrono::steady_clock;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class GraspServer : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit GraspServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : LifecycleNode("grasp_action_server", options)
  {
    declare_parameter<std::string>("robot_namespace", "cirtesub");
    declare_parameter<std::string>("action_name", "");
    declare_parameter<std::string>("world_frame", "world_ned");
    declare_parameter("settle_time_sec", 0.5);
    declare_parameter("state_max_age_sec", 0.5);
    declare_parameter("object_pose_max_age_sec", 1.0);
    declare_parameter("control_rate_hz", 20.0);
    declare_parameter("tf_timeout_sec", 0.05);
    declare_parameter("hold_confirmation_timeout_sec", 1.0);
    declare_parameter("target_ack_position_tolerance", 1e-5);
    declare_parameter("target_ack_orientation_tolerance", 1e-5);
    for (const auto & name : {"left", "right"}) {
      const std::string prefix = std::string("arms.") + name;
      declare_parameter<std::string>(prefix + ".target_topic", "");
      declare_parameter<std::string>(prefix + ".state_topic", "");
      declare_parameter(prefix + ".task_id", std::string(name) + "_pose");
    }
  }

private:
  struct Arm
  {
    std::string target_topic, state_topic, task_id;
    rclcpp_lifecycle::LifecyclePublisher<PoseStamped>::SharedPtr publisher;
    rclcpp::Subscription<TaskState>::SharedPtr subscription;
    TaskState::SharedPtr state;
    Steady::time_point received;
    uint64_t sequence{0};
  };
  enum class Terminal {Aborted, Canceled};
  struct Run
  {
    GoalHandlePtr handle;
    size_t arm;
    Steady::time_point started;
    std::optional<PoseStamped> command;
    std::optional<int64_t> last_object_stamp;
    uint64_t command_sequence{0};
    PoseError error{std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::quiet_NaN()};
    ConvergenceMonitor convergence;
    bool stopping{false};
    Terminal terminal{Terminal::Aborted};
    std::string reason;
    Steady::time_point stop_started;
    std::optional<PoseStamped> hold;
    uint64_t hold_sequence{0};
  };

  static double seconds(Steady::time_point time)
  {return std::chrono::duration<double>(time.time_since_epoch()).count();}
  static double elapsed(Steady::time_point from, Steady::time_point to)
  {return std::chrono::duration<double>(to - from).count();}

  std::string resolve(const std::string & topic) const
  {return rclcpp::expand_topic_or_service_name(topic, get_name(), get_namespace());}

  double positive_parameter(const std::string & name)
  {
    const double value = get_parameter(name).as_double();
    if (!positive_finite(value)) {throw std::invalid_argument(name + " must be finite and positive");}
    return value;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    try {
      std::string robot = get_parameter("robot_namespace").as_string();
      while (!robot.empty() && robot.front() == '/') {robot.erase(0, 1);}
      while (!robot.empty() && robot.back() == '/') {robot.pop_back();}
      const std::string root = robot.empty() ? "" : "/" + robot;
      world_frame_ = get_parameter("world_frame").as_string();
      if (world_frame_.empty() || world_frame_.front() == '/' ||
        world_frame_.find_first_of(" \t\r\n") != std::string::npos)
      {throw std::invalid_argument("world_frame must be a nonempty TF frame without leading slash");}
      settle_time_ = positive_parameter("settle_time_sec");
      state_age_ = positive_parameter("state_max_age_sec");
      object_age_ = positive_parameter("object_pose_max_age_sec");
      hold_timeout_ = positive_parameter("hold_confirmation_timeout_sec");
      ack_position_ = positive_parameter("target_ack_position_tolerance");
      ack_orientation_ = positive_parameter("target_ack_orientation_tolerance");
      tf_timeout_ = positive_parameter("tf_timeout_sec");
      const double rate = positive_parameter("control_rate_hz");
      if (rate > 1000.0) {throw std::invalid_argument("control_rate_hz must be <= 1000");}
      for (size_t i = 0; i < arms_.size(); ++i) {
        const std::string name = i == 0 ? "left" : "right";
        const std::string prefix = "arms." + name;
        auto & arm = arms_[i];
        arm.task_id = get_parameter(prefix + ".task_id").as_string();
        if (arm.task_id.empty()) {throw std::invalid_argument(prefix + ".task_id is empty");}
        auto target = get_parameter(prefix + ".target_topic").as_string();
        auto state = get_parameter(prefix + ".state_topic").as_string();
        const auto base = root + "/alpha/controller/task_priority/tasks/" + arm.task_id;
        arm.target_topic = resolve(target.empty() ? base + "/target" : target);
        arm.state_topic = resolve(state.empty() ? base + "/state" : state);
        arm.publisher = create_publisher<PoseStamped>(arm.target_topic, rclcpp::QoS(1).reliable());
        arm.subscription = create_subscription<TaskState>(
          arm.state_topic, rclcpp::QoS(10).reliable(),
          [this, i](TaskState::SharedPtr msg) {
            if (msg->id != arms_[i].task_id) {return;}
            arms_[i].state = std::move(msg);
            arms_[i].received = Steady::now();
            ++arms_[i].sequence;
            advance(false);
          });
      }
      if (arms_[0].target_topic == arms_[1].target_topic ||
        arms_[0].state_topic == arms_[1].state_topic || arms_[0].task_id == arms_[1].task_id)
      {throw std::invalid_argument("Left and right task endpoints and IDs must be distinct");}
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      // C++ TransformListener dedicates its own callback group and executor to TF.
      // Action, lifecycle, state and object callbacks stay serialized in the default group.
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, shared_from_this(), true);
      std::string action_name = get_parameter("action_name").as_string();
      action_name = resolve(action_name.empty() ? root + "/manipulation/grasp" : action_name);
      server_ = rclcpp_action::create_server<Action>(
        this, action_name,
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> goal) {
          return accept_goal(*goal);
        },
        [this](const GoalHandlePtr handle) {
          return current_ && current_->handle == handle ?
                 rclcpp_action::CancelResponse::ACCEPT : rclcpp_action::CancelResponse::REJECT;
        },
        [this](const GoalHandlePtr handle) {start(handle);});
      timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / rate)),
        [this]() {advance(true);});
      RCLCPP_INFO(get_logger(), "Configured %s; activate lifecycle before sending goals", action_name.c_str());
      return CallbackReturn::SUCCESS;
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "Configuration failed: %s", error.what());
      release_resources();
      return CallbackReturn::FAILURE;
    }
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    for (auto & arm : arms_) {arm.publisher->on_activate();}
    active_ = true;
    return CallbackReturn::SUCCESS;
  }

  void deactivate_run(const std::string & reason)
  {
    if (current_) {
      if (!current_->stopping) {begin_stop(Terminal::Aborted, reason);}
      // Lifecycle transitions cannot block waiting for callbacks in their own group.
      if (current_) {finish_stop(false);}
    }
    active_ = false;
    reserved_ = false;
    for (auto & arm : arms_) {
      if (arm.publisher) {arm.publisher->on_deactivate();}
    }
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {deactivate_run("Server deactivated"); return CallbackReturn::SUCCESS;}
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {deactivate_run("Server cleaned up"); release_resources(); return CallbackReturn::SUCCESS;}
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {deactivate_run("Server shutting down"); release_resources(); return CallbackReturn::SUCCESS;}
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override
  {deactivate_run("Lifecycle error"); release_resources(); return CallbackReturn::SUCCESS;}

  void release_resources()
  {
    object_subscription_.reset(); timer_.reset(); server_.reset();
    tf_listener_.reset(); tf_buffer_.reset();
    for (auto & arm : arms_) {arm = Arm{};}
    active_ = false; reserved_ = false;
  }

  bool measured_pose(size_t index, Steady::time_point now, PoseStamped & pose) const
  {
    const auto & arm = arms_[index];
    if (!arm.state || elapsed(arm.received, now) > state_age_ || !arm.state->has_frame_pose) {
      return false;
    }
    pose.header.frame_id = world_frame_;
    // TaskState.frame_id is the controlled link, not the reference of frame_pose.
    pose.header.stamp = this->now();
    pose.pose = arm.state->frame_pose;
    return normalize_pose(pose.pose);
  }

  bool ready(size_t index, Steady::time_point now) const
  {
    PoseStamped measured;
    return measured_pose(index, now, measured) && arms_[index].state->enabled && arms_[index].state->active;
  }

  rclcpp_action::GoalResponse accept_goal(const Action::Goal & goal)
  {
    std::string reason;
    if (!active_) {reason = "Lifecycle server is not active";}
    else if (reserved_ || current_) {reason = "Another grasp goal is active";}
    else if (goal.arm != "left" && goal.arm != "right") {reason = "arm must be left or right";}
    else if (!positive_finite(goal.position_threshold) || !positive_finite(goal.orientation_threshold) ||
      !positive_finite(goal.timeout_sec)) {reason = "Thresholds and timeout must be finite and positive";}
    else {
      try {
        if (goal.object_pose_topic.empty()) {throw std::invalid_argument("object_pose_topic is empty");}
        const auto topic = resolve(goal.object_pose_topic);
        for (const auto & arm : arms_) {
          if (topic == arm.target_topic) {throw std::invalid_argument("Object topic cannot be a target topic");}
        }
        const size_t index = goal.arm == "left" ? 0 : 1;
        if (!ready(index, Steady::now())) {reason = "Selected task is inactive or has no fresh valid state";}
        else if (arms_[index].publisher->get_subscription_count() == 0) {
          reason = "Selected target topic has no subscriber";
        }
      } catch (const std::exception & error) {reason = error.what();}
    }
    if (!reason.empty()) {
      RCLCPP_WARN(get_logger(), "Rejected grasp: %s", reason.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    reserved_ = true;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void start(const GoalHandlePtr handle)
  {
    current_ = std::make_unique<Run>();
    current_->handle = handle;
    current_->arm = handle->get_goal()->arm == "left" ? 0 : 1;
    current_->started = Steady::now();
    const auto generation = ++generation_;
    try {
      // Volatile QoS intentionally waits for a new observation after acceptance.
      object_subscription_ = create_subscription<PoseStamped>(
        resolve(handle->get_goal()->object_pose_topic), rclcpp::SensorDataQoS(),
        [this, generation](PoseStamped::SharedPtr msg) {
          if (current_ && generation == generation_) {object_pose(*msg);}
        });
      if (!active_) {begin_stop(Terminal::Aborted, "Server became inactive before goal execution");}
    } catch (const std::exception & error) {
      begin_stop(Terminal::Aborted, std::string("Cannot subscribe to object: ") + error.what());
    }
  }

  geometry_msgs::msg::TransformStamped object_transform(const PoseStamped & msg)
  {
    const auto started = Steady::now();
    const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());
    while (true) {
      try {
        // Do not use Buffer's ROS-clock timeout: it may never expire when /clock pauses.
        return tf_buffer_->lookupTransform(world_frame_, msg.header.frame_id, stamp);
      } catch (const tf2::TransformException &) {
        const auto now = Steady::now();
        if (!rclcpp::ok() || elapsed(started, now) >= tf_timeout_ ||
          elapsed(current_->started, now) >= current_->handle->get_goal()->timeout_sec)
        {throw;}
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
  }

  void object_pose(const PoseStamped & msg)
  {
    if (!current_ || current_->stopping) {return;}
    advance(false, false);
    if (!current_ || current_->stopping) {return;}
    PoseStamped target = msg;
    try {
      const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());
      const double age = (get_clock()->now() - stamp).seconds();
      if (msg.header.frame_id.empty() || stamp.nanoseconds() == 0 || age > object_age_ || age < -0.1 ||
        (current_->last_object_stamp && stamp.nanoseconds() <= *current_->last_object_stamp) ||
        !normalize_pose(target.pose))
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Ignoring invalid, stale or out-of-order object pose");
        return;
      }
      if (msg.header.frame_id != world_frame_) {
        const auto transform = object_transform(msg);
        PoseStamped transformed;
        tf2::doTransform(target, transformed, transform);
        target = std::move(transformed);
        target.header.frame_id = world_frame_;
        target.header.stamp = msg.header.stamp;
      }
      if (!normalize_pose(target.pose)) {return;}
      const double transformed_age = (get_clock()->now() - stamp).seconds();
      if (transformed_age > object_age_ || transformed_age < -0.1) {return;}
      // A TF wait must not let a newly expired goal send another motion target.
      advance(false, false);
      if (!current_ || current_->stopping) {return;}
      current_->last_object_stamp = stamp.nanoseconds();
      if (current_->command && within(pose_error(current_->command->pose, target.pose), 1e-9, 1e-9)) {
        return;
      }
      auto & arm = arms_[current_->arm];
      current_->command = target;
      current_->command_sequence = arm.sequence;
      arm.publisher->publish(target);
      // Reset dwell immediately if this updated objective is no longer close.
      evaluate_tracking();
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Ignoring pose without TF: %s", error.what());
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Ignoring object pose: %s", error.what());
    }
  }

  bool target_reflected(const PoseStamped & command, uint64_t sequence) const
  {
    const auto & arm = arms_[current_->arm];
    if (arm.sequence <= sequence || !arm.state || arm.state->target.size() != 7) {return false;}
    const auto & v = arm.state->target;
    geometry_msgs::msg::Pose echoed;
    echoed.position.x = v[0]; echoed.position.y = v[1]; echoed.position.z = v[2];
    echoed.orientation.x = v[3]; echoed.orientation.y = v[4];
    echoed.orientation.z = v[5]; echoed.orientation.w = v[6];
    return normalize_pose(echoed) && within(pose_error(command.pose, echoed), ack_position_, ack_orientation_);
  }

  void evaluate_tracking()
  {
    if (!current_ || !current_->command || current_->stopping) {return;}
    PoseStamped measured;
    const auto now = Steady::now();
    if (!measured_pose(current_->arm, now, measured)) {return;}
    current_->error = pose_error(current_->command->pose, measured.pose);
    const auto & goal = *current_->handle->get_goal();
    if (current_->convergence.update(current_->error, goal.position_threshold, goal.orientation_threshold,
      target_reflected(*current_->command, current_->command_sequence), seconds(now), settle_time_))
    {
      auto result = result_for(true, "Target reached and stable");
      current_->handle->succeed(result);
      clear_run();
    }
  }

  void advance(bool feedback, bool allow_tracking = true)
  {
    if (!current_) {return;}
    const auto now = Steady::now();
    if (current_->stopping) {
      if (current_->hold && ready(current_->arm, now) &&
        target_reflected(*current_->hold, current_->hold_sequence)) {finish_stop(true);}
      else if (elapsed(current_->stop_started, now) >= hold_timeout_) {finish_stop(false);}
      else if (feedback) {publish_feedback();}
      return;
    }
    if (current_->handle->is_canceling()) {begin_stop(Terminal::Canceled, "Grasp canceled"); return;}
    if (elapsed(current_->started, now) >= current_->handle->get_goal()->timeout_sec) {
      begin_stop(Terminal::Aborted, "Grasp timeout"); return;
    }
    if (!active_ || !ready(current_->arm, now)) {
      begin_stop(Terminal::Aborted, "Task became inactive or its measured state is stale/invalid"); return;
    }
    if (allow_tracking) {evaluate_tracking();}
    if (feedback && current_) {publish_feedback();}
  }

  void begin_stop(Terminal terminal, const std::string & reason)
  {
    if (!current_ || current_->stopping) {return;}
    current_->stopping = true;
    current_->terminal = terminal;
    current_->reason = reason;
    current_->stop_started = Steady::now();
    object_subscription_.reset();
    auto & arm = arms_[current_->arm];
    PoseStamped hold;
    if (active_ && ready(current_->arm, Steady::now()) &&
      measured_pose(current_->arm, Steady::now(), hold) && arm.publisher->get_subscription_count() > 0)
    {
      current_->hold = hold;
      current_->hold_sequence = arm.sequence;
      arm.publisher->publish(hold);
    } else {finish_stop(false);}
  }

  std::shared_ptr<Action::Result> result_for(bool success, const std::string & message) const
  {
    auto result = std::make_shared<Action::Result>();
    result->success = success;
    result->message = message;
    result->final_position_error = current_->error.position;
    result->final_orientation_error = current_->error.orientation;
    return result;
  }

  void finish_stop(bool confirmed)
  {
    if (!current_) {return;}
    std::string message = current_->reason;
    if (confirmed) {message += "; hold target confirmed by controller";}
    else if (current_->hold) {message += "; hold target sent but NOT confirmed; stopping is unconfirmed";}
    else {message += "; hold target could NOT be sent; stopping is unconfirmed";}
    auto result = result_for(false, message);
    if (current_->terminal == Terminal::Canceled || current_->handle->is_canceling()) {
      current_->handle->canceled(result);
    }
    else {current_->handle->abort(result);}
    clear_run();
  }

  void publish_feedback()
  {
    if (!current_ || !current_->handle->is_active()) {return;}
    auto feedback = std::make_shared<Action::Feedback>();
    const auto now = Steady::now();
    feedback->phase = current_->stopping ? "STOPPING" : (!current_->command ? "WAITING_FOR_OBJECT" :
      (current_->convergence.settling() ? "SETTLING" : "TRACKING"));
    if (current_->command) {feedback->target_pose = *current_->command;}
    measured_pose(current_->arm, now, feedback->measured_pose);
    feedback->position_error = current_->error.position;
    feedback->orientation_error = current_->error.orientation;
    feedback->elapsed_sec = elapsed(current_->started, now);
    current_->handle->publish_feedback(feedback);
  }

  void clear_run()
  {
    object_subscription_.reset();
    current_.reset(); reserved_ = false; ++generation_;
  }

  std::array<Arm, 2> arms_;
  bool active_{false}, reserved_{false};
  uint64_t generation_{0};
  std::string world_frame_;
  double settle_time_{0.5}, state_age_{0.5}, object_age_{1.0}, hold_timeout_{1.0};
  double ack_position_{1e-5}, ack_orientation_{1e-5}, tf_timeout_{0.05};
  std::unique_ptr<Run> current_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::Subscription<PoseStamped>::SharedPtr object_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace sura_task_priority_actions

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sura_task_priority_actions::GraspServer>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
