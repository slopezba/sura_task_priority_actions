#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/expand_topic_or_service_name.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include "sura_task_priority_actions/action/gripper_command.hpp"

namespace sura_task_priority_actions
{
using Gripper = action::GripperCommand;
using Handle = rclcpp_action::ServerGoalHandle<Gripper>;
using Steady = std::chrono::steady_clock;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class GripperServer : public rclcpp_lifecycle::LifecycleNode
{
public:
  GripperServer() : LifecycleNode("gripper_action_server")
  {
    declare_parameter<std::string>("robot_namespace", "cirtesub");
    declare_parameter<std::string>("action_name", "");
    declare_parameter<std::string>("joint_states_topic", "");
    declare_parameter("control_rate_hz", 50.0);
    declare_parameter("state_max_age_sec", 0.5);
    declare_parameter("startup_grace_sec", 0.3);
    for (const auto & side : {"left", "right"}) {
      const std::string p = std::string("arms.") + side;
      declare_parameter<std::string>(p + ".joint_name", "");
      declare_parameter<std::string>(p + ".command_topic", "");
      declare_parameter(p + ".min_position", 0.0);
      declare_parameter(p + ".max_position", 0.015);
      declare_parameter(p + ".max_speed", 0.01);
      // Positive axis_a opens the jaws in the current URDF.
      declare_parameter(p + ".close_at_upper_limit", false);
    }
  }

private:
  struct Arm
  {
    std::string joint, topic;
    double lower{0.0}, upper{0.015}, max_speed{0.01};
    bool close_at_upper{false}, valid{false};
    double position{std::numeric_limits<double>::quiet_NaN()};
    Steady::time_point received;
    int64_t last_stamp{0};
    uint64_t sequence{0};
    rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub;
  };
  struct Run
  {
    std::shared_ptr<Handle> handle;
    size_t arm;
    double velocity;
    Steady::time_point started, stationary_since;
    bool monitoring{false};
    double minimum{0.0}, maximum{0.0};
    uint64_t sequence{0};
  };
  static double elapsed(Steady::time_point start, Steady::time_point end)
  {return std::chrono::duration<double>(end - start).count();}
  static bool positive(double x) {return std::isfinite(x) && x > 0.0;}
  std::string resolve(const std::string & name) const
  {return rclcpp::expand_topic_or_service_name(name, get_name(), get_namespace());}

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    try {
      auto robot = get_parameter("robot_namespace").as_string();
      while (!robot.empty() && robot.front() == '/') {robot.erase(0, 1);}
      while (!robot.empty() && robot.back() == '/') {robot.pop_back();}
      const auto root = robot.empty() ? std::string{} : "/" + robot;
      state_age_ = get_parameter("state_max_age_sec").as_double();
      startup_grace_ = get_parameter("startup_grace_sec").as_double();
      const double rate = get_parameter("control_rate_hz").as_double();
      if (!positive(state_age_) || !std::isfinite(startup_grace_) || startup_grace_ < 0.0 ||
        !positive(rate) || rate > 1000.0)
      {throw std::invalid_argument("Invalid state age, startup grace or control rate");}
      for (size_t i = 0; i < arms_.size(); ++i) {
        auto & arm = arms_[i];
        const std::string side = i == 0 ? "left" : "right";
        const auto p = "arms." + side;
        arm.joint = get_parameter(p + ".joint_name").as_string();
        if (arm.joint.empty()) {
          arm.joint = (robot.empty() ? "" : robot + "/") + "alpha_" + side + "/axis_a";
        }
        arm.topic = get_parameter(p + ".command_topic").as_string();
        arm.topic = resolve(arm.topic.empty() ? root +
          "/alpha/controller/alpha_" + side + "_gripper_velocity_controller/commands" : arm.topic);
        arm.lower = get_parameter(p + ".min_position").as_double();
        arm.upper = get_parameter(p + ".max_position").as_double();
        arm.max_speed = get_parameter(p + ".max_speed").as_double();
        arm.close_at_upper = get_parameter(p + ".close_at_upper_limit").as_bool();
        if (!std::isfinite(arm.lower) || !std::isfinite(arm.upper) ||
          arm.lower >= arm.upper || !positive(arm.max_speed))
        {throw std::invalid_argument("Invalid limits or maximum speed for " + side);}
        arm.pub = create_publisher<std_msgs::msg::Float64MultiArray>(
          arm.topic, rclcpp::QoS(1).reliable().durability_volatile());
      }
      if (arms_[0].joint == arms_[1].joint || arms_[0].topic == arms_[1].topic) {
        throw std::invalid_argument("Left and right joints and command topics must be distinct");
      }
      auto states = get_parameter("joint_states_topic").as_string();
      states_ = create_subscription<sensor_msgs::msg::JointState>(
        resolve(states.empty() ? root + "/joint_states" : states), rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {receive(*msg);});
      auto name = get_parameter("action_name").as_string();
      name = resolve(name.empty() ? root + "/manipulation/gripper_command" : name);
      server_ = rclcpp_action::create_server<Gripper>(this, name,
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Gripper::Goal> goal) {
          return accept(*goal);
        },
        [this](std::shared_ptr<Handle> handle) {
          return run_ && run_->handle == handle ? rclcpp_action::CancelResponse::ACCEPT :
                 rclcpp_action::CancelResponse::REJECT;
        },
        [this](std::shared_ptr<Handle> handle) {start(handle);});
      timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / rate)),
        [this]() {advance();});
      RCLCPP_INFO(get_logger(), "Configured %s", name.c_str());
      return CallbackReturn::SUCCESS;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Gripper configuration failed: %s", e.what());
      release();
      return CallbackReturn::FAILURE;
    }
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    for (auto & arm : arms_) {arm.pub->on_activate();}
    active_ = true;
    return CallbackReturn::SUCCESS;
  }
  void stop(const std::string & reason)
  {
    if (run_) {finish(false, false, false, reason);}
    active_ = false;
    reserved_ = false;
    for (auto & arm : arms_) {if (arm.pub) {arm.pub->on_deactivate();}}
  }
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {stop("Server deactivated"); return CallbackReturn::SUCCESS;}
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {stop("Server cleaned up"); release(); return CallbackReturn::SUCCESS;}
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {stop("Server shutting down"); release(); return CallbackReturn::SUCCESS;}
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override
  {stop("Lifecycle error"); release(); return CallbackReturn::SUCCESS;}
  void release()
  {
    timer_.reset(); server_.reset(); states_.reset();
    for (auto & arm : arms_) {arm = Arm{};}
    active_ = reserved_ = false;
  }

  void receive(const sensor_msgs::msg::JointState & msg)
  {
    const auto received = Steady::now();
    // A late sample must not hide a feedback outage if the timer was delayed too.
    if (run_ && !fresh(arms_[run_->arm], received)) {
      finish(false, false, false, "Joint position stale or invalid");
    }
    const int64_t stamp = rclcpp::Time(msg.header.stamp, get_clock()->get_clock_type()).nanoseconds();
    const double age = (now().nanoseconds() - stamp) * 1e-9;
    for (auto & arm : arms_) {
      const auto found = std::find(msg.name.begin(), msg.name.end(), arm.joint);
      if (found == msg.name.end()) {continue;}
      const auto index = static_cast<size_t>(std::distance(msg.name.begin(), found));
      if (index >= msg.position.size() || !std::isfinite(msg.position[index])) {
        arm.valid = false;
        continue;
      }
      // Stamped cached, out-of-order or stale samples must not establish a stall.
      // Zero-stamped drivers are supported using local receive time.
      if (stamp != 0 && (age > state_age_ || age < -state_age_ || stamp <= arm.last_stamp)) {
        continue;
      }
      arm.last_stamp = stamp;
      arm.position = msg.position[index];
      arm.received = received;
      arm.valid = true;
      ++arm.sequence;
    }
    advance(false);
  }
  bool fresh(const Arm & arm, Steady::time_point time) const
  {return arm.valid && elapsed(arm.received, time) <= state_age_;}

  rclcpp_action::GoalResponse accept(const Gripper::Goal & g)
  {
    std::string reason;
    const size_t i = g.arm == "left" ? 0 : 1;
    const auto & arm = arms_[i];
    const double range = g.max_position - g.min_position;
    if (!active_) {reason = "Lifecycle server is not active";}
    else if (reserved_ || run_) {reason = "Another gripper goal is active";}
    else if (g.arm != "left" && g.arm != "right") {reason = "arm must be left or right";}
    else if (g.command != "open" && g.command != "close") {reason = "command must be open or close";}
    else if (!positive(g.speed) || g.speed > arm.max_speed ||
      !std::isfinite(g.min_position) || !std::isfinite(g.max_position) ||
      g.min_position < arm.lower || g.max_position > arm.upper || !positive(range) ||
      !positive(g.position_tolerance) || g.position_tolerance >= range / 2.0 ||
      !positive(g.movement_threshold) || g.movement_threshold >= range ||
      !positive(g.stall_time_sec) || !positive(g.timeout_sec))
    {reason = "Invalid speed, limits, tolerances or duration";}
    else if (!fresh(arm, Steady::now())) {reason = "No fresh valid joint position";}
    else if (arm.position < g.min_position - g.position_tolerance ||
      arm.position > g.max_position + g.position_tolerance)
    {reason = "Current position outside requested limits";}
    else if (arm.pub->get_subscription_count() == 0) {reason = "No velocity command subscriber";}
    if (!reason.empty()) {
      RCLCPP_WARN(get_logger(), "Gripper goal rejected: %s", reason.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    reserved_ = true;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }
  void start(const std::shared_ptr<Handle> & handle)
  {
    const auto g = handle->get_goal();
    const size_t i = g->arm == "left" ? 0 : 1;
    const bool increasing = (g->command == "close") == arms_[i].close_at_upper;
    run_ = std::make_unique<Run>();
    run_->handle = handle;
    run_->arm = i;
    run_->velocity = increasing ? g->speed : -g->speed;
    run_->started = Steady::now();
    run_->sequence = arms_[i].sequence;
    // Check position before sending the first nonzero command.
    advance();
  }
  void publish(size_t i, double velocity)
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data = {velocity};
    arms_[i].pub->publish(msg);
  }
  void finish(bool success, bool limit, bool stalled, const std::string & message)
  {
    // Every terminal path clears the velocity reference before reporting completion.
    publish(run_->arm, 0.0);
    auto result = std::make_shared<Gripper::Result>();
    result->success = success;
    result->limit_reached = limit;
    result->stalled = stalled;
    result->final_position = arms_[run_->arm].position;
    result->message = message;
    if (run_->handle->is_canceling()) {run_->handle->canceled(result);}
    else if (success) {run_->handle->succeed(result);}
    else {run_->handle->abort(result);}
    run_.reset();
    reserved_ = false;
  }
  void advance(bool command_tick = true)
  {
    if (!run_) {return;}
    auto & run = *run_;
    const auto g = run.handle->get_goal();
    auto & arm = arms_[run.arm];
    const auto time = Steady::now();
    const double duration = elapsed(run.started, time);
    if (run.handle->is_canceling()) {finish(false, false, false, "Gripper canceled"); return;}
    if (!active_) {finish(false, false, false, "Server is inactive"); return;}
    if (!fresh(arm, time)) {finish(false, false, false, "Joint position stale or invalid"); return;}
    if (duration >= g->timeout_sec) {finish(false, false, false, "Gripper timeout"); return;}
    if (arm.pub->get_subscription_count() == 0) {
      finish(false, false, false, "Velocity command subscriber lost"); return;
    }
    if (arm.position < g->min_position - g->position_tolerance ||
      arm.position > g->max_position + g->position_tolerance)
    {finish(false, false, false, "Joint position outside requested limits"); return;}
    const bool increasing = run.velocity > 0.0;
    if ((increasing && arm.position >= g->max_position - g->position_tolerance) ||
      (!increasing && arm.position <= g->min_position + g->position_tolerance))
    {finish(true, true, false, "Position limit reached"); return;}

    if (arm.sequence != run.sequence) {
      run.sequence = arm.sequence;
      if (duration >= startup_grace_) {
        if (!run.monitoring) {
          run.monitoring = true;
          run.minimum = run.maximum = arm.position;
          run.stationary_since = arm.received;
        } else {
          run.minimum = std::min(run.minimum, arm.position);
          run.maximum = std::max(run.maximum, arm.position);
          if (run.maximum - run.minimum > g->movement_threshold) {
            run.minimum = run.maximum = arm.position;
            run.stationary_since = arm.received;
          } else if (elapsed(run.stationary_since, arm.received) >= g->stall_time_sec) {
            finish(true, false, true, g->command == "close" ?
              "Stationary while closing: possible object contact or obstruction" :
              "Stationary while opening: possible stop or obstruction");
            return;
          }
        }
      }
    }
    if (command_tick) {
      publish(run.arm, run.velocity);
      auto feedback = std::make_shared<Gripper::Feedback>();
      feedback->position = arm.position;
      feedback->commanded_velocity = run.velocity;
      feedback->elapsed_sec = duration;
      feedback->stationary_time_sec = run.monitoring ?
        elapsed(run.stationary_since, arm.received) : 0.0;
      run.handle->publish_feedback(feedback);
    }
  }

  std::array<Arm, 2> arms_;
  bool active_{false}, reserved_{false};
  double state_age_{0.5}, startup_grace_{0.3};
  std::unique_ptr<Run> run_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr states_;
  rclcpp_action::Server<Gripper>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace sura_task_priority_actions

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sura_task_priority_actions::GripperServer>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
