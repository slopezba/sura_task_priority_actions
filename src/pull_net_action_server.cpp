#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/expand_topic_or_service_name.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <task_priority_kinematic_control/msg/task_state.hpp>
#include "sura_task_priority_actions/action/pull_net.hpp"
#include "sura_task_priority_actions/grasp_logic.hpp"
#include "sura_task_priority_actions/pull_net_logic.hpp"

namespace sura_task_priority_actions
{
using Pull = action::PullNet;
using PullHandle = rclcpp_action::ServerGoalHandle<Pull>;
using TaskState = task_priority_kinematic_control::msg::TaskState;
using PoseStamped = geometry_msgs::msg::PoseStamped;
using TwistStamped = geometry_msgs::msg::TwistStamped;
using WrenchStamped = geometry_msgs::msg::WrenchStamped;
using Steady = std::chrono::steady_clock;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using pull_net::Vector6;

class PullNetServer : public rclcpp_lifecycle::LifecycleNode
{
public:
  PullNetServer() : LifecycleNode("pull_net_action_server")
  {
    for (const auto & name : {"robot_namespace", "action_name", "controller_node", "base_frame",
      "target_topic", "feedforward_topic", "state_topic", "path_topic", "force_topic"})
    {declare_parameter<std::string>(name, std::string(name) == "robot_namespace" ? "cirtesub" : "");}
    declare_parameter<std::string>("world_frame", "world_ned");
    declare_parameter<std::string>("base_task_id", "base_pose");
    declare_parameter<std::vector<double>>("compensation_gains", std::vector<double>(6, 0.0));
    declare_parameter("force_sign", 1.0);
    declare_parameter("force_limit", 0.0);
    declare_parameter("torque_limit", 0.0);
    declare_parameter("control_rate_hz", 20.0);
    declare_parameter("state_max_age_sec", 0.5);
    declare_parameter("wrench_max_age_sec", 0.5);
    declare_parameter("tf_timeout_sec", 0.05);
    declare_parameter("tf_max_age_sec", 0.1);
    declare_parameter("preparation_timeout_sec", 3.0);
    declare_parameter("stop_timeout_sec", 2.0);
    declare_parameter("filter_time_constant_sec", 0.1);
    declare_parameter("jacobian_damping", 0.05);
    declare_parameter("angular_length_scale", 0.2);
    declare_parameter("max_linear_speed", 0.02);
    declare_parameter("max_angular_speed", 0.05);
    declare_parameter("max_linear_acceleration", 0.02);
    declare_parameter("max_angular_acceleration", 0.05);
    declare_parameter("max_reference_lead", 0.05);
    declare_parameter("max_displacement", 1.0);
    declare_parameter("position_tolerance", 0.01);
    declare_parameter("yaw_tolerance", 0.05);
    declare_parameter("settle_time_sec", 0.5);
    declare_parameter("hold_position_tolerance", 1e-5);
    declare_parameter("hold_orientation_tolerance", 1e-5);
    declare_parameter("path_samples", 101);
  }

private:
  enum class Preparation {Idle, Reading, Ready};
  struct Run
  {
    std::shared_ptr<PullHandle> handle;
    Steady::time_point started, last_tick, stop_started;
    std::optional<Steady::time_point> settled_since;
    Eigen::Vector3d initial{Eigen::Vector3d::Zero()}, destination{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
    PoseStamped target;
    double progress{0.0};
    bool moving{false}, completed{false}, stopping{false}, hold_confirmed{false};
    std::string reason, detail, force_frame, tf_error;
    bool relative_tf_ready{false};
    uint64_t stop_sequence{0};
    std::optional<PoseStamped> hold;
    std::optional<WrenchStamped> wrench;
    Vector6 filtered{Vector6::Zero()};
    Steady::time_point wrench_received;
    int64_t last_wrench_stamp{0};
    Eigen::Vector4d velocity{Eigen::Vector4d::Zero()};
    // Transform from wrench origin/axes to body, sampled at the wrench stamp.
    Eigen::Vector3d wrist_position_body{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d body_from_wrist{Eigen::Matrix3d::Identity()};
  };
  static double elapsed(Steady::time_point a, Steady::time_point b)
  {return std::chrono::duration<double>(b - a).count();}
  template<class T> static bool ready(const std::shared_future<T> & f)
  {return f.valid() && f.wait_for(std::chrono::seconds(0)) == std::future_status::ready;}
  std::string resolve(const std::string & name) const
  {return rclcpp::expand_topic_or_service_name(name, get_name(), get_namespace());}
  double number(const std::string & name, bool allow_zero = false)
  {
    const double v = get_parameter(name).as_double();
    if (!std::isfinite(v) || (allow_zero ? v < 0.0 : v <= 0.0)) {
      throw std::invalid_argument("Invalid parameter: " + name);
    }
    return v;
  }
  std::string endpoint(const std::string & name, const std::string & fallback)
  {
    const auto value = get_parameter(name).as_string();
    return resolve(value.empty() ? fallback : value);
  }
  static Eigen::Quaterniond rotation(const geometry_msgs::msg::Pose & p)
  {return Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);}
  static Eigen::Vector3d position(const geometry_msgs::msg::Pose & p)
  {return {p.position.x, p.position.y, p.position.z};}
  static geometry_msgs::msg::Vector3 vector_message(const Eigen::Vector3d & v)
  {
    geometry_msgs::msg::Vector3 result;
    result.x = v.x(); result.y = v.y(); result.z = v.z();
    return result;
  }
  static double yaw(const Eigen::Quaterniond & q)
  {
    const Eigen::Vector3d x = q * Eigen::Vector3d::UnitX();
    return std::atan2(x.y(), x.x());
  }
  PoseStamped make_pose(const Eigen::Vector3d & p, const Eigen::Quaterniond & q)
  {
    PoseStamped pose;
    pose.header.frame_id = world_frame_;
    pose.header.stamp = now();
    pose.pose.position.x = p.x(); pose.pose.position.y = p.y(); pose.pose.position.z = p.z();
    pose.pose.orientation.x = q.x(); pose.pose.orientation.y = q.y();
    pose.pose.orientation.z = q.z(); pose.pose.orientation.w = q.w();
    return pose;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    if (run_ || preparation_ != Preparation::Idle) {return CallbackReturn::FAILURE;}
    try {
      auto robot = get_parameter("robot_namespace").as_string();
      while (!robot.empty() && robot.front() == '/') {robot.erase(0, 1);}
      while (!robot.empty() && robot.back() == '/') {robot.pop_back();}
      const auto root = robot.empty() ? std::string{} : "/" + robot;
      world_frame_ = get_parameter("world_frame").as_string();
      base_frame_ = get_parameter("base_frame").as_string();
      if (base_frame_.empty()) {base_frame_ = (robot.empty() ? "" : robot + "/") + "base_link";}
      task_id_ = get_parameter("base_task_id").as_string();
      if (world_frame_.empty() || base_frame_.empty() || task_id_.empty() ||
        world_frame_.front() == '/' || base_frame_.front() == '/')
      {throw std::invalid_argument("Invalid world/base frame or base task ID");}
      parameter_name_ = "tasks." + task_id_ + ".auto_update_target_pose";
      const auto task_root = root + "/alpha/controller/task_priority/tasks/" + task_id_;
      const auto target = endpoint("target_topic", task_root + "/target");
      const auto feedforward = endpoint("feedforward_topic", task_root + "/feedforward");
      const auto state = endpoint("state_topic", task_root + "/state");
      action_name_ = endpoint("action_name", root + "/manipulation/pull_net");
      path_name_ = endpoint("path_topic", action_name_ + "/path");
      force_topic_ = endpoint("force_topic", root + "/sensors/alpha_right/wrench/sensed");
      if (target == feedforward || target == state || feedforward == state || path_name_ == target ||
        path_name_ == state || path_name_ == feedforward)
      {throw std::invalid_argument("Command, state and path topics must be distinct");}
      command_topics_ = {target, feedforward, state, path_name_};
      auto values = get_parameter("compensation_gains").as_double_array();
      if (values.size() != 6) {throw std::invalid_argument("compensation_gains needs six values");}
      for (size_t i = 0; i < values.size(); ++i) {
        if (!std::isfinite(values[i]) || values[i] < 0.0) {
          throw std::invalid_argument("Compensation gains must be finite and nonnegative");
        }
        gains_(static_cast<Eigen::Index>(i)) = values[i];
      }
      sign_ = get_parameter("force_sign").as_double();
      if (sign_ != 1.0 && sign_ != -1.0) {throw std::invalid_argument("force_sign must be +1 or -1");}
      force_limit_ = number("force_limit", true); torque_limit_ = number("torque_limit", true);
      state_age_ = number("state_max_age_sec"); wrench_age_ = number("wrench_max_age_sec");
      tf_timeout_ = number("tf_timeout_sec");
      tf_max_age_ = number("tf_max_age_sec");
      prepare_timeout_ = number("preparation_timeout_sec"); stop_timeout_ = number("stop_timeout_sec");
      filter_tau_ = number("filter_time_constant_sec", true);
      damping_ = number("jacobian_damping"); angular_length_ = number("angular_length_scale");
      linear_speed_ = number("max_linear_speed"); angular_speed_ = number("max_angular_speed");
      linear_accel_ = number("max_linear_acceleration"); angular_accel_ = number("max_angular_acceleration");
      lead_ = number("max_reference_lead"); max_displacement_ = number("max_displacement");
      position_tolerance_ = number("position_tolerance"); yaw_tolerance_ = number("yaw_tolerance");
      settle_time_ = number("settle_time_sec"); hold_position_ = number("hold_position_tolerance");
      hold_orientation_ = number("hold_orientation_tolerance");
      const double rate = number("control_rate_hz");
      const auto samples = get_parameter("path_samples").as_int();
      if (rate > 1000.0 || samples < 2 || samples > 10000) {
        throw std::invalid_argument("Invalid control rate or path sample count");
      }
      path_samples_ = static_cast<size_t>(samples);
      targets_ = create_publisher<PoseStamped>(target, rclcpp::QoS(1).reliable());
      velocities_ = create_publisher<TwistStamped>(feedforward, rclcpp::QoS(1).reliable());
      paths_ = create_publisher<nav_msgs::msg::Path>(path_name_, rclcpp::QoS(1).reliable().transient_local());
      states_ = create_subscription<TaskState>(state, rclcpp::QoS(10).reliable(),
        [this](TaskState::SharedPtr msg) {
          if (msg->id != task_id_) {return;}
          if (run_ && run_->moving && !run_->stopping &&
            elapsed(state_received_, Steady::now()) > state_age_)
          {begin_stop("DATA_LOSS", "Base state reception gap exceeded maximum age");}
          state_ = std::move(msg); state_received_ = Steady::now(); ++state_sequence_;
        });
      params_ = std::make_shared<rclcpp::AsyncParametersClient>(this,
        endpoint("controller_node", root + "/alpha/controller/task_priority_controller"));
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, shared_from_this(), true);
      server_ = rclcpp_action::create_server<Pull>(this, action_name_,
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Pull::Goal> g) {return accept(*g);},
        [this](std::shared_ptr<PullHandle> h) {
          return run_ && run_->handle == h ? rclcpp_action::CancelResponse::ACCEPT :
                 rclcpp_action::CancelResponse::REJECT;
        }, [this](std::shared_ptr<PullHandle> h) {
          try {start(h);}
          catch (const std::exception & e) {begin_stop("PREPARATION_ERROR", e.what());}
        });
      timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / rate)), [this]() {
          try {tick();}
          catch (const std::exception & e) {
            RCLCPP_ERROR(get_logger(), "PullNet callback error: %s", e.what());
            begin_stop("INTERNAL_ERROR", e.what());
          }
        });
      RCLCPP_INFO(get_logger(),
        "Configured %s; planned path: %s; read-only controller parameters; fixed-wrist TF",
        action_name_.c_str(), path_name_.c_str());
      if (force_limit_ == 0.0 || torque_limit_ == 0.0) {
        RCLCPP_WARN(get_logger(), "Configure positive force_limit and torque_limit before sending goals");
      }
      return CallbackReturn::SUCCESS;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "PullNet configuration failed: %s", e.what());
      release(); return CallbackReturn::FAILURE;
    }
  }
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    if (run_ || preparation_ != Preparation::Idle) {return CallbackReturn::FAILURE;}
    targets_->on_activate(); velocities_->on_activate(); paths_->on_activate(); active_ = true;
    return CallbackReturn::SUCCESS;
  }
  void deactivate_publishers()
  {
    if (targets_) {targets_->on_deactivate();}
    if (velocities_) {velocities_->on_deactivate();}
    if (paths_) {paths_->on_deactivate();}
  }
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    active_ = false;
    if (run_) {begin_stop("DEACTIVATED", "Lifecycle server deactivated");}
    else {deactivate_publishers();}
    // Stop confirmation remains asynchronous: never block this callback group.
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    if (run_ || preparation_ != Preparation::Idle) {
      RCLCPP_WARN(get_logger(), "Stop still pending; retry cleanup after completion");
      return CallbackReturn::FAILURE;
    }
    release(); return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    active_ = false;
    if (run_) {begin_stop("SHUTDOWN", "Lifecycle shutdown");}
    else {deactivate_publishers();}
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override
  {
    active_ = false;
    if (run_) {begin_stop("LIFECYCLE_ERROR", "Lifecycle error");}
    else {deactivate_publishers();}
    return CallbackReturn::SUCCESS;
  }
  void release()
  {
    timer_.reset(); server_.reset(); wrench_sub_.reset(); states_.reset(); state_.reset();
    params_.reset(); tf_listener_.reset(); tf_buffer_.reset();
    targets_.reset(); velocities_.reset(); paths_.reset(); active_ = reserved_ = false;
  }
  bool measured(PoseStamped & p) const
  {
    if (!state_ || !state_->enabled || !state_->active || !state_->has_frame_pose ||
      state_->frame_id != base_frame_ || elapsed(state_received_, Steady::now()) > state_age_)
    {return false;}
    p.header.frame_id = world_frame_; p.pose = state_->frame_pose;
    return normalize_pose(p.pose);
  }
  rclcpp_action::GoalResponse accept(const Pull::Goal & g)
  {
    PoseStamped pose;
    const Eigen::Vector3d d(g.displacement.x, g.displacement.y, g.displacement.z);
    std::string reason;
    if (!active_) {reason = "Lifecycle server inactive";}
    else if (run_ || reserved_ || preparation_ != Preparation::Idle) {reason = "Another PullNet goal is active";}
    else if (!d.allFinite() || !std::isfinite(d.norm()) || d.norm() > max_displacement_ ||
      !positive_finite(g.duration_sec) || !positive_finite(g.timeout_sec) || g.timeout_sec <= g.duration_sec ||
      g.duration_sec > static_cast<double>(std::numeric_limits<int32_t>::max()) - now().seconds() - 1.0)
    {reason = "Invalid displacement, duration or timeout";}
    else if (force_limit_ <= 0.0 || torque_limit_ <= 0.0) {
      reason = "Configure positive force/torque limits first";
    } else if (!measured(pose)) {reason = "No fresh active base task state";}
    else if (targets_->get_subscription_count() == 0 || velocities_->get_subscription_count() == 0) {
      reason = "Base target or feedforward has no subscriber";
    } else {
      try {
        const auto topic = g.force_topic.empty() ? force_topic_ : resolve(g.force_topic);
        if (std::find(command_topics_.begin(), command_topics_.end(), topic) != command_topics_.end()) {
          throw std::invalid_argument("Force topic conflicts with base action topics");
        }
      } catch (const std::exception & e) {reason = e.what();}
    }
    if (!reason.empty()) {
      RCLCPP_WARN(get_logger(), "PullNet rejected: %s", reason.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    accepted_at_ = Steady::now(); reserved_ = true;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }
  void start(const std::shared_ptr<PullHandle> & h)
  {
    run_ = std::make_unique<Run>(); run_->handle = h;
    run_->started = run_->last_tick = accepted_at_;
    parameter_error_.clear(); preparation_ = Preparation::Idle; read_future_ = {};
    PoseStamped p;
    if (!measured(p)) {begin_stop("DATA_LOSS", "Base state lost before execution"); return;}
    run_->initial = position(p.pose); run_->rotation = rotation(p.pose);
    const auto d = h->get_goal()->displacement;
    run_->destination = pull_net::destination(run_->initial, run_->rotation, {d.x, d.y, d.z});
    run_->target = make_pose(run_->initial, run_->rotation);
    publish_path();
    try {
      const auto generation = ++generation_;
      const auto & topic = h->get_goal()->force_topic;
      const auto selected_topic = topic.empty() ? force_topic_ : resolve(topic);
      RCLCPP_INFO(get_logger(), "PullNet wrist wrench: %s", selected_topic.c_str());
      wrench_sub_ = create_subscription<WrenchStamped>(selected_topic,
        rclcpp::SensorDataQoS(), [this, generation](WrenchStamped::ConstSharedPtr msg) {
          if (run_ && !run_->stopping && generation == generation_) {
            try {receive_wrench(*msg);}
            catch (const std::exception & e) {begin_stop("INVALID_WRENCH", e.what());}
          }
        });
    } catch (const std::exception & e) {begin_stop("INVALID_TOPIC", e.what());}
  }
  void publish_path()
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = world_frame_; path.header.stamp = now();
    const auto start_time = rclcpp::Time(path.header.stamp, get_clock()->get_clock_type());
    for (size_t i = 0; i < path_samples_; ++i) {
      const double u = static_cast<double>(i) / static_cast<double>(path_samples_ - 1);
      auto p = make_pose(run_->initial + pull_net::smoothstep(u) *
        (run_->destination - run_->initial), run_->rotation);
      p.header.stamp = start_time + rclcpp::Duration::from_seconds(u * run_->handle->get_goal()->duration_sec);
      path.poses.push_back(p);
    }
    paths_->publish(path);
  }
  void receive_wrench(const WrenchStamped & msg)
  {
    Vector6 w;
    w << msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z,
      msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z;
    if (!w.allFinite() || !std::isfinite(w.norm()) || msg.header.frame_id.empty() || msg.header.stamp.sec < 0) {
      begin_stop("INVALID_WRENCH", "Wrench has nonfinite data or empty frame"); return;
    }
    const auto stamp = rclcpp::Time(msg.header.stamp, get_clock()->get_clock_type());
    const double age = (now() - stamp).seconds();
    // Nonzero stamps are required: cached/replayed samples cannot sustain compensation.
    if (stamp.nanoseconds() <= 0 || age > wrench_age_ || age < -wrench_age_ ||
      stamp.nanoseconds() <= run_->last_wrench_stamp) {return;}
    if (!run_->force_frame.empty() && run_->force_frame != msg.header.frame_id) {
      begin_stop("FRAME_CHANGED", "Wrench frame changed during execution"); return;
    }
    if (w.head<3>().norm() > force_limit_ || w.tail<3>().norm() > torque_limit_) {
      begin_stop("OVERLOAD", "Estimated wrench exceeds configured force/torque limit"); return;
    }
    // Keep force validity/overload monitoring independent of TF availability.
    const auto time = Steady::now();
    if (run_->wrench) {
      if (elapsed(run_->wrench_received, time) > wrench_age_) {
        begin_stop("DATA_LOSS", "Wrench reception gap exceeded maximum age"); return;
      }
      const double dt = elapsed(run_->wrench_received, time);
      const double alpha = filter_tau_ == 0.0 ? 1.0 : dt / (filter_tau_ + dt);
      run_->filtered += alpha * (w - run_->filtered);
    } else {run_->filtered = w;}
    run_->force_frame = msg.header.frame_id;
    run_->last_wrench_stamp = stamp.nanoseconds(); run_->wrench_received = time;
    run_->wrench = msg;

    // Zero gains need no Jacobian. For nonzero gains the arm is held relative
    // to the body, so capture this relative transform ONCE per goal. Base/world
    // rotation is still taken from fresh base state on every control tick.
    if (gains_.isZero(0.0) || run_->relative_tf_ready) {return;}
    try {
      geometry_msgs::msg::TransformStamped tf;
      try {
        tf = tf_buffer_->lookupTransform(base_frame_, msg.header.frame_id, stamp);
      } catch (const tf2::TransformException &) {
        // Wait only on the first attempt. Subsequent samples retry without
        // blocking the base-state callbacks when a TF publisher is delayed.
        const auto timeout = run_->tf_error.empty() ? tf2::durationFromSec(tf_timeout_) :
          tf2::Duration::zero();
        tf = tf_buffer_->lookupTransform(base_frame_, msg.header.frame_id,
          tf2::TimePointZero, timeout);
        const auto tf_stamp = rclcpp::Time(tf.header.stamp, get_clock()->get_clock_type());
        const double mismatch = std::abs((stamp - tf_stamp).seconds());
        if (tf_stamp.nanoseconds() != 0 && mismatch > tf_max_age_) {
          throw std::runtime_error("Latest wrist TF differs from wrench timestamp by " +
            std::to_string(mismatch) + " s (tf_max_age_sec=" + std::to_string(tf_max_age_) + ")");
        }
      }
      const auto & t = tf.transform.translation; const auto & q = tf.transform.rotation;
      Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
      const Eigen::Vector3d offset(t.x, t.y, t.z);
      if (!offset.allFinite() || !orientation.coeffs().allFinite() || orientation.norm() < 1e-12) {
        throw std::runtime_error("Invalid body/wrist transform");
      }
      run_->wrist_position_body = offset;
      run_->body_from_wrist = orientation.normalized().toRotationMatrix();
      run_->relative_tf_ready = true;
      run_->tf_error.clear();
    } catch (const std::exception & e) {
      // A transient extrapolation is not a terminal event. Preparation has a
      // bounded deadline and movement cannot start until a usable TF is captured.
      run_->tf_error = e.what();
    }
  }

  // Read-only preparation: never invoke set_parameters on an active controller.
  // Parameter callbacks and the update loop have opposite mutex acquisition
  // orders in the current controller; a write can deadlock the control manager.
  void poll_parameters()
  {
    if (preparation_ != Preparation::Reading || !ready(read_future_)) {return;}
    try {
      const auto result = read_future_.get(); read_future_ = {};
      if (result.size() != 3 || result[0].get_type() != rclcpp::ParameterType::PARAMETER_BOOL ||
        result[1].get_type() != rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY ||
        result[2].get_type() != rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY)
      {throw std::runtime_error("Controller pose option, base DOFs or activation unavailable");}
      const auto dofs = result[1].as_integer_array();
      if (result[2].as_integer_array() != std::vector<int64_t>({1, 1, 1, 0, 0, 1})) {
        throw std::runtime_error("Base task activation must be XYZ/yaw [1,1,1,0,0,1]");
      }
      for (const int64_t axis : {0, 1, 2, 5}) {
        if (std::find(dofs.begin(), dofs.end(), axis) == dofs.end()) {
          throw std::runtime_error("Controller lacks one of base XYZ/yaw DOFs");
        }
      }
      if (result[0].as_bool() && !gains_.isZero(0.0)) {
        throw std::runtime_error("Nonzero compensation requires " + parameter_name_ +
          "=false in controller startup configuration before activation; "
          "PullNet does not change controller parameters");
      }
      preparation_ = Preparation::Ready;
    } catch (const std::exception & e) {
      preparation_ = Preparation::Idle;
      parameter_error_ = e.what();
      RCLCPP_ERROR(get_logger(), "Controller configuration check: %s", e.what());
    }
  }
  void publish_velocity(const Eigen::Vector4d & v)
  {
    TwistStamped msg; msg.header.frame_id = world_frame_; msg.header.stamp = now();
    msg.twist.linear = vector_message(v.head<3>()); msg.twist.angular.z = v(3);
    velocities_->publish(msg);
  }
  void begin_stop(const std::string & reason, const std::string & detail)
  {
    if (!run_ || run_->stopping) {return;}
    run_->stopping = true; run_->reason = reason; run_->detail = detail;
    run_->stop_started = Steady::now(); run_->velocity.setZero(); wrench_sub_.reset();
    // Abandon any read-only request. A late read response cannot mutate the
    // controller or interfere with references from a subsequent goal.
    read_future_ = {}; preparation_ = Preparation::Idle;
    publish_velocity(Eigen::Vector4d::Zero());
    PoseStamped hold;
    if (measured(hold) && targets_->get_subscription_count() > 0) {
      hold.header.stamp = now(); run_->hold = hold; run_->stop_sequence = state_sequence_;
      targets_->publish(hold);
    }
  }
  bool hold_reflected() const
  {
    PoseStamped pose;
    if (!run_->hold || state_sequence_ <= run_->stop_sequence || !measured(pose) ||
      state_->target.size() != 7 || state_->feedforward.size() != 6) {return false;}
    geometry_msgs::msg::Pose target;
    const auto & v = state_->target;
    target.position.x = v[0]; target.position.y = v[1]; target.position.z = v[2];
    target.orientation.x = v[3]; target.orientation.y = v[4];
    target.orientation.z = v[5]; target.orientation.w = v[6];
    if (!normalize_pose(target)) {return false;}
    for (const double value : state_->feedforward) {
      if (!std::isfinite(value) || std::abs(value) > 1e-9) {return false;}
    }
    const auto error = pose_error(run_->hold->pose, target);
    return error.position <= hold_position_ && error.orientation <= hold_orientation_;
  }
  void finish_stop()
  {
    publish_velocity(Eigen::Vector4d::Zero());
    auto result = std::make_shared<Pull::Result>();
    result->success = false; result->reason = run_->reason;
    result->hold_confirmed = run_->hold_confirmed;
    result->parameters_restored = true;  // Compatibility: no remote parameters were modified.
    result->movement_completed = run_->completed;
    result->message = run_->detail + (result->hold_confirmed ?
      "; zero feedforward and hold target confirmed" : "; hold/zero feedforward NOT confirmed") +
      "; controller parameters unchanged";
    if (state_ && state_->has_frame_pose) {
      result->displacement = vector_message(run_->rotation.conjugate() *
        (position(state_->frame_pose) - run_->initial));
      result->final_position_error = (run_->destination - position(state_->frame_pose)).norm();
    }
    if (run_->handle->is_canceling()) {
      result->reason = "CANCELED"; run_->handle->canceled(result);
    } else {run_->handle->abort(result);}
    run_.reset(); reserved_ = false;
    if (!active_) {deactivate_publishers();}
  }
  void tick()
  {
    poll_parameters();
    if (!run_) {return;}
    const auto time = Steady::now();
    const double duration = elapsed(run_->started, time);
    const double dt = std::clamp(elapsed(run_->last_tick, time), 0.0, 0.1);
    run_->last_tick = time;
    if (run_->stopping) {
      publish_velocity(Eigen::Vector4d::Zero());
      if (!run_->hold) {
        PoseStamped hold;
        if (measured(hold) && targets_->get_subscription_count() > 0) {
          hold.header.stamp = now(); run_->hold = hold; run_->stop_sequence = state_sequence_;
          targets_->publish(hold);
        }
      }
      run_->hold_confirmed = run_->hold_confirmed || hold_reflected();
      if (run_->hold_confirmed ||
        elapsed(run_->stop_started, time) >= stop_timeout_) {finish_stop();}
      else {feedback(duration);}
      return;
    }
    if (run_->handle->is_canceling()) {begin_stop("CANCELED", "PullNet canceled"); return;}
    if (duration >= run_->handle->get_goal()->timeout_sec) {
      begin_stop("TIMEOUT", "Total execution timeout (including HOLDING)"); return;
    }
    if (!active_) {begin_stop("DEACTIVATED", "Server inactive"); return;}
    PoseStamped base;
    if (!measured(base)) {begin_stop("DATA_LOSS", "Base task inactive or state stale/invalid"); return;}
    if (!parameter_error_.empty()) {begin_stop("PARAMETER_ERROR", parameter_error_); return;}
    if (targets_->get_subscription_count() == 0 || velocities_->get_subscription_count() == 0) {
      begin_stop("DATA_LOSS", "Base command subscriber lost"); return;
    }
    if (!run_->moving) {
      if (duration >= prepare_timeout_) {
        if (!run_->tf_error.empty()) {
          begin_stop("TF_ERROR", "No usable wrist TF before preparation deadline: " + run_->tf_error);
        } else {
          begin_stop("PREPARATION_TIMEOUT", "Controller parameters or fresh wrist wrench unavailable");
        }
        return;
      }
      if (preparation_ == Preparation::Idle && params_->service_is_ready()) {
        read_future_ = params_->get_parameters({parameter_name_, "active_base_dofs",
          "tasks." + task_id_ + ".activation"});
        preparation_ = Preparation::Reading;
      }
      if (preparation_ != Preparation::Ready || !run_->wrench ||
        (!gains_.isZero(0.0) && !run_->relative_tf_ready)) {feedback(duration); return;}
      // Preserve explicit initial target before the first nonzero feedforward.
      run_->moving = true; targets_->publish(run_->target);
    }
    if (elapsed(run_->wrench_received, time) > wrench_age_ ||
      (now() - rclcpp::Time(run_->wrench->header.stamp, get_clock()->get_clock_type())).seconds() > wrench_age_)
    {begin_stop("DATA_LOSS", "Estimated wrench stale"); return;}
    const Eigen::Vector3d current = position(base.pose);
    const auto current_rotation = rotation(base.pose);
    if (!run_->completed) {
      const double next = std::min(run_->handle->get_goal()->duration_sec, run_->progress + dt);
      run_->progress = pull_net::advance_progress(run_->initial, run_->destination, current,
        run_->progress, next, run_->handle->get_goal()->duration_sec, lead_);
      run_->target = make_pose(run_->initial + pull_net::smoothstep(
        run_->progress / run_->handle->get_goal()->duration_sec) *
        (run_->destination - run_->initial), run_->rotation);
      const double yaw_error = std::remainder(yaw(run_->rotation) - yaw(current_rotation), 2.0 * std::acos(-1.0));
      if (run_->progress >= run_->handle->get_goal()->duration_sec &&
        (run_->destination - current).norm() <= position_tolerance_ && std::abs(yaw_error) <= yaw_tolerance_) {
        if (!run_->settled_since) {run_->settled_since = time;}
        if (elapsed(*run_->settled_since, time) >= settle_time_) {run_->completed = true;}
      } else {run_->settled_since.reset();}
    }
    targets_->publish(run_->target);
    Eigen::Vector4d desired = Eigen::Vector4d::Zero();
    if (!gains_.isZero(0.0)) {
      const auto j = pull_net::wrist_jacobian(current_rotation * run_->wrist_position_body,
        current_rotation.toRotationMatrix() * run_->body_from_wrist);
      desired = pull_net::compensate(j, run_->filtered, gains_, sign_, damping_, angular_length_);
    }
    if (!desired.allFinite()) {begin_stop("NUMERICAL_ERROR", "Nonfinite compensation velocity"); return;}
    run_->velocity = pull_net::limit_velocity(desired, run_->velocity, dt,
      linear_speed_, angular_speed_, linear_accel_, angular_accel_);
    publish_velocity(run_->velocity);
    feedback(duration);
  }
  void feedback(double duration)
  {
    auto msg = std::make_shared<Pull::Feedback>();
    msg->phase = run_->stopping ? "STOPPING" : (!run_->moving ? "PREPARING" :
      (run_->completed ? "HOLDING" : "PULLING"));
    msg->movement_completed = run_->completed;
    if (state_) {
      msg->displacement = vector_message(run_->rotation.conjugate() *
        (position(state_->frame_pose) - run_->initial));
      msg->destination_error = vector_message(run_->destination - position(state_->frame_pose));
    }
    if (run_->wrench) {
      msg->wrench = *run_->wrench;
      msg->wrench.wrench.force = vector_message(run_->filtered.head<3>());
      msg->wrench.wrench.torque = vector_message(run_->filtered.tail<3>());
    }
    msg->feedforward.header.frame_id = world_frame_; msg->feedforward.header.stamp = now();
    msg->feedforward.twist.linear = vector_message(run_->velocity.head<3>());
    msg->feedforward.twist.angular.z = run_->velocity(3);
    msg->remaining_sec = std::max(0.0, run_->handle->get_goal()->timeout_sec - duration);
    run_->handle->publish_feedback(msg);
  }

  bool active_{false}, reserved_{false};
  uint64_t generation_{0}, state_sequence_{0};
  std::string world_frame_, base_frame_, task_id_, parameter_name_, action_name_, path_name_, parameter_error_;
  std::string force_topic_;
  std::vector<std::string> command_topics_;
  Vector6 gains_{Vector6::Zero()};
  double sign_{1.0}, force_limit_{0.0}, torque_limit_{0.0};
  double state_age_{0.5}, wrench_age_{0.5}, prepare_timeout_{3.0}, stop_timeout_{2.0};
  double tf_timeout_{0.05};
  double tf_max_age_{0.1};
  double filter_tau_{0.1}, damping_{0.05}, angular_length_{0.2};
  double linear_speed_{0.02}, angular_speed_{0.05}, linear_accel_{0.02}, angular_accel_{0.05};
  double lead_{0.05}, max_displacement_{1.0}, position_tolerance_{0.01}, yaw_tolerance_{0.05};
  double settle_time_{0.5}, hold_position_{1e-5}, hold_orientation_{1e-5};
  size_t path_samples_{101};
  Preparation preparation_{Preparation::Idle};
  std::shared_future<std::vector<rclcpp::Parameter>> read_future_;
  Steady::time_point accepted_at_, state_received_;
  std::unique_ptr<Run> run_;
  TaskState::SharedPtr state_;
  rclcpp::AsyncParametersClient::SharedPtr params_;
  rclcpp_lifecycle::LifecyclePublisher<PoseStamped>::SharedPtr targets_;
  rclcpp_lifecycle::LifecyclePublisher<TwistStamped>::SharedPtr velocities_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr paths_;
  rclcpp::Subscription<TaskState>::SharedPtr states_;
  rclcpp::Subscription<WrenchStamped>::SharedPtr wrench_sub_;
  rclcpp_action::Server<Pull>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
};
}  // namespace sura_task_priority_actions

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sura_task_priority_actions::PullNetServer>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
