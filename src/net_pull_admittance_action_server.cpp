#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <deque>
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
#include <rcl_interfaces/msg/set_parameters_result.hpp>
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
#include "sura_task_priority_actions/action/net_pull_admittance.hpp"
#include "sura_task_priority_actions/grasp_logic.hpp"
#include "sura_task_priority_actions/net_pull_admittance_logic.hpp"

namespace sura_task_priority_actions
{
using Admittance = action::NetPullAdmittance;
using AdmittanceHandle = rclcpp_action::ServerGoalHandle<Admittance>;
using TaskState = task_priority_kinematic_control::msg::TaskState;
using PoseStamped = geometry_msgs::msg::PoseStamped;
using TwistStamped = geometry_msgs::msg::TwistStamped;
using WrenchStamped = geometry_msgs::msg::WrenchStamped;
using Steady = std::chrono::steady_clock;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using pull_net::Vector6;

class NetPullAdmittanceServer : public rclcpp_lifecycle::LifecycleNode
{
public:
  NetPullAdmittanceServer() : LifecycleNode("net_pull_admittance_action_server")
  {
    for (const auto & name : {"robot_namespace", "action_name", "controller_node", "base_frame",
      "target_topic", "feedforward_topic", "stabilize_feedforward_topic", "state_topic", "path_topic", "force_topic"})
    {declare_parameter<std::string>(name, std::string(name) == "robot_namespace" ? "cirtesub" : "");}
    declare_parameter<std::string>("world_frame", "world_ned");
    declare_parameter<std::string>("base_task_id", "base_pose");
    declare_parameter<std::vector<double>>("compensation_gains", std::vector<double>(6, 0.0));
    declare_parameter<std::vector<bool>>("freeze_target_axes", {false, false, false, false});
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
    declare_parameter("parameter_restore_timeout_sec", 5.0);
    declare_parameter("parameter_retry_interval_sec", 0.1);
    declare_parameter("filter_time_constant_sec", 0.1);
    declare_parameter("jacobian_damping", 0.05);
    declare_parameter("angular_length_scale", 0.2);
    declare_parameter("max_linear_speed", 0.02);
    declare_parameter("max_angular_speed", 0.05);
    declare_parameter("max_linear_acceleration", 0.02);
    declare_parameter("max_angular_acceleration", 0.05);
    declare_parameter("max_reference_lead", 0.05);
    declare_parameter("max_displacement", 1.0);
    declare_parameter("settle_time_sec", 0.5);
    declare_parameter("success_on_force_reached", false);
    declare_parameter<std::vector<double>>("wrench_tolerances", {2.0, 2.0, 2.0, 0.05, 0.05, 0.05});
    declare_parameter("hold_position_tolerance", 1e-5);
    declare_parameter("hold_orientation_tolerance", 1e-5);
    declare_parameter<std::vector<double>>("admittance_gains", std::vector<double>(6, 0.0));
    declare_parameter<std::vector<double>>("effort_tolerances", {0.5, 0.5, 0.5, 0.05});
    declare_parameter("max_angular_reference_lead", 0.1);
    declare_parameter("path_publish_rate_hz", 2.0);
  }

private:
  enum class Preparation {Idle, Reading, Disabling, Ready};
  struct Run
  {
    std::shared_ptr<AdmittanceHandle> handle;
    Steady::time_point started, last_tick, stop_started;
    std::optional<Steady::time_point> settled_since, restore_started;
    Eigen::Vector3d initial{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
    PoseStamped target;
    bool moving{false}, force_reached{false}, stopping{false}, hold_confirmed{false};
    std::string reason, detail, force_frame, tf_error;
    bool relative_tf_ready{false}, target_frame_ready{false};
    Eigen::Isometry3d world_from_target{Eigen::Isometry3d::Identity()};
    Vector6 desired_wrist{Vector6::Zero()}, error_wrist{Vector6::Zero()};
    Eigen::Vector4d error{Eigen::Vector4d::Zero()}, reference_velocity{Eigen::Vector4d::Zero()};
    std::deque<PoseStamped> path;
    Steady::time_point path_published;
    uint64_t stop_sequence{0};
    std::optional<PoseStamped> hold;
    std::optional<WrenchStamped> wrench;
    Vector6 filtered{Vector6::Zero()};
    Steady::time_point wrench_received;
    int64_t last_wrench_stamp{0};
    Vector6 velocity{Vector6::Zero()};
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

  static Vector6 wrench_vector(const geometry_msgs::msg::Wrench & w)
  {
    Vector6 v;
    v << w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z;
    return v;
  }
  static geometry_msgs::msg::Wrench wrench_message(const Vector6 & v)
  {
    geometry_msgs::msg::Wrench w;
    w.force = vector_message(v.head<3>()); w.torque = vector_message(v.tail<3>());
    return w;
  }
  static Eigen::Isometry3d pose_transform(const geometry_msgs::msg::Pose & p)
  {
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
    t.linear() = rotation(p).toRotationMatrix(); t.translation() = position(p);
    return t;
  }
  Eigen::Isometry3d recent_transform(const std::string & target, const std::string & source,
    const rclcpp::Time & stamp)
  {
    geometry_msgs::msg::TransformStamped tf;
    try {tf = tf_buffer_->lookupTransform(target, source, stamp);}
    catch (const tf2::TransformException &) {
      tf = tf_buffer_->lookupTransform(target, source, tf2::TimePointZero);
      const auto tf_stamp = rclcpp::Time(tf.header.stamp, get_clock()->get_clock_type());
      if (tf_stamp.nanoseconds() != 0 && std::abs((stamp - tf_stamp).seconds()) > tf_max_age_) {
        throw std::runtime_error("Frame transform exceeds tf_max_age_sec");
      }
    }
    const auto & q = tf.transform.rotation; const auto & p = tf.transform.translation;
    Eigen::Quaterniond r(q.w, q.x, q.y, q.z);
    const Eigen::Vector3d translation(p.x, p.y, p.z);
    if (!r.coeffs().allFinite() || r.norm() < 1e-12 || !translation.allFinite()) {
      throw std::runtime_error("Nonfinite or invalid frame transform");
    }
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
    t.linear() = r.normalized().toRotationMatrix(); t.translation() = translation;
    return t;
  }
  bool capture_target_frame()
  {
    if (run_->target_frame_ready) {return true;}
    const auto frame = run_->handle->get_goal()->target_wrench.header.frame_id;
    try {
      if (frame == world_frame_) {run_->world_from_target.setIdentity();}
      else if (frame == base_frame_) {run_->world_from_target = pose_transform(accepted_pose_.pose);}
      else if (frame == run_->force_frame && run_->relative_tf_ready) {
        Eigen::Isometry3d body_from_wrist = Eigen::Isometry3d::Identity();
        body_from_wrist.linear() = run_->body_from_wrist;
        body_from_wrist.translation() = run_->wrist_position_body;
        run_->world_from_target = pose_transform(accepted_pose_.pose) * body_from_wrist;
      } else {run_->world_from_target = recent_transform(world_frame_, frame, accepted_ros_stamp_);}
      run_->target_frame_ready = true;
      run_->tf_error.clear();
      return true;
    } catch (const std::exception & e) {run_->tf_error = e.what(); return false;}
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    if (run_ || preparation_ != Preparation::Idle || restore_required_ || write_future_.valid()) {
      return CallbackReturn::FAILURE;
    }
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
      const auto stabilize_feedforward = endpoint("stabilize_feedforward_topic",
        root + "/alpha/controller/task_priority/tasks/stabilize/feedforward");
      const auto state = endpoint("state_topic", task_root + "/state");
      action_name_ = endpoint("action_name", root + "/manipulation/net_pull_admittance");
      path_name_ = endpoint("path_topic", action_name_ + "/path");
      force_topic_ = endpoint("force_topic", root + "/sensors/alpha_right/wrench/sensed");
      if (target == feedforward || target == state || feedforward == state || path_name_ == target ||
        path_name_ == state || path_name_ == feedforward)
      {throw std::invalid_argument("Command, state and path topics must be distinct");}
      if (stabilize_feedforward == target || stabilize_feedforward == feedforward ||
        stabilize_feedforward == state || stabilize_feedforward == path_name_) {
        throw std::invalid_argument("Stabilize feedforward topic must be distinct");
      }
      command_topics_ = {target, feedforward, stabilize_feedforward, state, path_name_};
      freeze_target_axes_ = get_parameter("freeze_target_axes").as_bool_array();
      if (freeze_target_axes_.size() != 4) {
        throw std::invalid_argument("freeze_target_axes needs four booleans: world x, y, z, yaw");
      }
      auto values = get_parameter("compensation_gains").as_double_array();
      if (values.size() != 6) {throw std::invalid_argument("compensation_gains needs six values: body x, y, z, roll, pitch, yaw");}
      for (size_t i = 0; i < values.size(); ++i) {
        if (!std::isfinite(values[i])) {
          throw std::invalid_argument("Compensation gains must be finite");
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
      restore_timeout_ = number("parameter_restore_timeout_sec");
      parameter_retry_interval_ = number("parameter_retry_interval_sec");
      filter_tau_ = number("filter_time_constant_sec", true);
      damping_ = number("jacobian_damping"); angular_length_ = number("angular_length_scale");
      linear_speed_ = number("max_linear_speed"); angular_speed_ = number("max_angular_speed");
      linear_accel_ = number("max_linear_acceleration"); angular_accel_ = number("max_angular_acceleration");
      lead_ = number("max_reference_lead"); max_displacement_ = number("max_displacement");
      angular_lead_ = number("max_angular_reference_lead");
      path_period_ = 1.0 / number("path_publish_rate_hz");
      const auto admittance = get_parameter("admittance_gains").as_double_array();
      const auto tolerances = get_parameter("effort_tolerances").as_double_array();
      const auto wrench_tolerances = get_parameter("wrench_tolerances").as_double_array();
      success_on_force_reached_ = get_parameter("success_on_force_reached").as_bool();
      if (wrench_tolerances.size() != 6) {throw std::invalid_argument("wrench_tolerances needs six values");}
      for (size_t i = 0; i < 6; ++i) {
        if (!positive_finite(wrench_tolerances[i])) {throw std::invalid_argument("Invalid wrench tolerance");}
        wrench_tolerances_(i) = wrench_tolerances[i];
      }
      if (admittance.size() != 6 || tolerances.size() != 4) {
        throw std::invalid_argument("admittance_gains needs six values and effort_tolerances needs four");
      }
      for (size_t i = 0; i < 6; ++i) {
        if (!std::isfinite(admittance[i]) || admittance[i] < 0.0) {
          throw std::invalid_argument("Invalid admittance gain");
        }
        admittance_gains_(i) = admittance[i];
      }
      for (size_t i = 0; i < 4; ++i) {
        if (!positive_finite(tolerances[i])) {throw std::invalid_argument("Invalid effort tolerance");}
        effort_tolerances_(i) = tolerances[i];
      }
      settle_time_ = number("settle_time_sec"); hold_position_ = number("hold_position_tolerance");
      hold_orientation_ = number("hold_orientation_tolerance");
      const double rate = number("control_rate_hz");
      if (rate > 1000.0) {throw std::invalid_argument("Invalid control rate");}
      targets_ = create_publisher<PoseStamped>(target, rclcpp::QoS(1).reliable());
      velocities_ = create_publisher<TwistStamped>(feedforward, rclcpp::QoS(1).reliable());
      stabilize_velocities_ = create_publisher<TwistStamped>(stabilize_feedforward, rclcpp::QoS(1).reliable());
      paths_ = create_publisher<nav_msgs::msg::Path>(path_name_, rclcpp::QoS(1).reliable().transient_local());
      compensation_pub_ = create_publisher<TwistStamped>(
        action_name_ + "/compensation", rclcpp::QoS(1).reliable());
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
      server_ = rclcpp_action::create_server<Admittance>(this, action_name_,
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Admittance::Goal> g) {return accept(*g);},
        [this](std::shared_ptr<AdmittanceHandle> h) {
          return run_ && run_->handle == h ? rclcpp_action::CancelResponse::ACCEPT :
                 rclcpp_action::CancelResponse::REJECT;
        }, [this](std::shared_ptr<AdmittanceHandle> h) {
          try {start(h);}
          catch (const std::exception & e) {begin_stop("PREPARATION_ERROR", e.what());}
        });
      timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / rate)), [this]() {
          try {tick();}
          catch (const std::exception & e) {
            RCLCPP_ERROR(get_logger(), "NetPullAdmittance callback error: %s", e.what());
            begin_stop("INTERNAL_ERROR", e.what());
          }
        });
      RCLCPP_INFO(get_logger(),
        "Configured %s; reference path: %s; automatic pose-option disable/restore; fixed-wrist TF",
        action_name_.c_str(), path_name_.c_str());
      if (force_limit_ == 0.0 || torque_limit_ == 0.0) {
        RCLCPP_WARN(get_logger(), "Configure positive force_limit and torque_limit before sending goals");
      }
      return CallbackReturn::SUCCESS;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "NetPullAdmittance configuration failed: %s", e.what());
      release(); return CallbackReturn::FAILURE;
    }
  }
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    if (run_ || preparation_ != Preparation::Idle || restore_required_ || write_future_.valid()) {
      return CallbackReturn::FAILURE;
    }
    targets_->on_activate(); velocities_->on_activate(); stabilize_velocities_->on_activate(); paths_->on_activate();
    compensation_pub_->on_activate();
    active_ = true;
    return CallbackReturn::SUCCESS;
  }
  void deactivate_publishers()
  {
    if (targets_) {targets_->on_deactivate();}
    if (velocities_) {velocities_->on_deactivate();}
    if (stabilize_velocities_) {stabilize_velocities_->on_deactivate();}
    if (paths_) {paths_->on_deactivate();}
    if (compensation_pub_) {compensation_pub_->on_deactivate();}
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
    if (run_ || preparation_ != Preparation::Idle || restore_required_ || write_future_.valid()) {
      RCLCPP_WARN(get_logger(), "Stop or parameter restoration still pending; retry cleanup after completion");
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
    params_.reset(); read_future_ = {}; write_future_ = {};
    preparation_ = Preparation::Idle; restore_required_ = false;
    tf_listener_.reset(); tf_buffer_.reset();
    targets_.reset(); velocities_.reset(); stabilize_velocities_.reset(); paths_.reset(); compensation_pub_.reset();
    active_ = reserved_ = false;
  }
  bool measured(PoseStamped & p) const
  {
    if (!state_ || !state_->enabled || !state_->active || !state_->has_frame_pose ||
      state_->frame_id != base_frame_ || elapsed(state_received_, Steady::now()) > state_age_)
    {return false;}
    p.header.frame_id = world_frame_; p.pose = state_->frame_pose;
    return normalize_pose(p.pose);
  }
  rclcpp_action::GoalResponse accept(const Admittance::Goal & g)
  {
    PoseStamped pose;
    const Vector6 desired = wrench_vector(g.target_wrench.wrench);
    std::string reason;
    if (!active_) {reason = "Lifecycle server inactive";}
    else if (run_ || reserved_) {reason = "Another NetPullAdmittance goal is active";}
    else if (restore_required_ || write_future_.valid()) {reason = "Controller parameter restoration is pending";}
    else if (preparation_ != Preparation::Idle) {reason = "Controller preparation is pending";}
    else if (!desired.allFinite() || !std::isfinite(desired.norm()) ||
      g.target_wrench.header.frame_id.empty() || g.target_wrench.header.frame_id.front() == '/' ||
      !positive_finite(g.max_displacement) || g.max_displacement > max_displacement_ ||
      !positive_finite(g.timeout_sec))
    {reason = "Invalid target wrench/frame, maximum displacement or timeout";}
    else if (force_limit_ <= 0.0 || torque_limit_ <= 0.0) {
      reason = "Configure positive force/torque limits first";
    } else if (!measured(pose)) {reason = "No fresh active base task state";}
    else if (targets_->get_subscription_count() == 0 || velocities_->get_subscription_count() == 0) {
      reason = "Base target or feedforward has no subscriber";
    } else if ((gains_(3) != 0.0 || gains_(4) != 0.0) &&
      stabilize_velocities_->get_subscription_count() == 0) {
      reason = "Stabilize feedforward has no subscriber";
    } else {
      try {
        const auto topic = g.force_topic.empty() ? force_topic_ : resolve(g.force_topic);
        if (std::find(command_topics_.begin(), command_topics_.end(), topic) != command_topics_.end()) {
          throw std::invalid_argument("Force topic conflicts with base action topics");
        }
      } catch (const std::exception & e) {reason = e.what();}
    }
    if (!reason.empty()) {
      RCLCPP_WARN(get_logger(), "NetPullAdmittance rejected: %s", reason.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    accepted_at_ = Steady::now(); accepted_ros_stamp_ = now(); accepted_pose_ = pose; reserved_ = true;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }
  void start(const std::shared_ptr<AdmittanceHandle> & h)
  {
    run_ = std::make_unique<Run>(); run_->handle = h;
    run_->started = run_->last_tick = accepted_at_;
    parameter_error_.clear(); preparation_ = Preparation::Idle; read_future_ = {};
    restore_required_ = true; parameter_write_error_.clear(); next_parameter_write_ = Steady::now();
    run_->initial = position(accepted_pose_.pose); run_->rotation = rotation(accepted_pose_.pose);
    PoseStamped p;
    if (!measured(p)) {begin_stop("DATA_LOSS", "Base state lost before execution"); return;}
    run_->target = make_pose(run_->initial, run_->rotation);
    record_target(run_->target);
    publish_path(true);
    try {
      const auto generation = ++generation_;
      const auto & topic = h->get_goal()->force_topic;
      const auto selected_topic = topic.empty() ? force_topic_ : resolve(topic);
      RCLCPP_INFO(get_logger(), "NetPullAdmittance wrist wrench: %s", selected_topic.c_str());
      wrench_sub_ = create_subscription<WrenchStamped>(selected_topic,
        rclcpp::SensorDataQoS(), [this, generation](WrenchStamped::ConstSharedPtr msg) {
          if (run_ && !run_->stopping && generation == generation_) {
            try {receive_wrench(*msg);}
            catch (const std::exception & e) {begin_stop("INVALID_WRENCH", e.what());}
          }
        });
    } catch (const std::exception & e) {begin_stop("INVALID_TOPIC", e.what());}
  }
  void record_target(const PoseStamped & target)
  {
    if (run_->path.size() >= 2000) {run_->path.pop_front();}
    run_->path.push_back(target);
  }
  void publish_path(bool force = false)
  {
    const auto time = Steady::now();
    if (!force && elapsed(run_->path_published, time) < path_period_) {return;}
    nav_msgs::msg::Path path;
    path.header.frame_id = world_frame_; path.header.stamp = now();
    path.poses.assign(run_->path.begin(), run_->path.end());
    paths_->publish(path); run_->path_published = time;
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

    // Wrench comparison/projection needs this transform even with zero gains.
    // The externally held arm makes the relative transform constant per goal.
    if (run_->relative_tf_ready) {return;}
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

  // Keep at most one write in flight. In particular, a pending false write
  // must complete before sending true, even after cancellation or timeout.
  // Never wait/spin in a callback: the controller may reject a busy update.
  void request_pose_option(bool automatic)
  {
    if (write_future_.valid() || Steady::now() < next_parameter_write_) {return;}
    next_parameter_write_ = Steady::now() + std::chrono::duration_cast<Steady::duration>(
      std::chrono::duration<double>(parameter_retry_interval_));
    if (!params_->service_is_ready()) {
      parameter_write_error_ = "Controller parameter service unavailable";
      return;
    }
    try {
      write_future_ = params_->set_parameters({rclcpp::Parameter(parameter_name_, automatic)});
      parameter_write_value_ = automatic;
    } catch (const std::exception & e) {
      parameter_write_error_ = e.what();
      if (!automatic) {parameter_error_ = e.what();}
    }
  }
  void poll_parameters()
  {
    if (ready(write_future_)) {
      const bool automatic = parameter_write_value_;
      bool successful = false;
      std::string reason;
      try {
        const auto result = write_future_.get();
        successful = result.size() == 1 && result.front().successful;
        if (!successful) {
          reason = result.size() == 1 ? result.front().reason : "Invalid parameter write response";
        }
      } catch (const std::exception & e) {reason = e.what();}
      write_future_ = {};
      if (successful) {
        parameter_write_error_.clear();
        if (automatic) {
          restore_required_ = false;
          RCLCPP_INFO(get_logger(), "%s restored to true", parameter_name_.c_str());
        } else if (run_ && !run_->stopping) {
          preparation_ = Preparation::Ready;
          RCLCPP_INFO(get_logger(), "%s disabled for NetPullAdmittance", parameter_name_.c_str());
        }
      } else {
        parameter_write_error_ = reason;
        const bool busy = reason == "Task priority is busy; retry the parameter update";
        if (!automatic && run_ && !run_->stopping && !busy) {
          parameter_error_ = "Cannot disable " + parameter_name_ + ": " + reason;
          preparation_ = Preparation::Idle;
        }
      }
      next_parameter_write_ = Steady::now() + std::chrono::duration_cast<Steady::duration>(
        std::chrono::duration<double>(parameter_retry_interval_));
    }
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
      preparation_ = Preparation::Disabling;
    } catch (const std::exception & e) {
      preparation_ = Preparation::Idle;
      parameter_error_ = e.what();
      RCLCPP_ERROR(get_logger(), "Controller configuration check: %s", e.what());
    }
  }
  void publish_velocity(const Vector6 & v)
  {
    TwistStamped msg; msg.header.frame_id = world_frame_; msg.header.stamp = now();
    msg.twist.linear = vector_message(v.head<3>());
    msg.twist.angular = vector_message(v.tail<3>());
    compensation_pub_->publish(msg);
    TwistStamped base_msg = msg;
    base_msg.twist.angular.x = 0.0; base_msg.twist.angular.y = 0.0;
    velocities_->publish(base_msg);
    TwistStamped tilt_msg = msg;
    tilt_msg.twist.linear = geometry_msgs::msg::Vector3{};
    tilt_msg.twist.angular.z = 0.0;
    stabilize_velocities_->publish(tilt_msg);
  }
  void begin_stop(const std::string & reason, const std::string & detail)
  {
    if (!run_ || run_->stopping) {return;}
    run_->stopping = true; run_->reason = reason; run_->detail = detail;
    run_->stop_started = Steady::now(); run_->velocity.setZero();
    run_->reference_velocity.setZero(); wrench_sub_.reset();
    // Reads may be abandoned, but keep any pending false write until its
    // response arrives, then serialize the restoring true write after it.
    read_future_ = {}; preparation_ = Preparation::Idle;
    publish_velocity(Vector6::Zero());
    PoseStamped hold;
    if (measured(hold) && targets_->get_subscription_count() > 0) {
      hold.header.stamp = now(); run_->hold = hold; run_->stop_sequence = state_sequence_;
      targets_->publish(hold); record_target(hold);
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
    publish_velocity(Vector6::Zero());
    auto result = std::make_shared<Admittance::Result>();
    result->success = run_->reason == "FORCE_REACHED" && run_->hold_confirmed &&
      !restore_required_ && !run_->handle->is_canceling();
    result->reason = restore_required_ ? "PARAMETER_RESTORE_ERROR" : run_->reason;
    result->hold_confirmed = run_->hold_confirmed;
    result->force_reached = run_->force_reached;
    for (size_t i = 0; i < 4; ++i) {result->controlled_error[i] = run_->error(i);}
    result->message = run_->detail + (result->hold_confirmed ?
      "; zero feedforward and hold target confirmed" : "; hold/zero feedforward NOT confirmed") +
      (restore_required_ ? "; auto_update_target_pose=true NOT confirmed; restoration continues: " +
      (parameter_write_error_.empty() ? std::string("parameter response pending") : parameter_write_error_) :
      "; auto_update_target_pose restored to true");
    if (restore_required_) {RCLCPP_ERROR(get_logger(), "%s", result->message.c_str());}
    if (state_ && state_->has_frame_pose) {
      result->displacement = vector_message(run_->rotation.conjugate() *
        (position(state_->frame_pose) - run_->initial));
    }
    publish_path(true);
    if (run_->handle->is_canceling()) {
      if (!restore_required_) {result->reason = "CANCELED";}
      run_->handle->canceled(result);
    } else if (result->success) {run_->handle->succeed(result);}
    else {run_->handle->abort(result);}
    run_.reset(); reserved_ = false;
    if (!active_) {deactivate_publishers();}
  }
  void tick()
  {
    poll_parameters();
    if (!run_) {
      // A bounded action result must not release ownership of an unresolved
      // write. Keep restoring in the background and reject new goals meanwhile.
      if (restore_required_) {request_pose_option(true);}
      return;
    }
    const auto time = Steady::now();
    const double duration = elapsed(run_->started, time);
    const double dt = std::clamp(elapsed(run_->last_tick, time), 0.0, 0.1);
    run_->last_tick = time;
    if (run_->stopping) {
      publish_velocity(Vector6::Zero());
      if (!run_->hold) {
        PoseStamped hold;
        if (measured(hold) && targets_->get_subscription_count() > 0) {
          hold.header.stamp = now(); run_->hold = hold; run_->stop_sequence = state_sequence_;
          targets_->publish(hold); record_target(hold);
        }
      }
      run_->hold_confirmed = run_->hold_confirmed || hold_reflected();
      if (run_->hold_confirmed || elapsed(run_->stop_started, time) >= stop_timeout_) {
        if (!run_->restore_started) {run_->restore_started = time;}
        if (restore_required_) {request_pose_option(true);}
        if (!restore_required_ || elapsed(*run_->restore_started, time) >= restore_timeout_) {
          finish_stop(); return;
        }
      }
      feedback(duration);
      return;
    }
    if (run_->handle->is_canceling()) {begin_stop("CANCELED", "NetPullAdmittance canceled"); return;}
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
    if ((gains_(3) != 0.0 || gains_(4) != 0.0) &&
      stabilize_velocities_->get_subscription_count() == 0) {
      begin_stop("DATA_LOSS", "Stabilize feedforward subscriber lost"); return;
    }
    if ((position(base.pose) - run_->initial).norm() >= run_->handle->get_goal()->max_displacement) {
      begin_stop("MOTION_LIMIT", "Maximum measured base displacement reached"); return;
    }
    if (!run_->moving) {
      if (duration >= prepare_timeout_) {
        if (!run_->tf_error.empty()) {begin_stop("TF_ERROR", run_->tf_error);}
        else {begin_stop("PREPARATION_TIMEOUT", "Controller configuration, wrench or frames unavailable");}
        return;
      }
      if (preparation_ == Preparation::Idle && params_->service_is_ready()) {
        read_future_ = params_->get_parameters({parameter_name_, "active_base_dofs",
          "tasks." + task_id_ + ".activation"});
        preparation_ = Preparation::Reading;
      }
      if (preparation_ == Preparation::Disabling) {request_pose_option(false);}
      if (preparation_ != Preparation::Ready || !run_->wrench || !run_->relative_tf_ready ||
        !capture_target_frame()) {feedback(duration); return;}
      run_->moving = true;
    }
    if (elapsed(run_->wrench_received, time) > wrench_age_ ||
      (now() - rclcpp::Time(run_->wrench->header.stamp, get_clock()->get_clock_type())).seconds() > wrench_age_)
    {begin_stop("DATA_LOSS", "Estimated wrench stale"); return;}
    const auto current_rotation = rotation(base.pose);
    Eigen::Isometry3d body_from_wrist = Eigen::Isometry3d::Identity();
    body_from_wrist.linear() = run_->body_from_wrist;
    body_from_wrist.translation() = run_->wrist_position_body;
    const Eigen::Isometry3d world_from_wrist = pose_transform(base.pose) * body_from_wrist;
    run_->desired_wrist = net_pull_admittance::transform_wrench(
      world_from_wrist.inverse() * run_->world_from_target,
      wrench_vector(run_->handle->get_goal()->target_wrench.wrench));
    run_->error_wrist = sign_ * run_->filtered - run_->desired_wrist;
    const auto jacobian = pull_net::wrist_jacobian(current_rotation * run_->wrist_position_body,
      current_rotation.toRotationMatrix() * run_->body_from_wrist);
    const Vector6 enabled_error = net_pull_admittance::enabled_wrench_error(
      run_->error_wrist, admittance_gains_);
    run_->error = jacobian.transpose() * enabled_error;
    Eigen::Vector4d desired_reference_velocity =
      net_pull_admittance::reference_velocity(jacobian, run_->error_wrist, admittance_gains_);
    if (!run_->desired_wrist.allFinite() || !run_->error.allFinite() ||
      !desired_reference_velocity.allFinite()) {
      begin_stop("NUMERICAL_ERROR", "Nonfinite force error or reference velocity"); return;
    }
    for (Eigen::Index axis = 0; axis < 4; ++axis) {
      if (freeze_target_axes_[static_cast<size_t>(axis)]) {desired_reference_velocity(axis) = 0.0;}
    }
    run_->reference_velocity = pull_net::limit_velocity(desired_reference_velocity,
      run_->reference_velocity, dt, linear_speed_, angular_speed_, linear_accel_, angular_accel_);
    Eigen::Vector3d lead_reference = position(run_->target.pose);
    for (Eigen::Index axis = 0; axis < 3; ++axis) {
      if (freeze_target_axes_[static_cast<size_t>(axis)]) {lead_reference(axis) = position(base.pose)(axis);}
    }
    Eigen::Vector3d next_position = net_pull_admittance::integrate_position(
      lead_reference, position(base.pose), run_->reference_velocity.head<3>(), dt, lead_);
    for (Eigen::Index axis = 0; axis < 3; ++axis) {
      if (freeze_target_axes_[static_cast<size_t>(axis)]) {
        next_position(axis) = run_->initial(axis);
      }
    }
    if ((next_position - run_->initial).norm() >= run_->handle->get_goal()->max_displacement) {
      begin_stop("MOTION_LIMIT", "Reference would exceed maximum base displacement"); return;
    }
    const double next_yaw = freeze_target_axes_[3] ? yaw(run_->rotation) :
      net_pull_admittance::integrate_yaw(yaw(rotation(run_->target.pose)),
      yaw(current_rotation), run_->reference_velocity(3), dt, angular_lead_);
    const Eigen::Quaterniond next_rotation = Eigen::Quaterniond(Eigen::AngleAxisd(
      std::remainder(next_yaw - yaw(run_->rotation), 2.0 * std::acos(-1.0)),
      Eigen::Vector3d::UnitZ())) * run_->rotation;
    run_->target = make_pose(next_position, next_rotation);
    targets_->publish(run_->target); record_target(run_->target); publish_path();
    bool within = net_pull_admittance::within_tolerance(run_->error, effort_tolerances_);
    if (success_on_force_reached_) {
      within = (enabled_error.cwiseAbs().array() <= wrench_tolerances_.array()).all();
    }
    if (!admittance_gains_.isZero(0.0) && within) {
      if (!run_->settled_since) {run_->settled_since = time;}
      run_->force_reached = elapsed(*run_->settled_since, time) >= settle_time_;
    } else {run_->settled_since.reset(); run_->force_reached = false;}
    if (success_on_force_reached_ && run_->force_reached) {
      begin_stop("FORCE_REACHED", "Target wrench maintained within tolerance"); return;
    }
    Vector6 desired = Vector6::Zero();
    if (!gains_.isZero(0.0)) {
      const double wrist_force_z = sign_ * run_->filtered(2);
      const Eigen::Vector3d base_velocity = wrist_force_z * gains_.head<3>();
      desired.head<3>() = current_rotation * base_velocity;
      desired.tail<3>() = current_rotation * (wrist_force_z * gains_.tail<3>());
    }
    if (!desired.allFinite()) {begin_stop("NUMERICAL_ERROR", "Nonfinite compensation velocity"); return;}
    for (Eigen::Index offset : {0, 3}) {
      const double speed_limit = offset == 0 ? linear_speed_ : angular_speed_;
      const double accel_limit = offset == 0 ? linear_accel_ : angular_accel_;
      auto part = desired.segment<3>(offset);
      if (part.norm() > speed_limit) {part *= speed_limit / part.norm();}
      Eigen::Vector3d step = part - run_->velocity.segment<3>(offset);
      if (step.norm() > accel_limit * dt) {step *= accel_limit * dt / step.norm();}
      run_->velocity.segment<3>(offset) += step;
    }
    publish_velocity(run_->velocity);
    feedback(duration);
  }
  void feedback(double duration)
  {
    auto msg = std::make_shared<Admittance::Feedback>();
    msg->phase = run_->stopping ? "STOPPING" : (!run_->moving ? "PREPARING" :
      (run_->force_reached ? "HOLDING" : "REGULATING"));
    msg->force_reached = run_->force_reached;
    if (state_) {
      msg->displacement = vector_message(run_->rotation.conjugate() *
        (position(state_->frame_pose) - run_->initial));
    }
    if (run_->wrench) {
      msg->measured_wrench = *run_->wrench;
      msg->measured_wrench.wrench = wrench_message(sign_ * run_->filtered);
      msg->target_wrench.header = run_->wrench->header;
      msg->target_wrench.wrench = wrench_message(run_->desired_wrist);
    }
    msg->wrench_error = wrench_message(run_->error_wrist);
    for (size_t i = 0; i < 4; ++i) {msg->controlled_error[i] = run_->error(i);}
    msg->feedforward.header.frame_id = world_frame_; msg->feedforward.header.stamp = now();
    msg->feedforward.twist.linear = vector_message(run_->velocity.head<3>());
    msg->feedforward.twist.angular = vector_message(run_->velocity.tail<3>());
    msg->remaining_sec = std::max(0.0, run_->handle->get_goal()->timeout_sec - duration);
    run_->handle->publish_feedback(msg);
  }

  bool active_{false}, reserved_{false}, success_on_force_reached_{false};
  uint64_t generation_{0}, state_sequence_{0};
  std::string world_frame_, base_frame_, task_id_, parameter_name_, action_name_, path_name_, parameter_error_;
  std::string force_topic_;
  std::vector<std::string> command_topics_;
  std::vector<bool> freeze_target_axes_{false, false, false, false};
  Vector6 gains_{Vector6::Zero()};
  double sign_{1.0}, force_limit_{0.0}, torque_limit_{0.0};
  double state_age_{0.5}, wrench_age_{0.5}, prepare_timeout_{3.0}, stop_timeout_{2.0};
  double tf_timeout_{0.05};
  double tf_max_age_{0.1};
  double filter_tau_{0.1}, damping_{0.05}, angular_length_{0.2};
  double linear_speed_{0.02}, angular_speed_{0.05}, linear_accel_{0.02}, angular_accel_{0.05};
  double lead_{0.05}, max_displacement_{1.0}, angular_lead_{0.1}, path_period_{0.5};
  double settle_time_{0.5}, hold_position_{1e-5}, hold_orientation_{1e-5};
  Vector6 admittance_gains_{Vector6::Zero()};
  Vector6 wrench_tolerances_{Vector6::Constant(2.0)};
  Eigen::Vector4d effort_tolerances_{Eigen::Vector4d::Constant(0.5)};
  PoseStamped accepted_pose_;
  rclcpp::Time accepted_ros_stamp_{0, 0, RCL_ROS_TIME};
  Preparation preparation_{Preparation::Idle};
  std::shared_future<std::vector<rclcpp::Parameter>> read_future_;
  std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> write_future_;
  bool restore_required_{false}, parameter_write_value_{false};
  double restore_timeout_{5.0}, parameter_retry_interval_{0.1};
  Steady::time_point next_parameter_write_;
  std::string parameter_write_error_;
  Steady::time_point accepted_at_, state_received_;
  std::unique_ptr<Run> run_;
  TaskState::SharedPtr state_;
  rclcpp::AsyncParametersClient::SharedPtr params_;
  rclcpp_lifecycle::LifecyclePublisher<PoseStamped>::SharedPtr targets_;
  rclcpp_lifecycle::LifecyclePublisher<TwistStamped>::SharedPtr velocities_;
  rclcpp_lifecycle::LifecyclePublisher<TwistStamped>::SharedPtr stabilize_velocities_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr paths_;
  rclcpp_lifecycle::LifecyclePublisher<TwistStamped>::SharedPtr compensation_pub_;
  rclcpp::Subscription<TaskState>::SharedPtr states_;
  rclcpp::Subscription<WrenchStamped>::SharedPtr wrench_sub_;
  rclcpp_action::Server<Admittance>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
};
}  // namespace sura_task_priority_actions

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sura_task_priority_actions::NetPullAdmittanceServer>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
