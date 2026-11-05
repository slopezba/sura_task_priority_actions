#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "sura_task_priority_actions/action/estimate_net_wrench.hpp"
#include "sura_task_priority_actions/net_wrench_model.hpp"

namespace sura_task_priority_actions
{
namespace model = net_wrench;
using Estimate = action::EstimateNetWrench;
using Handle = rclcpp_action::ServerGoalHandle<Estimate>;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using Steady = std::chrono::steady_clock;

class EstimateNetWrenchServer : public rclcpp_lifecycle::LifecycleNode
{
public:
  EstimateNetWrenchServer() : LifecycleNode("estimate_net_wrench_action_server")
  {
    declare_parameter<std::string>("robot_namespace", "cirtesub");
    declare_parameter<std::string>("action_name", "");
    declare_parameter<std::string>("world_frame", "world_ned");
    declare_parameter("control_rate_hz", 30.0);
    declare_parameter("tf_max_age_sec", 0.3);
    declare_parameter("capture_timeout_sec", 2.0);
    declare_parameter("model_calibrated", false);
    // -1 follows the observed Stonefish wrist sensor convention; +1 reports
    // the external net-on-robot reaction used internally by the model.
    declare_parameter("wrench_sign", -1.0);
    declare_parameter<std::string>("force_model", "physics");
    declare_parameter<std::vector<double>>("calibration.distance", {0, 0.055, 0.2, 0.4, 0.6});
    declare_parameter<std::vector<double>>("calibration.force", {0, 0, 4.9, 10.6, 21.9});
    declare_parameter("calibration.extrapolate", true);
    declare_parameter("anchors_absolute", false);
    declare_parameter<std::vector<double>>("anchors", {
      0, -1, -1, 0, 1, -1, 0, -1, 1, 0, 1, 1});
    declare_parameter<std::vector<double>>("stiffness", {20, 20, 20, 20});
    declare_parameter<std::vector<double>>("damping", {1, 1, 1, 1});
    declare_parameter<std::vector<double>>("initial_tension", {0, 0, 0, 0});
    declare_parameter<std::vector<double>>("rest_lengths", std::vector<double>{});
    declare_parameter<std::vector<double>>("gravity", {0, 0, 9.81});
    declare_parameter<std::vector<double>>("water_current", {0, 0, 0});
    declare_parameter<std::vector<double>>("hydro_axis", {0, 1, 0});
    declare_parameter("effective_mass", 0.0);
    declare_parameter("displaced_volume", 0.0);
    declare_parameter("water_density", 1000.0);
    declare_parameter("cn", 1.2);
    declare_parameter("ct", 0.01);
    declare_parameter("viscosity", 1e-6);
    declare_parameter("twine_diameter", 0.0025);
    declare_parameter("hydro_length", 0.0);
    declare_parameter("mesh.enabled", false);
    declare_parameter("mesh.width", 5.0);
    declare_parameter("mesh.height", 3.0);
    declare_parameter("mesh.bar", 0.015);
    declare_parameter("mesh.opening_deg", 90.0);
    declare_parameter("mesh.twine_density", 1140.0);
    declare_parameter("mesh.twine_modulus", 1e9);
    declare_parameter("mesh.knot_diameter", 0.006);
    declare_parameter("mesh.knot_stiffness", 0.05);
    declare_parameter("mesh.frame_diameter", 0.02);
    declare_parameter("mesh.frame_density", 950.0);
    declare_parameter("mesh.lead_spacing", 0.5);
    declare_parameter("mesh.lead_mass", 1.10);
    declare_parameter("mesh.damping_time", 1e-4);
    declare_parameter("mesh.load_fraction", 1.0);
    declare_parameter("mesh.parallel_paths", 1.0);
    for (const auto & side : {"left", "right"}) {
      const auto prefix = std::string("arms.") + side;
      declare_parameter<std::string>(prefix + ".tool_frame", "");
      declare_parameter<std::string>(prefix + ".output_frame", "");
      declare_parameter<std::vector<double>>(prefix + ".contact_offset", {0, 0, 0});
    }
  }

private:
  static double elapsed(Steady::time_point t)
  {return std::chrono::duration<double>(Steady::now() - t).count();}

  static void frame_valid(const std::string & frame)
  {
    if (frame.empty() || frame.front() == '/' || frame.find_first_of(" \t\n\r") != std::string::npos) {
      throw std::invalid_argument("Invalid TF frame: " + frame);
    }
  }

  static Eigen::Isometry3d transform(const geometry_msgs::msg::Transform & msg)
  {
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    result.translation() = Eigen::Vector3d(msg.translation.x, msg.translation.y, msg.translation.z);
    const auto & q = msg.rotation;
    Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    if (!result.translation().allFinite() || !rotation.coeffs().allFinite() ||
      std::abs(rotation.norm() - 1.0) > 0.01)
    {throw std::runtime_error("Invalid TF pose");}
    result.linear() = rotation.normalized().toRotationMatrix();
    return result;
  }

  Eigen::Vector3d vector_parameter(const std::string & key)
  {
    const auto v = get_parameter(key).as_double_array();
    if (v.size() != 3) {throw std::invalid_argument(key + " must contain 3 values");}
    Eigen::Vector3d result(v[0], v[1], v[2]);
    if (!result.allFinite()) {throw std::invalid_argument(key + " must be finite");}
    return result;
  }

  double scalar(const std::string & key, bool positive = false)
  {
    const double value = get_parameter(key).as_double();
    if (!std::isfinite(value) || value < 0 || (positive && value == 0)) {
      throw std::invalid_argument("Invalid " + key);
    }
    return value;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    try {
      robot_ = get_parameter("robot_namespace").as_string();
      while (!robot_.empty() && robot_.front() == '/') {robot_.erase(0, 1);}
      while (!robot_.empty() && robot_.back() == '/') {robot_.pop_back();}
      root_ = robot_.empty() ? "" : "/" + robot_;
      world_ = get_parameter("world_frame").as_string();
      frame_valid(world_);
      const double rate = scalar("control_rate_hz", true);
      if (rate < 1 || rate > 500) {throw std::invalid_argument("Rate must be 1..500 Hz");}
      max_age_ = scalar("tf_max_age_sec", true);
      capture_timeout_ = scalar("capture_timeout_sec", true);
      wrench_sign_ = get_parameter("wrench_sign").as_double();
      if (wrench_sign_ != -1.0 && wrench_sign_ != 1.0) {
        throw std::invalid_argument("wrench_sign must be -1.0 (sensor) or +1.0 (net on robot)");
      }
      const auto mode = get_parameter("force_model").as_string();
      if (mode != "physics" && mode != "calibrated_pull") {
        throw std::invalid_argument("force_model must be physics or calibrated_pull");
      }
      use_curve_ = mode == "calibrated_pull";
      if (use_curve_) {
        curve_.distance = get_parameter("calibration.distance").as_double_array();
        curve_.force = get_parameter("calibration.force").as_double_array();
        curve_.extrapolate = get_parameter("calibration.extrapolate").as_bool();
        model::validate(curve_);
        RCLCPP_INFO(get_logger(), "Calibrated pull response: %zu samples, %.3f m range; "
          "magnitude curve with configured output sign; no extra gravity or drag", curve_.distance.size(),
          curve_.distance.back());
      }
      if (!use_curve_) {
        absolute_ = get_parameter("anchors_absolute").as_bool();
        anchors_ = get_parameter("anchors").as_double_array();
        stiffness_ = get_parameter("stiffness").as_double_array();
        damping_ = get_parameter("damping").as_double_array();
        tensions_ = get_parameter("initial_tension").as_double_array();
        lengths_ = get_parameter("rest_lengths").as_double_array();
        const auto count = stiffness_.size();
        if (count == 0 || anchors_.size() != 3 * count || damping_.size() != count ||
          tensions_.size() != count || (!lengths_.empty() && lengths_.size() != count))
        {throw std::invalid_argument("Inconsistent anchor/branch parameter sizes");}
        for (const auto a : anchors_) {
          if (!std::isfinite(a)) {throw std::invalid_argument("Non-finite anchor");}
        }
        for (size_t i = 0; i < count; ++i) {
          if (!std::isfinite(stiffness_[i]) || stiffness_[i] <= 0 ||
            !std::isfinite(damping_[i]) || damping_[i] < 0 ||
            !std::isfinite(tensions_[i]) || tensions_[i] < 0 ||
            (!lengths_.empty() && (!std::isfinite(lengths_[i]) || lengths_[i] <= 0)))
          {throw std::invalid_argument("Invalid stiffness, damping, tension or rest length");}
        }
        params_.gravity = vector_parameter("gravity");
        params_.current = vector_parameter("water_current");
        params_.hydro_axis = vector_parameter("hydro_axis");
        if (params_.hydro_axis.norm() < 1e-9) {throw std::invalid_argument("Zero hydro_axis");}
        params_.hydro_axis.normalize();
        params_.mass = scalar("effective_mass");
        params_.volume = scalar("displaced_volume");
        params_.rho = scalar("water_density", true);
        params_.cn = scalar("cn"); params_.ct = scalar("ct");
        params_.viscosity = scalar("viscosity");
        params_.diameter = scalar("twine_diameter", true);
        params_.hydro_length = scalar("hydro_length");
        use_mesh_ = get_parameter("mesh.enabled").as_bool();
        if (use_mesh_) {
          mesh_.width = scalar("mesh.width", true); mesh_.height = scalar("mesh.height", true);
          mesh_.bar = scalar("mesh.bar", true); mesh_.opening_deg = scalar("mesh.opening_deg", true);
          mesh_.diameter = params_.diameter;
          mesh_.density = scalar("mesh.twine_density", true);
          mesh_.modulus = scalar("mesh.twine_modulus", true);
          mesh_.knot_diameter = scalar("mesh.knot_diameter");
          mesh_.knot_stiffness = scalar("mesh.knot_stiffness", true);
          mesh_.frame_diameter = scalar("mesh.frame_diameter", true);
          mesh_.frame_density = scalar("mesh.frame_density", true);
          mesh_.lead_spacing = scalar("mesh.lead_spacing", true);
          mesh_.lead_mass = scalar("mesh.lead_mass");
          mesh_.damping_time = scalar("mesh.damping_time");
          mesh_.load_fraction = scalar("mesh.load_fraction");
          mesh_.parallel_paths = scalar("mesh.parallel_paths", true);
          const auto properties = model::mesh_properties(mesh_);
          params_.mass = properties.mass * mesh_.load_fraction;
          params_.volume = properties.volume * mesh_.load_fraction;
          params_.hydro_length = properties.twine_length * mesh_.load_fraction;
          RCLCPP_INFO(get_logger(),
            "Nominal mesh %.3fx%.3f m; opening %.4fx%.4f m; dry mass %.3f kg "
            "(leads %.3f kg); effective load fraction %.3f",
            properties.width, properties.height, properties.mesh_width, properties.mesh_height,
            properties.mass, properties.lead_mass, mesh_.load_fraction);
          RCLCPP_WARN(get_logger(), "Mesh load fraction and parallel paths are assumed, not measured; "
            "nominal intact mesh excludes damage and mooring mass");
        }
      }
      for (const auto & side : {"left", "right"}) {
        auto frame = get_parameter(std::string("arms.") + side + ".tool_frame").as_string();
        if (frame.empty()) {
          frame = (robot_.empty() ? "" : robot_ + "/") + "alpha_" + side + "/standard_jaws_tool";
        }
        frame_valid(frame);
        if (frame == world_) {throw std::invalid_argument("Tool must differ from world_frame");}
        frames_.push_back(frame);
        auto output = get_parameter(std::string("arms.") + side + ".output_frame").as_string();
        if (output.empty()) {
          output = (robot_.empty() ? "" : robot_ + "/") + "alpha_" + side + "/ee_base_link";
        }
        frame_valid(output);
        output_frames_.push_back(output);
        offsets_.push_back(vector_parameter(std::string("arms.") + side + ".contact_offset"));
        publishers_.push_back(create_publisher<geometry_msgs::msg::WrenchStamped>(
          root_ + "/manipulation/estimated_net_wrench/" + side, rclcpp::QoS(1)));
      }
      buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
      auto name = get_parameter("action_name").as_string();
      if (name.empty()) {name = root_ + "/manipulation/estimate_net_wrench";}
      server_ = rclcpp_action::create_server<Estimate>(this, name,
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Estimate::Goal> goal) {
          if (!active_ || reserved_ || (goal->arm != "left" && goal->arm != "right") ||
            !std::isfinite(goal->duration_sec) || goal->duration_sec < 0)
          {return rclcpp_action::GoalResponse::REJECT;}
          reserved_ = true;
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](std::shared_ptr<Handle> h) {
          return handle_ == h ? rclcpp_action::CancelResponse::ACCEPT :
                 rclcpp_action::CancelResponse::REJECT;
        },
        [this](std::shared_ptr<Handle> h) {
          handle_ = h;
          arm_ = h->get_goal()->arm == "left" ? 0 : 1;
          params_.contact_offset = offsets_[arm_];
          started_ = Steady::now();
          captured_ = false;
          grasp_ = geometry_msgs::msg::PoseStamped{};
          last_wrench_ = geometry_msgs::msg::WrenchStamped{};
          tick();
        });
      timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / rate)),
        [this]() {tick();});
      if (!use_curve_ && !get_parameter("model_calibrated").as_bool()) {
        RCLCPP_WARN(get_logger(), "Uncalibrated reduced net model: assumed parameters, not a force measurement");
      }
      RCLCPP_INFO(get_logger(), "Configured %s (TF only; wrench sign %+.0f)",
        name.c_str(), wrench_sign_);
      return CallbackReturn::SUCCESS;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Configuration failed: %s", e.what());
      release();
      return CallbackReturn::FAILURE;
    }
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    for (const auto & pub : publishers_) {pub->on_activate();}
    active_ = true;
    return CallbackReturn::SUCCESS;
  }
  void stop()
  {
    if (handle_) {finish(false, "Server stopped");}
    active_ = reserved_ = false;
    for (const auto & pub : publishers_) {pub->on_deactivate();}
  }
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {stop(); return CallbackReturn::SUCCESS;}
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {stop(); release(); return CallbackReturn::SUCCESS;}
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {stop(); release(); return CallbackReturn::SUCCESS;}
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override
  {stop(); release(); return CallbackReturn::SUCCESS;}
  void release()
  {
    timer_.reset(); server_.reset(); listener_.reset(); buffer_.reset();
    publishers_.clear(); frames_.clear(); output_frames_.clear(); offsets_.clear(); branches_.clear();
    active_ = reserved_ = false;
  }

  void finish(bool success, const std::string & message)
  {
    auto result = std::make_shared<Estimate::Result>();
    result->success = success; result->message = message;
    result->grasp_pose = grasp_; result->predicted_wrench = last_wrench_;
    if (handle_->is_canceling()) {handle_->canceled(result);}
    else if (success) {handle_->succeed(result);}
    else {handle_->abort(result);}
    handle_.reset();
    reserved_ = false;
  }

  void tick()
  {
    if (!active_ || !handle_) {return;}
    if (handle_->is_canceling()) {finish(false, "Estimation canceled"); return;}
    try {
      // Non-blocking lookup; freshness uses ROS time, action deadlines use steady time.
      const auto tf = buffer_->lookupTransform(world_, frames_[arm_], tf2::TimePointZero);
      const rclcpp::Time stamp(tf.header.stamp, get_clock()->get_clock_type());
      const double age = (now() - stamp).seconds();
      if (stamp.nanoseconds() == 0 || age > max_age_ || age < -0.05) {
        throw std::runtime_error("Missing, stale or future-dated tool TF");
      }
      const auto & q = tf.transform.rotation;
      const auto & t = tf.transform.translation;
      const Eigen::Isometry3d pose = transform(tf.transform);
      Eigen::Isometry3d output_from_tool = Eigen::Isometry3d::Identity();
      if (output_frames_[arm_] != frames_[arm_]) {
        // Same timestamp as the contact pose. Resolve before capturing so a
        // missing output TF uses the normal initial preparation deadline.
        output_from_tool = transform(buffer_->lookupTransform(
          output_frames_[arm_], frames_[arm_], stamp).transform);
      }
      geometry_msgs::msg::PoseStamped current;
      current.header = tf.header;
      current.pose.position.x = t.x; current.pose.position.y = t.y; current.pose.position.z = t.z;
      current.pose.orientation = q;
      const Eigen::Vector3d point = model::contact(pose, params_);
      if (!captured_) {
        grasp_ = current;
        origin_ = previous_ = point;
        previous_stamp_ = stamp.nanoseconds();
        velocity_.setZero();
        branches_.clear();
        for (size_t i = 0; !use_curve_ && i < stiffness_.size(); ++i) {
          Eigen::Vector3d anchor(anchors_[3 * i], anchors_[3 * i + 1], anchors_[3 * i + 2]);
          if (!absolute_) {anchor += point;}
          const double length = (anchor - point).norm();
          const double stiffness = use_mesh_ ? model::mesh_path_stiffness(mesh_, length) : stiffness_[i];
          const double damping = use_mesh_ ? mesh_.damping_time * stiffness : damping_[i];
          const double rest = lengths_.empty() ? length - tensions_[i] / stiffness : lengths_[i];
          if (length < 1e-6 || rest <= 0 || !std::isfinite(rest)) {
            finish(false, "Degenerate branch or initial tension exceeds k * initial length");
            return;
          }
          branches_.push_back({anchor, rest, stiffness, damping});
        }
        if (!use_curve_) {
          reference_force_world_ = model::force_in_world(pose, velocity_, branches_, params_);
        }
        captured_ = true;
        captured_at_ = Steady::now();
      } else {
        const double dt = (stamp.nanoseconds() - previous_stamp_) * 1e-9;
        if (dt < 0) {throw std::runtime_error("TF time moved backwards; trigger a new reference");}
        if (dt > 0) {
          velocity_ = (point - previous_) / dt;
          previous_ = point; previous_stamp_ = stamp.nanoseconds();
        }
      }
      const auto at_tool = use_curve_ ? model::predict_pull(pose, origin_, params_, curve_) :
        model::predict(pose, velocity_, branches_, params_, reference_force_world_);
      auto predicted = model::transform_wrench(output_from_tool, at_tool);
      // Reverse the entire wrench, preserving its force/moment relationship.
      predicted.force *= wrench_sign_;
      predicted.torque *= wrench_sign_;
      last_wrench_.header = current.header;
      last_wrench_.header.frame_id = output_frames_[arm_];
      auto & w = last_wrench_.wrench;
      w.force.x = predicted.force.x(); w.force.y = predicted.force.y(); w.force.z = predicted.force.z();
      w.torque.x = predicted.torque.x(); w.torque.y = predicted.torque.y(); w.torque.z = predicted.torque.z();
      publishers_[arm_]->publish(last_wrench_);
      auto feedback = std::make_shared<Estimate::Feedback>();
      feedback->grasp_pose = grasp_; feedback->current_pose = current;
      const Eigen::Vector3d displacement = point - origin_;
      feedback->displacement.x = displacement.x();
      feedback->displacement.y = displacement.y(); feedback->displacement.z = displacement.z();
      feedback->predicted_wrench = last_wrench_;
      handle_->publish_feedback(feedback);
      const double duration = handle_->get_goal()->duration_sec;
      if (duration > 0 && elapsed(captured_at_) >= duration) {finish(true, "Estimation completed");}
    } catch (const std::exception & e) {
      if (captured_ || elapsed(started_) >= capture_timeout_) {finish(false, e.what());}
    }
  }

  bool active_{false}, reserved_{false}, absolute_{false}, captured_{false};
  size_t arm_{0};
  double max_age_{0.3}, capture_timeout_{2};
  double wrench_sign_{-1.0};
  std::string robot_, root_, world_;
  std::vector<std::string> frames_;
  std::vector<std::string> output_frames_;
  std::vector<Eigen::Vector3d> offsets_;
  std::vector<double> anchors_, stiffness_, damping_, tensions_, lengths_;
  model::Parameters params_;
  model::Mesh mesh_;
  model::PullCurve curve_;
  bool use_curve_{false};
  bool use_mesh_{false};
  std::vector<model::Branch> branches_;
  Eigen::Vector3d origin_, previous_, velocity_;
  Eigen::Vector3d reference_force_world_{Eigen::Vector3d::Zero()};
  int64_t previous_stamp_{0};
  Steady::time_point started_, captured_at_;
  geometry_msgs::msg::PoseStamped grasp_;
  geometry_msgs::msg::WrenchStamped last_wrench_;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  std::vector<rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::WrenchStamped>::SharedPtr> publishers_;
  rclcpp_action::Server<Estimate>::SharedPtr server_;
  std::shared_ptr<Handle> handle_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace sura_task_priority_actions

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sura_task_priority_actions::EstimateNetWrenchServer>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
