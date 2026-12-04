#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include <kdl/chaindynparam.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include "cartridge_sim/msg/cartesian_servo_target.hpp"
#include "cartridge_sim/msg/cartesian_state.hpp"
#include "cartridge_sim/payload_gravity.hpp"
#include "cartridge_sim/srv/cartesian_status.hpp"
#include "cartridge_sim/srv/move_cartesian.hpp"
#include "cartridge_sim/srv/set_payload.hpp"
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <urdf/model.h>
#include <kdl_parser/kdl_parser.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>

class IiwaEffortHold : public rclcpp::Node
{
public:
  IiwaEffortHold() : Node("iiwa_effort_hold")
  {
    rapid_cycle_ = declare_parameter<bool>("rapid_cycle", false);
    cycle_kp_ = declare_parameter<double>("cycle_kp", 64.0);
    cycle_load_kp_ = declare_parameter<double>("cycle_load_kp", 81.0);
    motion_speed_scale_ = declare_parameter<double>("motion_speed_scale", 1.0);
    if (!std::isfinite(motion_speed_scale_) || motion_speed_scale_ < 1.0 || motion_speed_scale_ > 3.0) {
      throw std::runtime_error("motion_speed_scale must be within [1.0, 3.0]");
    }
    placement_speed_scale_ = declare_parameter<double>("placement_speed_scale", 1.0);
    if (!std::isfinite(placement_speed_scale_) ||
      placement_speed_scale_ < 0.5 || placement_speed_scale_ > 1.25)
    {
      throw std::runtime_error("placement_speed_scale must be within [0.5, 1.25]");
    }
    extraction_kp_ = declare_parameter<double>("extraction_kp", 18.0);
    if (!std::isfinite(extraction_kp_) || extraction_kp_ <= 0.0) {
      throw std::runtime_error("extraction_kp must be positive and finite");
    }
    extraction_distance_mm_ = declare_parameter<double>("extraction_distance_mm", 32.0);
    if (!std::isfinite(extraction_distance_mm_) ||
      extraction_distance_mm_ <= 0.0 || extraction_distance_mm_ > max_extraction_mm)
    {
      throw std::runtime_error("extraction_distance_mm must be in (0, 160]");
    }
    cartesian_demo_ = declare_parameter<bool>("cartesian_demo", false);
    machine_pregrasp_demo_ = declare_parameter<bool>("machine_pregrasp_demo", false);
    machine_approach_demo_ = declare_parameter<bool>("machine_approach_demo", false);
    machine_pregrasp_demo_ = machine_pregrasp_demo_ || machine_approach_demo_;
    if (machine_pregrasp_demo_ && cartesian_demo_) {
      throw std::runtime_error("Select only one iiwa motion demo");
    }
    const std::string prefix = declare_parameter<std::string>("arm_prefix", "iiwa_");
    base_frame_ = prefix + "link_0";
    cycle_mode_ = declare_parameter<bool>("cycle_mode", false);
    if (cycle_mode_ && (machine_pregrasp_demo_ || cartesian_demo_)) {
      throw std::runtime_error("Cycle mode is incompatible with the standalone demos");
    }
    KDL::Tree tree;
    const auto urdf = declare_parameter<std::string>("robot_description", "");
    //kdl_parser ricava la tree, il percorso, la catena cinematica da iiwa_link0 a tool0
    if (!kdl_parser::treeFromString(urdf, tree)) {
      throw std::runtime_error("Cannot parse the iiwa robot description");
    }
    const auto gripper = tree.getSegment(prefix + "open_gripper");
    const bool has_gripper = gripper != tree.getSegments().end();
    const auto tip = prefix + (has_gripper ? "open_gripper" : "tool0");
    if (!tree.getChain(base_frame_, tip, chain_) ||
      chain_.getNrOfJoints() != joint_count)
    {
      throw std::runtime_error("Cannot construct the seven-joint iiwa chain");
    }
    // Fold the two open fingers into the flange inertia.
    // These joints are controlled independently of the seven-joint arm.
    if (has_gripper) {
      KDL::RigidBodyInertia accessories = KDL::RigidBodyInertia::Zero();
      for (const auto suffix : {"upper_finger", "lower_finger"}) {
        const auto name = prefix + suffix;
        const auto accessory = tree.getSegment(name);
        if (accessory == tree.getSegments().end()) {
          throw std::runtime_error(std::string("Missing gripper link: ") + name);
        }
        const auto & segment = GetTreeElementSegment(accessory->second);
        accessories = accessories + segment.pose(0.0) * segment.getInertia();
      }
      auto & flange = chain_.segments.back();
      flange.setInertia(flange.getInertia() + accessories);
    }
    urdf::Model model;
    if (!model.initString(urdf)) {
      throw std::runtime_error("Cannot read iiwa joint limits");
    }
    std::size_t index = 0;
    for (const auto & segment : chain_.segments) {
      const auto & joint = segment.getJoint();
      if (joint.getType() != KDL::Joint::Fixed) {
        if (joint.getName() != prefix + "joint_a" + std::to_string(index + 1)) {
          throw std::runtime_error("KDL joint order differs from the effort controller");
        }
        names_[index] = joint.getName();
        const auto limit = model.getJoint(names_[index])->limits;
        lower_[index] = limit->lower;
        upper_[index] = limit->upper;
        velocity_limit_[index] = limit->velocity;
        if (!std::isfinite(limit->velocity) || limit->velocity <= 0.0) {
          throw std::runtime_error("Missing positive velocity limit for " + names_[index]);
        }
        ++index;
      }
    }
    tip_frame_ = tip;
    jacobian_solver_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
    payload_torque_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "payload_gravity_torque", 1);
    payload_service_ = create_service<cartridge_sim::srv::SetPayload>(
      "set_payload",
      [this](const cartridge_sim::srv::SetPayload::Request::SharedPtr request,
      cartridge_sim::srv::SetPayload::Response::SharedPtr response) {
        const auto & center = request->center.point;
        const double age = (now() - rclcpp::Time(request->center.header.stamp,
          get_clock()->get_clock_type())).seconds();
        const double joint_age = joint_stamp_ ? (now() - *joint_stamp_).seconds() : -1.0;
        const bool empty = request->state == "empty";
        const bool settled = cycle_mode_ ? transfer_requested_ && cycle_motion_settled() :
          max_joint_speed_ <= 0.03;
        const double max_age = cycle_mode_ ? 0.60 : 0.35;
        if ((!empty && request->state != "spent" && request->state != "new") ||
          !std::isfinite(request->mass) || request->mass < 0.0 || request->mass > 1.0 ||
          (empty ? request->mass != 0.0 : request->mass <= 0.0) ||
          request->center.header.frame_id != tip_frame_ ||
          !std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z) ||
          KDL::Vector(center.x, center.y, center.z).Norm() > 0.5 ||
          age < 0.0 || age > max_age || joint_age < 0.0 || joint_age > max_age ||
          !settled ||
          (!empty && (payload_state_ != "empty" || payload_mass_ > 1e-9)))
        {
          response->message = "Payload rejected: require fresh settled arm, tip-frame COM, "
            "mass in (0,1] kg and empty arm before a new load; release uses state=empty, mass=0";
          return;
        }
        if (!empty) {
          payload_center_ = KDL::Vector(center.x, center.y, center.z);
        }
        payload_state_ = request->state;
        payload_target_mass_ = request->mass;
        if (cycle_mode_) {
          ++cartesian_revision_;
          stable_since_.reset();
          transfer_reported_ = false;
          publish_cartesian_state(true);
        }
        response->success = true;
        response->message = "Gravity-only payload " + payload_state_ + ": " +
          std::to_string(payload_target_mass_) + " kg";
        RCLCPP_DEBUG(get_logger(), "%s; COM [%f, %f, %f] in %s", response->message.c_str(),
          payload_center_.x(), payload_center_.y(), payload_center_.z(), tip_frame_.c_str());
      });
    fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
    dynamics_ = std::make_unique<KDL::ChainDynParam>(chain_, KDL::Vector(0, 0, -9.81));
    command_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "effort_controller/commands", 1);
    if (cycle_mode_) {
      configure_cycle_motion();
    } else {
      configure_trial_motion(has_gripper);
    }
    state_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_state_broadcaster/joint_states", rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr state) { update(*state); });
  }

private:
  void configure_trial_motion(bool has_gripper)
  {
    if (machine_approach_demo_ && has_gripper) {
      approach_status_service_ = create_service<std_srvs::srv::Trigger>(
        "machine_approach_status",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
          response->success = plan_ready_ && reported_final_ && !extraction_requested_;
          response->message = response->success ? "Approach complete" : "Approach not ready";
        });
      extraction_service_ = create_service<std_srvs::srv::Trigger>(
        "test_extraction",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
          response->success = plan_ready_ && reported_final_ && !extraction_requested_;
          response->message = response->success ?
            "Reversing " + std::to_string(extraction_distance_mm_) + " mm along the approach path" :
            "Extraction requires a completed approach and can run once";
          if (response->success && !plan_extraction_extension()) {
            response->success = false;
            response->message = "Extension IK failed; holding at the handle";
          }
          if (response->success) {
            extraction_requested_ = true;
          }
        });
      transfer_service_ = create_service<std_srvs::srv::Trigger>(
        "test_pickup_transfer",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
          if (!extraction_reported_ || extraction_distance_mm_ != machine_approach_mm ||
            transfer_requested_)
          {
            response->message = "Transfer requires a settled 80 mm pickup and can run once";
            return;
          }
          response->success = plan_transfer();
          response->message = response->success ? "Starting 90 degree transfer arc" :
            "Transfer IK rejected; holding the pickup endpoint";
          transfer_requested_ = response->success;
        });
    }
    ready_pose_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/carrier/exchange/ready_pose", 1,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr pose) { ready_pose_ = pose; });
    place_service_ = create_service<std_srvs::srv::Trigger>(
      "plan_carrier_place",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        if (!extraction_reported_ || extraction_distance_mm_ != machine_approach_mm ||
          transfer_requested_ || !ready_pose_ || ready_pose_->header.frame_id != base_frame_)
        {
          response->message = "Place requires a settled pickup and a confirmed carrier pose";
          return;
        }
        const double age = (get_clock()->now() -
          rclcpp::Time(ready_pose_->header.stamp, get_clock()->get_clock_type())).seconds();
        if (age < 0.0 || age > 0.35) {
          response->message = "Carrier pose expired";
          return;
        }
        response->success = plan_transfer(ready_pose_.get());
        place_planned_ = response->success;
        transfer_requested_ = response->success;
        if (response->success) {
          begin_placement_motion("Transfer arc", placement_duration(18.0));
        }
        response->message = response->success ?
          "Starting measured-bay transfer to hover" :
          "Measured bay trajectory rejected; holding cartridge at pickup";
      });
    correction_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "placement_correction", 1,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr pose) { correction_ = pose; });
    correction_status_service_ = create_service<std_srvs::srv::Trigger>(
      "placement_correction_status",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        const double age = correction_ ? (now() - rclcpp::Time(correction_->header.stamp,
          get_clock()->get_clock_type())).seconds() : -1.0;
        response->success = correction_ && age >= 0.0 && age <= 0.35;
        response->message = response->success ? "Measured correction received" : "Awaiting fresh correction";
      });
    motion_status_service_ = create_service<std_srvs::srv::Trigger>(
      "placement_motion_status",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        const double age = last_placement_stamp_ ? (now() - *last_placement_stamp_).seconds() : -1.0;
        response->success = place_planned_ && transfer_reported_ && age >= 0.0 && age <= 0.35;
        response->message = motion_label_ + ": target error " +
          std::to_string(placement_error_mm_) + " mm / " +
          std::to_string(placement_rotation_error_) + " rad; joint sample age " +
          std::to_string(age) + " s; " +
          (response->success ? "measured motion stable" : "waiting for measured stability");
      });
    centering_service_ = create_service<std_srvs::srv::Trigger>(
      "center_cartridge",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        if (!place_planned_ || !transfer_reported_ || descent_started_ || !correction_) {
          response->message = "Centering requires a settled hover and a measured correction";
          return;
        }
        const auto correction = correction_;
        correction_.reset();
        const auto & p = correction->pose.position;
        const auto & q = correction->pose.orientation;
        const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
        const double angle = norm < 1e-12 ? 0.0 : 2.0 * std::atan2(q.z, q.w);
        const double yaw = std::atan2(std::sin(angle), std::cos(angle));
        const double age = (now() - rclcpp::Time(correction->header.stamp,
          get_clock()->get_clock_type())).seconds();
        if (correction->header.frame_id != base_frame_ || age < 0.0 || age > 0.35 ||
          !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
          !std::isfinite(norm) || std::abs(q.x) > 1e-6 || std::abs(q.y) > 1e-6 ||
          (norm >= 1e-12 && std::abs(norm - 1.0) > 0.001) ||
          std::hypot(p.x, p.y) > 0.015 || std::abs(p.z) > 1e-6 || std::abs(yaw) > 0.05236)
        {
          response->message = "Correction must be fresh, horizontal, within 15 mm and 3 degrees yaw";
          return;
        }
        response->success = plan_translation(KDL::Vector(p.x, p.y, 0.0), false, yaw);
        response->message = response->success ? "Starting measured hover centering" :
          "Centering IK rejected; holding hover";
        if (response->success) {
          begin_placement_motion("Hover centering", placement_duration(3.0));
        }
      });
    hold_service_ = create_service<std_srvs::srv::Trigger>(
      "hold_placement",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        if (!place_planned_ || !transfer_requested_) {
          response->message = "No active placement to hold";
          return;
        }
        stop_continuous_descent("Coordinator hold");
        response->success = true;
        response->message = "Placement halted at the measured joint pose";
      });
    disengage_service_ = create_service<std_srvs::srv::Trigger>(
      "disengage_handle",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        if (!place_planned_ || !descent_started_ || !transfer_reported_ ||
          retreat_started_ || !correction_)
        {
          response->message = "Disengagement requires a stable release pose and fresh correction";
          return;
        }
        const auto correction = correction_;
        correction_.reset();
        const auto & p = correction->pose.position;
        const double age = (now() - rclcpp::Time(correction->header.stamp,
          get_clock()->get_clock_type())).seconds();
        if (correction->header.frame_id != base_frame_ || age < 0.0 || age > 0.35 ||
          !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
          std::hypot(p.x, p.y) > 0.00801 || std::abs(p.z) > 1e-6)
        {
          response->message = "Disengagement correction must be horizontal, fresh and within 8 mm";
          return;
        }
        response->success = plan_translation(KDL::Vector(p.x, p.y, 0.0), true);
        response->message = response->success ? "Starting measured handle disengagement" :
          "Disengagement IK rejected; holding release pose";
        if (response->success) {
          begin_placement_motion("Handle disengagement", placement_duration(2.5 * placement_speed_scale_));
        }
      });
    retreat_service_ = create_service<std_srvs::srv::Trigger>(
      "retreat_cartridge",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        if (!descent_started_ || !transfer_reported_ || retreat_started_) {
          response->message = "Retreat requires a settled descent and can run once";
          return;
        }
        response->success = plan_translation(KDL::Vector(0.0, 0.0, 0.080), true);
        response->message = response->success ? "Starting 80 mm vertical retreat from measured release pose" :
          "Retreat IK rejected; holding pose";
        if (response->success) {
          retreat_started_ = true;
          begin_placement_motion("Bay retreat", placement_duration(6.0 * placement_speed_scale_));
        }
      });
    descent_service_ = create_service<std_srvs::srv::Trigger>(
      "lower_cartridge",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        if (!place_planned_ || !transfer_reported_ || retreat_started_) {
          response->message = "Descent requires a stable placement pose";
          return;
        }
        if (!ready_pose_ || ready_pose_->header.frame_id != base_frame_) {
          response->message = "Descent requires a confirmed carrier pose";
          return;
        }
        const double age = (now() - rclcpp::Time(ready_pose_->header.stamp,
          get_clock()->get_clock_type())).seconds();
        if (age < 0.0 || age > 0.35) {
          response->message = "Carrier pose expired before descent";
          return;
        }
        if (!correction_) {
          response->message = "Descent requires a measured vertical step";
          return;
        }
        const auto correction = correction_;
        correction_.reset();
        const auto & step = correction->pose.position;
        const double step_age = (now() - rclcpp::Time(correction->header.stamp,
          get_clock()->get_clock_type())).seconds();
        if (correction->header.frame_id != base_frame_ || step_age < 0.0 || step_age > 0.35 ||
          !std::isfinite(step.z) || step.z >= 0.0 || step.z < -0.00501 ||
          !std::isfinite(step.x) || !std::isfinite(step.y) ||
          std::hypot(step.x, step.y) > 1e-6)
        {
          response->message = "Descent step must be fresh, vertical and at most 5 mm";
          return;
        }
        response->success = plan_translation(KDL::Vector(0.0, 0.0, step.z));
        response->message = response->success ? "Starting guarded vertical descent" :
          "Descent IK rejected; holding above the bay";
        if (response->success) {
          descent_started_ = true;
          begin_placement_motion("Bay descent step", placement_duration(1.5));
        }
      });
    descent_velocity_subscription_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "descent_velocity", rclcpp::QoS(1),
      [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr command) {
        descent_velocity_ = command;
      });
    continuous_status_service_ = create_service<std_srvs::srv::Trigger>(
      "continuous_descent_status",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = continuous_active_;
        response->message = continuous_active_ ? "Continuous descent active" : continuous_stop_reason_;
      });
    continuous_descent_service_ = create_service<std_srvs::srv::Trigger>(
      "start_continuous_descent",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        if (!place_planned_ || !transfer_reported_ || retreat_started_ || continuous_active_ ||
          !continuous_command_valid())
        {
          response->message = "Continuous descent requires stable hover and fresh bounded feedback";
          return;
        }
        continuous_q_ = transfer_waypoints_.back();
        if (fk_->JntToCart(continuous_q_, continuous_target_) < 0) {
          response->message = "Continuous descent FK failed";
          return;
        }
        KDL::Frame measured_start;
        if (fk_->JntToCart(position_, measured_start) < 0) {
          response->message = "Continuous descent measured FK failed";
          return;
        }
        // Retain the loaded reference to avoid a step in commanded torque.
        // The guard measures ADDITIONAL tracking error, relative to this bias.
        continuous_tracking_bias_ = measured_start.p - continuous_target_.p;
        RCLCPP_INFO(get_logger(), "Continuous descent initial tracking bias %.2f mm",
          continuous_tracking_bias_.Norm() * 1000.0);
        continuous_origin_ = continuous_target_.p;
        continuous_velocity_ = KDL::Vector::Zero();
        continuous_qdot_.fill(0.0);
        continuous_stamp_ = now();
        continuous_active_ = true;
        descent_started_ = true;
        transfer_reported_ = false;
        continuous_stop_reason_.clear();
        response->success = true;
        response->message = "Continuous descent started: max 15 mm/s, lateral servo max 4 mm/s";
        RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
      });
  }

  using CycleMove = cartridge_sim::srv::MoveCartesian;
  using CartesianStatus = cartridge_sim::srv::CartesianStatus;
  using CartesianState = cartridge_sim::msg::CartesianState;
  using CartesianServoTarget = cartridge_sim::msg::CartesianServoTarget;

  bool joint_state_fresh() const
  {
    const double age = joint_stamp_ ? (now() - *joint_stamp_).seconds() : -1.0;
    const double max_age = cycle_mode_ ? 0.60 : 0.35;
    return age >= 0.0 && age <= max_age;
  }

  bool cycle_motion_settled() const
  {
    return !cycle_fault_ && !servo_active_ && joint_state_fresh() &&
           (!transfer_requested_ || transfer_reported_);
  }

  double compute_manipulability()
  {
    if (!jacobian_solver_ || jacobian_solver_->JntToJac(position_, payload_jacobian_) < 0) {
      return 0.0;
    }
    double a[3][3] = {};
    for (unsigned int r = 0; r < 3; ++r) {
      for (unsigned int c = 0; c < 3; ++c) {
        double sum = 0.0;
        for (unsigned int j = 0; j < joint_count; ++j) {
          sum += payload_jacobian_(r, j) * payload_jacobian_(c, j);
        }
        a[r][c] = sum;
      }
    }
    const double det =
      a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) -
      a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
      a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    return std::sqrt(std::max(0.0, det));
  }

  void publish_cartesian_state(bool force = false)
  {
    if (!cartesian_state_pub_) {
      return;
    }
    const bool settled = cycle_motion_settled();
    const bool fault = cycle_fault_;
    const bool servo_periodic = servo_active_ && joint_stamp_ &&
      (!last_state_pub_stamp_ || (*joint_stamp_ - *last_state_pub_stamp_).seconds() >= 0.05);
    if (!force && !servo_periodic && cartesian_state_published_ &&
      settled == last_published_settled_ && fault == last_published_fault_ &&
      servo_active_ == last_published_servo_)
    {
      return;
    }
    CartesianState msg;
    msg.revision = cartesian_revision_;
    msg.settled = settled;
    msg.fault = fault;
    msg.servo_active = servo_active_;
    msg.tracking_error_mm = servo_active_ ? servo_error_mm_ : placement_error_mm_;
    msg.manipulability = compute_manipulability();
    if (joint_stamp_) {
      msg.stamp = *joint_stamp_;
      last_state_pub_stamp_ = *joint_stamp_;
    }
    cartesian_state_pub_->publish(msg);
    cartesian_state_published_ = true;
    last_published_settled_ = settled;
    last_published_fault_ = fault;
    last_published_servo_ = servo_active_;
  }

  void stop_cartesian_servo()
  {
    if (!servo_active_) {
      return;
    }
    servo_active_ = false;
    servo_qdot_.fill(0.0);
    transfer_waypoints_.fill(servo_q_);
    transfer_requested_ = true;
    transfer_reported_ = false;
    motion_duration_ = 0.05;
    motion_smooth_ = false;
    motion_label_ = "Servo hold";
    stable_since_.reset();
    if (joint_stamp_) {
      transfer_start_ = *joint_stamp_;
    } else {
      transfer_start_.reset();
    }
    ++cartesian_revision_;
    publish_cartesian_state(true);
  }

  void on_servo_target(const CartesianServoTarget::ConstSharedPtr msg)
  {
    if (cycle_fault_ || !joint_stamp_) {
      return;
    }
    if (!msg->active) {
      servo_msg_.reset();
      stop_cartesian_servo();
      return;
    }
    if (!servo_active_ && transfer_requested_ && !transfer_reported_) {
      return;
    }
    const auto & p = msg->tcp.position;
    const auto & q = msg->tcp.orientation;
    const double qn = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (msg->header.frame_id != base_frame_ ||
      !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(qn) || std::abs(qn - 1.0) > 0.002)
    {
      return;
    }
    servo_msg_ = msg;
    if (!servo_active_) {
      servo_q_ = transfer_requested_ ? transfer_waypoints_.back() : position_;
      KDL::Frame flange;
      if (fk_->JntToCart(servo_q_, flange) < 0) {
        return;
      }
      servo_tcp_ = flange * KDL::Frame(KDL::Vector(0.0, 0.0, 0.080));
      servo_qdot_.fill(0.0);
      servo_stamp_ = *joint_stamp_;
      servo_active_ = true;
      place_planned_ = msg->carrying;
      transfer_reported_ = false;
      ++cartesian_revision_;
      publish_cartesian_state(true);
    }
  }

  void update_cartesian_servo(const rclcpp::Time & stamp)
  {
    if (!servo_active_ || !servo_msg_) {
      return;
    }
    const double dt = (stamp - servo_stamp_).seconds();
    if (dt < 0.004) {
      return;
    }
    const double step_dt = std::min(dt, 0.04);
    const double msg_age = (stamp - rclcpp::Time(servo_msg_->header.stamp, RCL_ROS_TIME)).seconds();
    if (msg_age > 0.60 || msg_age < -0.15) {
      servo_qdot_.fill(0.0);
      servo_stamp_ = stamp;
      return;
    }
    const double lead = std::clamp(msg_age, 0.0, 0.12);
    const auto & p = servo_msg_->tcp.position;
    const auto & q = servo_msg_->tcp.orientation;
    const auto & v = servo_msg_->velocity.linear;
    KDL::Vector goal_p(
      p.x + (std::isfinite(v.x) ? v.x * lead : 0.0),
      p.y + (std::isfinite(v.y) ? v.y * lead : 0.0),
      p.z + (std::isfinite(v.z) ? v.z * lead : 0.0));
    goal_p.z(std::clamp(goal_p.z(), 0.025, 0.47));
    const double dz_shoulder = goal_p.z() - 0.126;
    const double max_reach_r = std::min(0.795, std::sqrt(std::max(0.25, 0.812 * 0.812 - dz_shoulder * dz_shoulder)));
    const double goal_r = std::hypot(goal_p.x(), goal_p.y());
    if (goal_r > max_reach_r) {
      goal_p.x(goal_p.x() * (max_reach_r / goal_r));
      goal_p.y(goal_p.y() * (max_reach_r / goal_r));
    } else if (goal_r > 1e-6 && goal_r < 0.46) {
      goal_p.x(goal_p.x() * (0.46 / goal_r));
      goal_p.y(goal_p.y() * (0.46 / goal_r));
    }
    const KDL::Rotation goal_M = KDL::Rotation::Quaternion(q.x, q.y, q.z, q.w);

    // Smooth velocity-bounded Cartesian step from current servo_tcp_ to goal.
    const KDL::Vector dp = goal_p - servo_tcp_.p;
    const double max_lin = (rapid_cycle_ ? 0.85 : 0.45) * step_dt;
    KDL::Vector next_p = dp.Norm() > max_lin ? servo_tcp_.p + dp * (max_lin / dp.Norm()) : goal_p;
    const double next_dz = next_p.z() - 0.126;
    const double next_max_r = std::min(0.795, std::sqrt(std::max(0.25, 0.812 * 0.812 - next_dz * next_dz)));
    const double next_r = std::hypot(next_p.x(), next_p.y());
    if (next_r > next_max_r) {
      next_p.x(next_p.x() * (next_max_r / next_r));
      next_p.y(next_p.y() * (next_max_r / next_r));
    } else if (next_r > 1e-6 && next_r < 0.46) {
      next_p.x(next_p.x() * (0.46 / next_r));
      next_p.y(next_p.y() * (0.46 / next_r));
    }
    const KDL::Vector drot = KDL::diff(servo_tcp_.M, goal_M);
    const double rot_angle = drot.Norm();
    const double max_ang = (rapid_cycle_ ? 1.8 : 0.9) * step_dt;
    const KDL::Rotation next_M = rot_angle > max_ang ?
      KDL::Rotation::Rot2(drot / rot_angle, max_ang) * servo_tcp_.M : goal_M;

    const KDL::Vector tcp_offset(0.0, 0.0, 0.080);
    const KDL::Frame flange_target(next_M, next_p - next_M * tcp_offset);
    KDL::JntArray sol(joint_count);
    KDL::ChainIkSolverPos_LMA ik(chain_);
    KDL::Frame fk_sol;
    bool ok = ik.CartToJnt(servo_q_, flange_target, sol) >= 0 && fk_->JntToCart(sol, fk_sol) >= 0;
    if (ok) {
      const auto res = KDL::diff(fk_sol, flange_target);
      ok = res.vel.Norm() <= 0.002 && res.rot.Norm() <= 0.02;
    }
    double scale = 1.0;
    for (std::size_t j = 0; ok && j < joint_count; ++j) {
      if (!std::isfinite(sol(j)) || sol(j) < lower_[j] || sol(j) > upper_[j]) {
        ok = false;
        break;
      }
      const double dq = std::abs(sol(j) - servo_q_(j));
      const double max_dq = 0.92 * velocity_limit_[j] * step_dt;
      if (dq > max_dq && dq > 1e-9) {
        scale = std::min(scale, max_dq / dq);
      }
    }
    if (ok) {
      for (std::size_t j = 0; j < joint_count; ++j) {
        const double dq = scale * (sol(j) - servo_q_(j));
        servo_q_(j) += dq;
        servo_qdot_[j] = 0.5 * servo_qdot_[j] + 0.5 * (dq / step_dt);
      }
      KDL::Frame updated_flange;
      if (fk_->JntToCart(servo_q_, updated_flange) >= 0) {
        servo_tcp_ = updated_flange * KDL::Frame(tcp_offset);
      }
    } else {
      servo_qdot_.fill(0.0);
    }
    place_planned_ = servo_msg_->carrying;
    KDL::Frame meas_flange;
    if (fk_->JntToCart(position_, meas_flange) >= 0) {
      const KDL::Vector meas_tcp = meas_flange * tcp_offset;
      servo_error_mm_ = 1000.0 * (meas_tcp - goal_p).Norm();
    }
    servo_stamp_ = stamp;
  }

  void configure_cycle_motion()
  {
    cartesian_state_pub_ = create_publisher<CartesianState>(
      "cartesian_state", rclcpp::QoS(1).transient_local().reliable());
    servo_sub_ = create_subscription<CartesianServoTarget>(
      "cartesian_servo_target", rclcpp::QoS(1),
      [this](CartesianServoTarget::ConstSharedPtr msg) { on_servo_target(msg); });
    move_service_ = create_service<CycleMove>("move_cartesian",
      [this](const CycleMove::Request::SharedPtr request, CycleMove::Response::SharedPtr response) {
        if (cycle_fault_) {
          response->message = "Cartesian fault latched";
          return;
        }
        if (servo_active_) {
          response->retryable = true;
          response->message = "Cartesian servo mode is active";
          return;
        }
        if (!cycle_motion_settled()) {
          response->retryable = true;
          response->message = joint_state_fresh() ?
            "Previous Cartesian move is settling" : "Waiting for fresh joint feedback";
          return;
        }
        if (!std::isfinite(request->duration) || request->duration < 0.20 || request->duration > 40.0) {
          response->message = "Invalid Cartesian reference duration";
          return;
        }
        if (request->mode == CycleMove::Request::LINEAR || request->mode == CycleMove::Request::ARC ||
          request->mode == CycleMove::Request::DESCEND)
        {
          const double age = (now() - rclcpp::Time(request->tcp.header.stamp,
            get_clock()->get_clock_type())).seconds();
          if (age < 0.0 || age > 0.75) {
            response->retryable = true;
            response->message = "Cartesian target timestamp expired";
            return;
          }
        }
        double minimum_duration = rapid_cycle_ ? 0.25 : 0.30;
        response->accepted = plan_cycle_motion(*request, response->message, minimum_duration);
        if (!response->accepted) {
          return;
        }
        ++cartesian_revision_;
        response->revision = cartesian_revision_;
        transfer_requested_ = true;
        // Loaded motion is checked against the measured object and support by
        // the station. Settling with static error under weight is allowed.
        place_planned_ = request->carrying;
        const bool smooth = request->mode == CycleMove::Request::DESCEND ||
          (request->mode == CycleMove::Request::ARC && request->carrying) ||
          (rapid_cycle_ && request->carrying);
        const double joint_limited_duration = placement_duration(request->duration,
          smooth ? smooth_peak_rate : 1.5);
        begin_placement_motion(response->message,
          std::max(minimum_duration, joint_limited_duration), smooth);
        publish_cartesian_state(true);
      });
    cycle_status_service_ = create_service<CartesianStatus>("cartesian_status",
      [this](const CartesianStatus::Request::SharedPtr,
      CartesianStatus::Response::SharedPtr response) {
        response->settled = cycle_motion_settled();
        if (response->settled) {
          response->stamp = *joint_stamp_;
        }
      });
    halt_service_ = create_service<std_srvs::srv::Trigger>("halt_cartesian",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        cycle_fault_ = true;
        servo_active_ = false;
        servo_msg_.reset();
        servo_qdot_.fill(0.0);
        ++cartesian_revision_;
        if (joint_stamp_) {
          transfer_waypoints_.fill(position_);
          transfer_requested_ = true;
          begin_placement_motion("Fault hold at measured joints", 0.30);
        }
        publish_cartesian_state(true);
        response->success = true;
        response->message = "Cartesian motion stopped. Restart the trial to clear the fault.";
      });
  }

  bool plan_cycle_motion(
    const CycleMove::Request & request, std::string & detail, double & minimum_duration)
  {
    auto planned = transfer_waypoints_;
    planned[0] = !transfer_requested_ || request.measured_start ? position_ :
      transfer_waypoints_.back();
    if (request.mode == CycleMove::Request::HOME || request.mode == CycleMove::Request::READY) {
      if (request.carrying) {
        detail = "Home transitions require an empty gripper";
        return false;
      }
      const bool lift_first = request.mode == CycleMove::Request::READY &&
        (std::abs(planned[0](1)) > 0.30 || std::abs(planned[0](3)) > 0.30);
      for (std::size_t k = 1; k <= transfer_steps; ++k) {
        planned[k].resize(joint_count);
        const double u = double(k) / transfer_steps;
        for (std::size_t j = 0; j < joint_count; ++j) {
          const double goal = request.mode == CycleMove::Request::HOME ? 0.0 : machine_pregrasp_joints[j];
          if (lift_first) {
            if (u <= 0.4) {
              const double t = u / 0.4;
              planned[k](j) = planned[0](j) * (1.0 - t);
            } else {
              const double t = (u - 0.4) / 0.6;
              planned[k](j) = t * goal;
            }
          } else {
            planned[k](j) = planned[0](j) + u * (goal - planned[0](j));
          }
        }
      }
      transfer_waypoints_ = std::move(planned);
      detail = request.mode == CycleMove::Request::HOME ? "Home" : "Overhead travel posture";
      return true;
    }

    const bool arc = request.mode == CycleMove::Request::ARC;
    const bool descent = request.mode == CycleMove::Request::DESCEND;
    if (request.mode != CycleMove::Request::LINEAR && !arc && !descent) {
      detail = "Unknown Cartesian path type";
      return false;
    }
    const auto & p = request.tcp.pose.position;
    const auto & q = request.tcp.pose.orientation;
    const double quaternion_norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (request.tcp.header.frame_id != base_frame_ || !std::isfinite(p.x) ||
      !std::isfinite(p.y) || !std::isfinite(p.z) || !std::isfinite(quaternion_norm) ||
      std::abs(quaternion_norm - 1.0) > 0.001 ||
      std::hypot(p.x, p.y) > 0.87 || p.z < 0.018 || p.z > 0.49)
    {
      detail = "TCP target outside the calibrated workstation envelope";
      return false;
    }
    const KDL::Vector offset(0., 0., 0.080);
    KDL::Frame start;
    if (fk_->JntToCart(planned[0], start) < 0) {
      detail = "Cannot compute the starting TCP";
      return false;
    }
    start.p = start * offset;
    const KDL::Frame goal(KDL::Rotation::Quaternion(q.x, q.y, q.z, q.w),
      KDL::Vector(p.x, p.y, p.z));
    const auto rot = KDL::diff(start.M, goal.M);
    const double angle = rot.Norm();
    const double start_theta = std::atan2(start.p.y(), start.p.x());
    const double sweep = std::remainder(std::atan2(p.y, p.x) - start_theta, 2.0 * std::acos(-1.0));
    const double start_radius = std::hypot(start.p.x(), start.p.y());
    const double end_radius = std::hypot(p.x, p.y);
    if (arc &&
      (std::min(start.p.z(), p.z) < 0.37 || std::min(start_radius, end_radius) < 0.48))
    {
      detail = "Travel arc requires raised endpoints outside the pedestal";
      return false;
    }
    if (descent) {
      const auto delta = goal.p - start.p;
      if (!request.carrying || request.measured_start || delta.z() >= 0.0 ||
        std::hypot(delta.x(), delta.y()) > 0.002 || angle > 0.020)
      {
        detail = "Smooth descent requires a vertical drop from the loaded reference";
        return false;
      }
      const double drop = -delta.z();
      minimum_duration = std::max({minimum_duration, smooth_peak_rate * drop / (rapid_cycle_ ? 0.70 : 0.075),
        std::sqrt(smooth_peak_acceleration * drop / (rapid_cycle_ ? 2.00 : 0.09))});
    } else if (arc && request.carrying) {
      // Bound dP/du and d2P/du2 for the radial interpolation and angular sweep.
      // The quintic profile leaves zero acceleration at lift-off and arrival.
      const double radius = std::max(start_radius, end_radius);
      const double radial = end_radius - start_radius;
      const double path_rate = std::hypot(std::hypot(radial, radius * sweep), goal.p.z() - start.p.z());
      const double curvature = std::hypot(radius * sweep * sweep, 2.0 * radial * sweep);
      minimum_duration = std::max({minimum_duration, smooth_peak_rate * path_rate / (rapid_cycle_ ? 1.25 : 0.26),
        smooth_peak_rate * angle / (rapid_cycle_ ? 2.10 : 0.42),
        std::sqrt(smooth_peak_acceleration * angle / (rapid_cycle_ ? 2.60 : 0.40)),
        std::sqrt((smooth_peak_acceleration * path_rate +
        smooth_peak_rate * smooth_peak_rate * curvature) / (rapid_cycle_ ? 2.40 : 0.20))});
    }

    KDL::ChainIkSolverPos_LMA ik(chain_);
    for (std::size_t k = 1; k <= transfer_steps; ++k) {
      const double u = double(k) / transfer_steps;
      const auto orientation = angle > 1e-8 ?
        KDL::Rotation::Rot2(rot / angle, angle * u) * start.M : start.M;
      auto tcp = start.p + (goal.p - start.p) * u;
      if (arc) {
        const double radius = start_radius + (end_radius - start_radius) * u;
        tcp.x(radius * std::cos(start_theta + sweep * u));
        tcp.y(radius * std::sin(start_theta + sweep * u));
      }
      const KDL::Frame flange(orientation, tcp - orientation * offset);
      KDL::Frame actual;
      auto & solution = planned[k];
      solution.resize(joint_count);
      const auto & previous = planned[k-1];
      if (ik.CartToJnt(previous, flange, solution) < 0 || fk_->JntToCart(solution, actual) < 0) {
        detail = "Cycle IK failed at sample " + std::to_string(k);
        return false;
      }
      const auto error = KDL::diff(actual, flange);
      if (error.vel.Norm() > 0.0007 || error.rot.Norm() > 0.008) {
        detail = "Cycle IK residual out of bounds";
        return false;
      }
      const double max_step = rapid_cycle_ ? 0.06 : 0.04;
      for (std::size_t j = 0; j < joint_count; ++j) {
        const double value = solution(j);
        if (!std::isfinite(value) || value < lower_[j] || value > upper_[j] ||
          std::abs(value - previous(j)) > max_step)
        {
          detail = "Cycle joint limit or discontinuity at sample " + std::to_string(k) +
            " on " + names_[j];
          return false;
        }
      }
    }
    transfer_waypoints_ = std::move(planned);
    if (arc) {
      detail = "Cartesian travel arc";
    } else {
      detail = descent ? "Smooth Cartesian descent" : "Cartesian line";
    }
    return true;
  }

  bool continuous_command_valid() const
  {
    if (!descent_velocity_ || !ready_pose_ || !joint_stamp_) { return false; }
    const auto fresh = [this](const auto & stamp) {
        const double age = (now() - rclcpp::Time(stamp, get_clock()->get_clock_type())).seconds();
        return age >= 0.0 && age <= 0.25;
      };
    const auto & v = descent_velocity_->twist;
    const double joint_age = (now() - *joint_stamp_).seconds();
    return descent_velocity_->header.frame_id == base_frame_ &&
      ready_pose_->header.frame_id == base_frame_ &&
      fresh(descent_velocity_->header.stamp) && fresh(ready_pose_->header.stamp) &&
      joint_age >= 0.0 && joint_age <= 0.25 &&
      std::isfinite(v.linear.x) && std::isfinite(v.linear.y) && std::isfinite(v.linear.z) &&
      std::hypot(v.linear.x, v.linear.y) <= 0.00401 &&
      v.linear.z >= -0.01501 && v.linear.z <= 0.0 &&
      v.angular.x == 0.0 && v.angular.y == 0.0 && v.angular.z == 0.0;
  }

  void stop_continuous_descent(const std::string & reason)
  {
    continuous_active_ = false;
    continuous_stop_reason_ = reason;
    continuous_velocity_ = KDL::Vector::Zero();
    continuous_qdot_.fill(0.0);
    for (auto & waypoint : transfer_waypoints_) { waypoint = position_; }
    correction_.reset();
    begin_placement_motion("Guarded placement hold", 0.5);
  }

  void update_continuous_descent(const rclcpp::Time & stamp)
  {
    if (!continuous_active_) { return; }
    const double dt = (stamp - continuous_stamp_).seconds();
    if (!continuous_command_valid() || dt < 0.0 || dt > 0.2) {
      stop_continuous_descent("Continuous descent stopped: stale feedback or clock discontinuity");
      RCLCPP_ERROR(get_logger(), "%s", continuous_stop_reason_.c_str());
      return;
    }
    if (dt < 0.02) { return; }  // IK at at most 50 Hz; effort feedback retains its own rate.
    const auto & command = descent_velocity_->twist.linear;
    KDL::Vector velocity(command.x, command.y, command.z);
    for (unsigned int axis = 0; axis < 3; ++axis) {
      const double acceleration = axis == 2 ? 0.04 : 0.01;
      velocity[axis] = continuous_velocity_[axis] + std::clamp(
        velocity[axis] - continuous_velocity_[axis], -acceleration * dt, acceleration * dt);
    }
    auto target = continuous_target_;
    target.p = target.p + velocity * dt;
    const auto travel = target.p - continuous_origin_;
    KDL::Frame measured;
    if (travel.z() < -0.080 || std::hypot(travel.x(), travel.y()) > 0.015 ||
      fk_->JntToCart(position_, measured) < 0 ||
      (measured.p - continuous_target_.p - continuous_tracking_bias_).Norm() > 0.008)
    {
      stop_continuous_descent("Continuous descent stopped: travel or tracking bound exceeded");
      return;
    }
    KDL::JntArray solution(joint_count);
    KDL::ChainIkSolverPos_LMA ik(chain_);
    KDL::Frame actual;
    bool valid = ik.CartToJnt(continuous_q_, target, solution) >= 0 &&
      fk_->JntToCart(solution, actual) >= 0;
    if (valid) {
      const auto residual = KDL::diff(actual, target);
      valid = residual.vel.Norm() <= 0.0001 && residual.rot.Norm() <= 0.001;
    }
    for (std::size_t i = 0; valid && i < joint_count; ++i) {
      valid = std::isfinite(solution(i)) && solution(i) >= lower_[i] && solution(i) <= upper_[i] &&
        std::abs(solution(i) - continuous_q_(i)) <= 0.8 * velocity_limit_[i] * dt;
    }
    if (!valid) {
      stop_continuous_descent("Continuous descent stopped: IK or joint velocity/position limit");
      return;
    }
    for (std::size_t i = 0; i < joint_count; ++i) {
      continuous_qdot_[i] = (solution(i) - continuous_q_(i)) / dt;
    }
    continuous_q_ = solution;
    continuous_target_ = target;
    continuous_velocity_ = velocity;
    continuous_stamp_ = stamp;
  }

  KDL::Vector segment_delta() const
  {
    return machine_approach_demo_ ? KDL::Vector(0.0, 0.0, -machine_approach_mm / 1000.0) : KDL::Vector(0.0, 0.0, -0.03);
  }

  void plan_segment()
  {
    plan_attempted_ = true;
    KDL::ChainIkSolverPos_LMA ik(chain_);
    if (fk_->JntToCart(position_, segment_start_) < 0) {
      RCLCPP_ERROR(get_logger(), "Cannot compute Cartesian start pose");
      return;
    }
    if (machine_approach_demo_) {
      const auto tcp = segment_start_ * KDL::Frame(KDL::Vector(0.0, 0.0, 0.08));
      const KDL::Frame expected(KDL::Rotation::RotX(std::acos(-1.0)), {0.0, 0.73, 0.42});
      const auto error = KDL::diff(tcp, expected);
      if (error.vel.Norm() > 0.005 || error.rot.Norm() > 0.02) {
        RCLCPP_ERROR(
          get_logger(),
          "Machine approach skipped: TCP [%.4f, %.4f, %.4f] m, error %.2f mm / %.4f rad",
          tcp.p[0], tcp.p[1], tcp.p[2], error.vel.Norm() * 1000.0, error.rot.Norm());
        return;
      }
    }
    waypoints_[0] = position_;
    for (std::size_t k = 1; k <= segment_steps; ++k) {
      KDL::Frame target = segment_start_;
      target.p = target.p + segment_delta() * (static_cast<double>(k) / segment_steps);
      waypoints_[k].resize(joint_count);
      if (ik.CartToJnt(waypoints_[k - 1], target, waypoints_[k]) < 0) {
        RCLCPP_ERROR(get_logger(), "Cartesian IK failed at waypoint %zu; holding previous target", k);
        return;
      }
      for (std::size_t i = 0; i < joint_count; ++i) {
        const double q = waypoints_[k](i);
        if (!std::isfinite(q) || q < lower_[i] || q > upper_[i] ||
          std::abs(q - waypoints_[k - 1](i)) > 0.04)
        {
          RCLCPP_ERROR(
            get_logger(), "Invalid IK step at waypoint %zu: %s %.4f -> %.4f rad; holding previous target",
            k, names_[i].c_str(), waypoints_[k - 1](i), q);
          return;
        }
      }
    }
    plan_ready_ = true;
    RCLCPP_INFO(
      get_logger(), "Cartesian segment: %s in iiwa_link_0, fixed orientation",
      machine_approach_demo_ ? "80 mm down toward top handle" : "30 mm down");
  }

  bool plan_extraction_extension()
  {
    const double extra_mm = std::max(0.0, extraction_distance_mm_ - machine_approach_mm);
    const double extra_steps = segment_steps * extra_mm / machine_approach_mm;
    const auto count = static_cast<std::size_t>(std::ceil(extra_steps));
    if (count == 0) {
      return true;
    }

    KDL::ChainIkSolverPos_LMA ik(chain_);
    const KDL::JntArray * previous = &waypoints_[0];
    for (std::size_t k = 1; k <= count; ++k) {
      auto & solution = extension_[k - 1];
      solution.resize(joint_count);
      KDL::Frame target = segment_start_;
      target.p = target.p - segment_delta() * (static_cast<double>(k) / segment_steps);
      if (ik.CartToJnt(*previous, target, solution) < 0) {
        return false;
      }
      KDL::Frame actual;
      if (fk_->JntToCart(solution, actual) < 0) {
        return false;
      }
      const auto error = KDL::diff(actual, target);
      if (error.vel.Norm() > 0.001 || error.rot.Norm() > 0.01) {
        return false;
      }
      for (std::size_t j = 0; j < joint_count; ++j) {
        const double q = solution(j);
        if (!std::isfinite(q) || q < lower_[j] || q > upper_[j] ||
          std::abs(q - (*previous)(j)) > 0.04)
        {
          RCLCPP_ERROR(get_logger(), "Extraction extension rejected at waypoint %zu for %s",
            k, names_[j].c_str());
          return false;
        }
      }
      previous = &solution;
    }
    RCLCPP_INFO(get_logger(), "Extraction extension IK validated: %zu waypoints", count);
    return true;
  }

  const KDL::JntArray & waypoint(int index) const
  {
    return index < 0 ? extension_[-index - 1] : waypoints_[index];
  }

  bool plan_transfer(const geometry_msgs::msg::PoseStamped * bay = nullptr)
  {
    KDL::ChainIkSolverPos_LMA ik(chain_);
    transfer_waypoints_[0] = waypoints_[0];
    KDL::Frame flange_start;
    if (fk_->JntToCart(transfer_waypoints_[0], flange_start) < 0) {
      return false;
    }
    const KDL::Vector tcp_offset(0.0, 0.0, 0.080);
    const auto tcp_start = flange_start * tcp_offset;
    const double half_turn = 0.5 * std::acos(-1.0);
    double sweep = half_turn;
    double yaw = half_turn;
    KDL::Vector place_tcp;
    if (bay) {
      const auto & p = bay->pose.position;
      const auto & q = bay->pose.orientation;
      const double norm = std::hypot(q.z, q.w);
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(norm) || norm < 0.99 || norm > 1.01 ||
        !std::isfinite(q.x) || !std::isfinite(q.y) || std::hypot(q.x, q.y) > 0.01 ||
        p.x >= 0.0)
      {
        return false;
      }
      sweep = std::atan2(-p.x, p.y);
      const double pi = 2.0 * half_turn;
      const double bay_yaw = 2.0 * std::atan2(q.z, q.w);
      yaw = std::remainder(bay_yaw + pi, 2.0 * pi);
      // The rectangular cartridge also fits reversed. Use the branch that
      // passed the transfer arc, accounting for the offset of the handle.
      place_tcp = KDL::Vector(p.x, p.y, p.z + 0.090) +
        KDL::Rotation::RotZ(yaw) * KDL::Vector(0.0, -0.006658, 0.180);
      RCLCPP_INFO(get_logger(), "Measured bay [%.3f, %.3f, %.3f] m; sweep %.1f deg, yaw %.1f deg",
        p.x, p.y, p.z, sweep * 180.0 / pi, yaw * 180.0 / pi);
    }
    const auto arc_end = KDL::Rotation::RotZ(sweep) * tcp_start;
    const KDL::Vector above_bay(place_tcp.x(), place_tcp.y(), tcp_start.z());
    for (std::size_t k = 1; k <= transfer_steps; ++k) {
      const double u = static_cast<double>(k) / transfer_steps;
      const double arc = bay ? std::min(2.0 * u, 1.0) : u;
      const auto orientation = KDL::Rotation::RotZ(yaw * arc) * flange_start.M;
      auto tcp = KDL::Rotation::RotZ(sweep * arc) * tcp_start;
      if (bay && u > 0.75) {
        tcp = above_bay + (place_tcp - above_bay) * (4.0 * u - 3.0);
      } else if (bay && u > 0.5) {
        tcp = arc_end + (above_bay - arc_end) * (4.0 * u - 2.0);
      }
      const KDL::Frame target(orientation, tcp - orientation * tcp_offset);
      auto & solution = transfer_waypoints_[k];
      solution.resize(joint_count);
      const auto & previous = transfer_waypoints_[k - 1];
      KDL::Frame actual;
      if (ik.CartToJnt(previous, target, solution) < 0 || fk_->JntToCart(solution, actual) < 0) {
        RCLCPP_ERROR(get_logger(), "Transfer IK/FK failed at sample %zu", k);
        return false;
      }
      const auto error = KDL::diff(actual, target);
      if (error.vel.Norm() > 0.001 || error.rot.Norm() > 0.01) {
        return false;
      }
      for (std::size_t j = 0; j < joint_count; ++j) {
        if (!std::isfinite(solution(j)) || solution(j) < lower_[j] || solution(j) > upper_[j] ||
          std::abs(solution(j) - previous(j)) > 0.04)
        {
          RCLCPP_ERROR(get_logger(), "Transfer rejected at sample %zu for %s", k, names_[j].c_str());
          return false;
        }
      }
    }
    return true;
  }

  double placement_duration(double nominal, double peak_rate = 1.5) const
  {
    double duration = nominal / (placement_speed_scale_ * motion_speed_scale_);
    for (std::size_t k = 1; k <= transfer_steps; ++k) {
      for (std::size_t j = 0; j < joint_count; ++j) {
        const double increment = std::abs(transfer_waypoints_[k](j) - transfer_waypoints_[k - 1](j));
        duration = std::max(duration, peak_rate * transfer_steps * increment / velocity_limit_[j]);
      }
    }
    return duration;
  }

  void begin_placement_motion(const std::string & label, double duration, bool smooth = false)
  {
    KDL::Frame measured;
    if (fk_->JntToCart(position_, measured) >= 0) {
      motion_start_tcp_ = measured * KDL::Frame(KDL::Vector(0.0, 0.0, 0.080));
    } else {
      motion_start_tcp_.reset();
    }
    motion_label_ = label;
    motion_duration_ = duration;
    motion_smooth_ = smooth;
    transfer_reported_ = false;
    transfer_start_.reset();
    stable_since_.reset();
    RCLCPP_DEBUG(get_logger(), "%s reference duration %.2f simulated seconds", label.c_str(), duration);
  }

  bool plan_translation(const KDL::Vector & delta, bool measured_start = false, double yaw = 0.0)
  {
    auto planned = transfer_waypoints_;
    // Loaded placement retains its reference so geometric corrections can
    // compensate static effort bias. After release, retreat starts at the
    // actual configuration to avoid pulling toward the old grasp reference.
    planned[0] = measured_start ? position_ : transfer_waypoints_.back();
    KDL::Frame start;
    if (fk_->JntToCart(planned[0], start) < 0) {
      return false;
    }
    KDL::ChainIkSolverPos_LMA ik(chain_);
    for (std::size_t k = 1; k <= transfer_steps; ++k) {
      auto target = start;
      const double fraction = static_cast<double>(k) / transfer_steps;
      target.p = start.p + delta * fraction;
      if (std::abs(yaw) > 1e-12) {
        target.M = KDL::Rotation::RotZ(yaw * fraction) * start.M;
        const KDL::Vector tcp_offset(0.0, 0.0, 0.080);
        target.p = target.p + start.M * tcp_offset - target.M * tcp_offset;
      }
      auto & solution = planned[k];
      const auto & previous = planned[k - 1];
      KDL::Frame actual;
      if (ik.CartToJnt(previous, target, solution) < 0 || fk_->JntToCart(solution, actual) < 0) {
        return false;
      }
      const auto error = KDL::diff(actual, target);
      if (error.vel.Norm() > 0.001 || error.rot.Norm() > 0.01) {
        return false;
      }
      for (std::size_t j = 0; j < joint_count; ++j) {
        const double q = solution(j);
        if (!std::isfinite(q) || q < lower_[j] || q > upper_[j] ||
          std::abs(q - previous(j)) > 0.04)
        {
          return false;
        }
      }
    }
    transfer_waypoints_ = std::move(planned);
    return true;
  }

  void update(const sensor_msgs::msg::JointState & state)
  {
    std::array<double, joint_count> velocity{};
    for (std::size_t i = 0; i < joint_count; ++i) {
      const auto joint = std::find(state.name.begin(), state.name.end(), names_[i]);
      const auto j = static_cast<std::size_t>(joint - state.name.begin());
      if (joint == state.name.end() || j >= state.position.size() ||
        j >= state.velocity.size() || !std::isfinite(state.position[j]) ||
        !std::isfinite(state.velocity[j]))
      {
        return;
      }
      position_(i) = state.position[j];
      velocity[i] = state.velocity[j];
    }

    const rclcpp::Time stamp(state.header.stamp, RCL_ROS_TIME);
    const bool clock_reset = joint_stamp_ && stamp < *joint_stamp_;
    const double payload_dt = joint_stamp_ && !clock_reset ?
      std::clamp((stamp - *joint_stamp_).seconds(), 0.0, 0.05) : 0.0;
    joint_stamp_ = stamp;
    max_joint_speed_ = 0.0;
    for (const double value : velocity) {
      max_joint_speed_ = std::max(max_joint_speed_, std::abs(value));
    }
    if (clock_reset) {
      continuous_active_ = false;
      continuous_stop_reason_ = "Simulation clock reset";
      servo_active_ = false;
      servo_msg_.reset();
      servo_qdot_.fill(0.0);
      payload_mass_ = payload_target_mass_ = 0.0;
      payload_state_ = "empty";
      cycle_fault_ = cycle_mode_;
    }
    // Fast ramp in cycle mode so 0.14 kg settles within ~0.02 sim s.
    const double payload_rate = cycle_mode_ ? 12.0 : 2.0;
    payload_mass_ += std::clamp(payload_target_mass_ - payload_mass_,
      -payload_rate * payload_dt, payload_rate * payload_dt);
    if (!start_ || stamp < *start_ || clock_reset) {
      start_ = stamp;
      initial_ = position_;
      plan_attempted_ = false;
      plan_ready_ = false;
      reported_final_ = false;
      extraction_requested_ = false;
      extraction_start_.reset();
      extraction_reported_ = false;
      transfer_requested_ = false;
      place_planned_ = false;
      descent_started_ = false;
      retreat_started_ = false;
      correction_.reset();
      stable_since_.reset();

      last_placement_stamp_.reset();
      motion_duration_ = 18.0;
      motion_smooth_ = false;
      motion_label_ = "Transfer arc";
      transfer_reported_ = false;
      transfer_start_.reset();
      peak_tracking_error_ = 0.0;
      peak_lateral_error_ = 0.0;
      peak_orientation_error_ = 0.0;
      tracking_samples_ = 0;
      if (cycle_mode_) {
        RCLCPP_INFO(
          get_logger(), "Captured initial pose (cycle mode): A1=%.3f A2=%.3f A4=%.3f A6=%.3f rad",
          initial_(0), initial_(1), initial_(3), initial_(5));
      } else if (machine_pregrasp_demo_) {
        RCLCPP_INFO(get_logger(), "Moving to machine pregrasp over 12 simulated seconds");
      } else {
        RCLCPP_INFO(
          get_logger(), "Captured initial pose; bending %s over four simulated seconds",
          cartesian_demo_ ? "A2 and A4" : "A2");
      }
    }
    const int gravity_status = dynamics_->JntToGravity(position_, gravity_);
    if (gravity_status < 0) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "KDL gravity calculation failed (%d)", gravity_status);
      return;
    }

    const int mass_status = dynamics_->JntToMass(position_, inertia_);
    if (mass_status < 0) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "KDL inertia calculation failed (%d)", mass_status);
      return;
    }

    const double elapsed = (stamp - *start_).seconds();
    const double planning_time = machine_approach_demo_ ? 15.0 : segment_begin;
    if ((cartesian_demo_ || machine_approach_demo_) &&
      !plan_attempted_ && elapsed >= planning_time)
    {
      plan_segment();
      segment_stamp_ = stamp;
    }
    const double ramp_duration = (machine_pregrasp_demo_ ? 12.0 : 4.0) / motion_speed_scale_;
    const double segment_duration = 5.0 / motion_speed_scale_;
    const double progress = std::clamp(elapsed / ramp_duration, 0.0, 1.0);
    const double blend = progress * progress * (3.0 - 2.0 * progress);
    const double blend_rate = 6.0 * progress * (1.0 - progress) / ramp_duration;
    const double segment_elapsed = plan_ready_ ? (stamp - segment_stamp_).seconds() : 0.0;
    const double u = std::clamp(segment_elapsed / segment_duration, 0.0, 1.0);
    double index = segment_steps * u * u * (3.0 - 2.0 * u);
    double index_rate = segment_steps * 6.0 * u * (1.0 - u) / segment_duration;
    if (extraction_requested_) {
      if (!extraction_start_) {
        extraction_start_ = stamp;
        RCLCPP_INFO(get_logger(), "Extraction gains: Kp %.2f, Kd %.2f",
          extraction_kp_, 2.0 * std::sqrt(extraction_kp_));
      }
      const double duration = 5.0 * std::max(1.0, extraction_distance_mm_ / machine_approach_mm) / motion_speed_scale_;
      const double t = (stamp - *extraction_start_).seconds();
      const double v = std::clamp(t / duration, 0.0, 1.0);
      const double reverse_steps = segment_steps * extraction_distance_mm_ / machine_approach_mm;
      index = segment_steps - reverse_steps * v * v * (3.0 - 2.0 * v);
      index_rate = -reverse_steps * 6.0 * v * (1.0 - v) / duration;
      if (t >= duration + 2.0 && !extraction_reported_) {
        KDL::Frame actual;
        if (fk_->JntToCart(position_, actual) >= 0) {
          RCLCPP_INFO(
            get_logger(), "Extraction arm result: flange Z %.2f mm from approach start (expected %.2f mm)",
            (actual.p[2] - segment_start_.p[2]) * 1000.0,
            extraction_distance_mm_ - machine_approach_mm);
          extraction_reported_ = true;
        }
      }
    }
    const int k = std::min(static_cast<int>(std::floor(index)), static_cast<int>(segment_steps) - 1);
    const double fraction = index - k;
    update_continuous_descent(stamp);
    update_cartesian_servo(stamp);
    double transfer_index = 0.0;
    double transfer_rate = 0.0;
    double transfer_accel = 0.0;
    if (transfer_requested_ && !servo_active_) {
      if (!transfer_start_) {
        transfer_start_ = stamp;
      }
      const double duration = std::max(1e-3, motion_duration_);
      const double elapsed_transfer = (stamp - *transfer_start_).seconds();
      const double progress = std::clamp(elapsed_transfer / duration, 0.0, 1.0);
      const double remaining = 1.0 - progress;
      const bool moving = elapsed_transfer < duration;
      if (motion_smooth_) {
        transfer_index = transfer_steps * progress * progress * progress *
          (10.0 + progress * (-15.0 + 6.0 * progress));
        transfer_rate = moving ?
          transfer_steps * 30.0 * progress * progress * remaining * remaining / duration : 0.0;
        transfer_accel = moving ?
          transfer_steps * 60.0 * progress * remaining * (1.0 - 2.0 * progress) /
          (duration * duration) : 0.0;
      } else {
        transfer_index = transfer_steps * progress * progress * (3.0 - 2.0 * progress);
        transfer_rate = moving ? transfer_steps * 6.0 * progress * remaining / duration : 0.0;
        transfer_accel = moving ?
          transfer_steps * 6.0 * (1.0 - 2.0 * progress) / (duration * duration) : 0.0;
      }
      KDL::Frame actual;
      KDL::Frame target;
      if (fk_->JntToCart(position_, actual) >= 0 &&
        fk_->JntToCart(transfer_waypoints_.back(), target) >= 0)
      {
        const auto error = KDL::diff(actual, target);
        placement_error_mm_ = 1000.0 * error.vel.Norm();
        placement_rotation_error_ = error.rot.Norm();
        const double dt = last_placement_stamp_ ? (stamp - *last_placement_stamp_).seconds() : 0.0;
        const bool fresh_sequence = dt > 0.0 && dt < 0.2;
        const auto tcp = actual * KDL::Vector(0.0, 0.0, 0.080);
        // During loaded placement the coordinator checks the measured object
        // pose and support. Contact with the bed prevents crossing the floor.
        const bool endpoint_ok = place_planned_ ||
          (rapid_cycle_ ? (placement_error_mm_ <= 18.0 && placement_rotation_error_ <= 0.05) :
          (placement_error_mm_ <= 15.0 && placement_rotation_error_ <= 0.03));
        const bool withdrawn = !retreat_started_ || (motion_start_tcp_ &&
          tcp.z() - motion_start_tcp_->p.z() >= 0.070 &&
          std::hypot(tcp.x() - motion_start_tcp_->p.x(), tcp.y() - motion_start_tcp_->p.y()) <= 0.010 &&
          KDL::diff(motion_start_tcp_->M, actual.M).Norm() <= 0.03);
        const bool payload_settled = !cycle_mode_ ||
          std::abs(payload_target_mass_ - payload_mass_) <= 1e-9;
        if (!continuous_active_ && elapsed_transfer >= duration && endpoint_ok && withdrawn &&
          fresh_sequence && payload_settled)
        {
          // Use a sustained pose window. Differentiating successive FK
          // samples amplified Gazebo joint jitter at small sampling periods.
          if (!stable_since_ || (!rapid_cycle_ && ((tcp - stability_tcp_).Norm() > 0.0005 ||
            KDL::diff(stability_rotation_, actual.M).Norm() > 0.003))) {
            stable_since_ = stamp;
            stability_tcp_ = tcp;
            stability_rotation_ = actual.M;
            transfer_reported_ = false;
          }
          if ((stamp - *stable_since_).seconds() >= (rapid_cycle_ ? 0.06 : 0.5) && !transfer_reported_) {
            RCLCPP_DEBUG(get_logger(),
              "%s stable; TCP [%.3f, %.3f, %.3f] m; target residual %.2f mm / %.4f rad",
              motion_label_.c_str(), tcp.x(), tcp.y(), tcp.z(),
              placement_error_mm_, placement_rotation_error_);
            transfer_reported_ = true;
            if (retreat_started_ && motion_start_tcp_) {
              RCLCPP_INFO(get_logger(), "Measured vertical withdrawal %.1f mm, lateral drift %.1f mm",
                1000.0 * (tcp.z() - motion_start_tcp_->p.z()),
                1000.0 * std::hypot(tcp.x() - motion_start_tcp_->p.x(), tcp.y() - motion_start_tcp_->p.y()));
            }
          }
        } else {
          stable_since_.reset();
          transfer_reported_ = false;
        }

        last_placement_stamp_ = stamp;
      }
    }
    const auto transfer_k = std::min(static_cast<std::size_t>(transfer_index), transfer_steps - 1);
    const bool handling_load = extraction_requested_ || (cycle_mode_ && place_planned_);
    const double active_kp = cycle_mode_ ?
      (handling_load ? cycle_load_kp_ : cycle_kp_) :
      (handling_load ? extraction_kp_ : kp);
    const double active_kd = cycle_mode_ ?
      2.0 * std::sqrt(active_kp) :
      (handling_load ? 2.0 * std::sqrt(active_kp) : kd);
    std::array<double, joint_count> acceleration{};
    for (std::size_t i = 0; i < joint_count; ++i) {
      double offset = !cycle_mode_ && i == 1 ? 0.15 : 0.0;
      if (cartesian_demo_ && i == 3) {
        offset = 0.45;
      }
      if (machine_pregrasp_demo_) {
        offset = machine_pregrasp_joints[i] - initial_(i);
      }
      double desired = initial_(i) + offset * blend;
      double desired_velocity = offset * blend_rate;
      double desired_acceleration = 0.0;
      if (plan_ready_) {
        const double increment = waypoint(k + 1)(i) - waypoint(k)(i);
        desired = waypoint(k)(i) + fraction * increment;
        desired_velocity = index_rate * increment;
      }
      if (transfer_requested_) {
        const double start = transfer_waypoints_[transfer_k](i);
        const double increment = transfer_waypoints_[transfer_k + 1](i) - start;
        desired = start + (transfer_index - transfer_k) * increment;
        desired_velocity = transfer_rate * increment;
        if (cycle_mode_) {
          desired_acceleration = transfer_accel * increment;
        }
      }
      if (continuous_active_) {
        desired = continuous_q_(i);
        desired_velocity = continuous_qdot_[i];
        desired_acceleration = 0.0;
      }
      if (servo_active_) {
        desired = servo_q_(i);
        desired_velocity = servo_qdot_[i];
        desired_acceleration = 0.0;
      }
      const double error = desired - position_(i);
      const double velocity_error = desired_velocity - velocity[i];
      acceleration[i] = desired_acceleration + active_kp * error + active_kd * velocity_error;
    }

    payload_gravity_.data.setZero();
    if (payload_mass_ > 0.0) {
      KDL::Frame tip_pose;
      if (fk_->JntToCart(position_, tip_pose) < 0 ||
        jacobian_solver_->JntToJac(position_, payload_jacobian_) < 0)
      {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Payload kinematics failed");
        return;
      }
      cartridge_sim::payload_gravity(payload_jacobian_, tip_pose.M, payload_center_,
        payload_mass_, payload_gravity_);
    }
    std_msgs::msg::Float64MultiArray payload_message;
    payload_message.data.resize(joint_count);
    std_msgs::msg::Float64MultiArray torque;
    torque.data.resize(joint_count);
    const auto & active_limit = cycle_mode_ ? cycle_limit : limit;
    for (std::size_t i = 0; i < joint_count; ++i) {
      double reference = gravity_(i) + payload_gravity_(i);
      payload_message.data[i] = payload_gravity_(i);
      for (std::size_t j = 0; j < joint_count; ++j) {
        reference += inertia_(i, j) * acceleration[j];
      }
      torque.data[i] = std::clamp(reference, -active_limit[i], active_limit[i]);
      if (reference != torque.data[i]) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Effort saturation on A%zu: requested %.3f, commanded %.3f Nm", i + 1,
          reference, torque.data[i]);
      }
    }
    command_->publish(torque);
    payload_torque_pub_->publish(payload_message);
    if (cycle_mode_) {
      publish_cartesian_state();
    }

    if (machine_pregrasp_demo_ && !machine_approach_demo_ && !reported_final_ && elapsed >= ramp_duration + 3.0) {
      KDL::Frame flange;
      if (fk_->JntToCart(position_, flange) >= 0) {
        const auto tcp = flange * KDL::Frame(KDL::Vector(0.0, 0.0, 0.08));
        const KDL::Frame goal(KDL::Rotation::RotX(std::acos(-1.0)), {0.0, 0.73, 0.42});
        const auto error = KDL::diff(tcp, goal);
        RCLCPP_INFO(
          get_logger(), "Machine pregrasp TCP: [%.3f, %.3f, %.3f] m; error %.2f mm / %.4f rad",
          tcp.p[0], tcp.p[1], tcp.p[2], error.vel.Norm() * 1000.0, error.rot.Norm());
        reported_final_ = true;
      }
    }

    if (plan_ready_ && segment_elapsed <= segment_duration) {
      KDL::Frame actual;
      if (fk_->JntToCart(position_, actual) >= 0) {
        KDL::Frame desired = segment_start_;
        desired.p = desired.p + segment_delta() * (index / segment_steps);
        const auto error = KDL::diff(actual, desired);
        peak_tracking_error_ = std::max(peak_tracking_error_, error.vel.Norm());
        peak_lateral_error_ = std::max(
          peak_lateral_error_, std::hypot(error.vel[0], error.vel[1]));
        peak_orientation_error_ = std::max(peak_orientation_error_, error.rot.Norm());
        ++tracking_samples_;
      }
    }

    if (plan_ready_ && !reported_final_ && segment_elapsed >= segment_duration + 3.0) {
      KDL::Frame actual;
      if (fk_->JntToCart(position_, actual) >= 0) {
        KDL::Frame goal = segment_start_;
        goal.p = goal.p + segment_delta();
        const auto error = KDL::diff(actual, goal);
        const auto displacement = actual.p - segment_start_.p;
        RCLCPP_INFO(
          get_logger(),
          "Cartesian result: displacement [%.2f, %.2f, %.2f] mm, error %.2f mm / %.4f rad",
          displacement[0] * 1000.0, displacement[1] * 1000.0, displacement[2] * 1000.0,
          error.vel.Norm() * 1000.0, error.rot.Norm());
        RCLCPP_INFO(
          get_logger(),
          "Cartesian tracking: %zu samples, peak %.2f mm, lateral %.2f mm, orientation %.4f rad",
          tracking_samples_, peak_tracking_error_ * 1000.0,
          peak_lateral_error_ * 1000.0, peak_orientation_error_);
        if (machine_approach_demo_) {
          const auto tcp = actual * KDL::Frame(KDL::Vector(0.0, 0.0, 0.08));
          RCLCPP_INFO(
            get_logger(), "Machine approach TCP: [%.3f, %.3f, %.3f] m; handle distance %.2f mm",
            tcp.p[0], tcp.p[1], tcp.p[2],
            (tcp.p - KDL::Vector(0.0, 0.73, 0.34)).Norm() * 1000.0);
        }
        reported_final_ = true;
      }
    }
  }

  static constexpr std::size_t joint_count = 7;
  static constexpr double kp = 9.0;
  static constexpr double kd = 6.0;
  static constexpr std::array<double, joint_count> limit{50, 90, 50, 45, 20, 12, 8};
  static constexpr std::array<double, joint_count> cycle_limit{180, 180, 120, 110, 60, 30, 25};
  static constexpr std::size_t segment_steps = 30;
  static constexpr double segment_begin = 9.0;
  static constexpr double segment_duration = 5.0;
  // In-limit IK solution for the nominal machine pregrasp, ordered A1-A7.
  static constexpr std::array<double, joint_count> machine_pregrasp_joints{
    -1.36464, -0.976268, -0.762561, 0.572605, 0.616872, -1.71714, 1.38891};
  bool cycle_mode_{false};
  bool cycle_fault_{false};
  double cycle_kp_{64.0};
  double cycle_load_kp_{81.0};
  uint64_t cartesian_revision_{0};
  bool cartesian_state_published_{false};
  bool last_published_settled_{false};
  bool last_published_fault_{false};
  bool last_published_servo_{false};
  std::optional<rclcpp::Time> last_state_pub_stamp_;
  rclcpp::Publisher<CartesianState>::SharedPtr cartesian_state_pub_;
  rclcpp::Subscription<CartesianServoTarget>::SharedPtr servo_sub_;
  CartesianServoTarget::ConstSharedPtr servo_msg_;
  bool servo_active_{false};
  KDL::JntArray servo_q_{joint_count};
  std::array<double, joint_count> servo_qdot_{};
  KDL::Frame servo_tcp_;
  rclcpp::Time servo_stamp_{0, 0, RCL_ROS_TIME};
  double servo_error_mm_{0.0};
  std::string base_frame_{"iiwa_link_0"};
  rclcpp::Service<cartridge_sim::srv::MoveCartesian>::SharedPtr move_service_;
  rclcpp::Service<CartesianStatus>::SharedPtr cycle_status_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr halt_service_;
  bool machine_approach_demo_{false};
  bool machine_pregrasp_demo_{false};
  bool cartesian_demo_{false};
  bool plan_attempted_{false};
  bool plan_ready_{false};
  bool reported_final_{false};
  static constexpr double machine_approach_mm = 80.0;
  static constexpr double max_extraction_mm = 160.0;
  double extraction_distance_mm_{32.0};
  bool rapid_cycle_{false};
  double extraction_kp_{18.0};
  bool extraction_requested_{false};
  static constexpr std::size_t transfer_steps = 240;
  static constexpr double smooth_peak_rate = 1.875;
  static constexpr double smooth_peak_acceleration = 5.774;
  std::array<KDL::JntArray, transfer_steps + 1> transfer_waypoints_;
  bool transfer_requested_{false};
  bool place_planned_{false};
  bool descent_started_{false};
  bool retreat_started_{false};
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr disengage_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr correction_status_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr hold_service_;
  double placement_error_mm_{0.0};
  double placement_rotation_error_{0.0};
  std::optional<KDL::Frame> motion_start_tcp_;
  KDL::Vector stability_tcp_;
  KDL::Rotation stability_rotation_;
  std::optional<rclcpp::Time> last_placement_stamp_;
  std::optional<rclcpp::Time> stable_since_;
  double motion_duration_{18.0};
  bool motion_smooth_{false};
  double motion_speed_scale_{1.0};
  double placement_speed_scale_{1.0};
  std::string motion_label_{"Transfer arc"};
  geometry_msgs::msg::PoseStamped::ConstSharedPtr correction_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr correction_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr centering_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr retreat_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr motion_status_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr descent_service_;
  bool transfer_reported_{false};
  std::optional<rclcpp::Time> transfer_start_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr transfer_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr place_service_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr ready_pose_subscription_;
  geometry_msgs::msg::PoseStamped::ConstSharedPtr ready_pose_;
  bool extraction_reported_{false};
  std::optional<rclcpp::Time> extraction_start_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr approach_status_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr extraction_service_;
  rclcpp::Time segment_stamp_{0, 0, RCL_ROS_TIME};
  KDL::Frame segment_start_;
  double peak_tracking_error_{0.0};
  double peak_lateral_error_{0.0};
  double peak_orientation_error_{0.0};
  std::size_t tracking_samples_{0};
  std::array<KDL::JntArray, segment_steps + 1> waypoints_;
  std::array<KDL::JntArray, segment_steps> extension_;
  std::array<double, joint_count> lower_{};
  std::array<double, joint_count> upper_{};
  std::array<double, joint_count> velocity_limit_{};
  std::array<std::string, joint_count> names_;
  bool continuous_active_{false};
  std::string continuous_stop_reason_{"Continuous descent not started"};
  rclcpp::Time continuous_stamp_{0, 0, RCL_ROS_TIME};
  KDL::Frame continuous_target_;
  KDL::Vector continuous_tracking_bias_;
  KDL::Vector continuous_origin_;
  KDL::Vector continuous_velocity_;
  KDL::JntArray continuous_q_{joint_count};
  std::array<double, joint_count> continuous_qdot_{};
  geometry_msgs::msg::TwistStamped::ConstSharedPtr descent_velocity_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr descent_velocity_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr continuous_descent_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr continuous_status_service_;
  KDL::JntArray position_{joint_count};
  KDL::JntArray initial_{joint_count};
  KDL::JntArray gravity_{joint_count};
  KDL::JntArray payload_gravity_{joint_count};
  KDL::Jacobian payload_jacobian_{joint_count};
  KDL::Vector payload_center_{0.0, 0.0, 0.0};
  double payload_mass_{0.0};
  double payload_target_mass_{0.0};
  double max_joint_speed_{0.0};
  std::string payload_state_{"empty"};
  std::string tip_frame_;
  std::optional<rclcpp::Time> joint_stamp_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jacobian_solver_;
  rclcpp::Service<cartridge_sim::srv::SetPayload>::SharedPtr payload_service_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr payload_torque_pub_;
  KDL::JntSpaceInertiaMatrix inertia_{joint_count};
  // ChainDynParam retains a reference to this chain.
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
  std::unique_ptr<KDL::ChainDynParam> dynamics_;
  std::optional<rclcpp::Time> start_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr command_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<IiwaEffortHold>());
  rclcpp::shutdown();
  return 0;
}
