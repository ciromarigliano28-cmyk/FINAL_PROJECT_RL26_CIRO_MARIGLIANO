#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include <kdl/chaindynparam.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <urdf/model.h>
#include <kdl_parser/kdl_parser.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>

class IiwaEffortHold : public rclcpp::Node
{
public:
  IiwaEffortHold() : Node("iiwa_effort_hold")
  {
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
    KDL::Tree tree;
    const auto urdf = declare_parameter<std::string>("robot_description", "");
    //kdl_parser ricava la tree, il percorso, la catena cinematica da iiwa_link0 a tool0
    if (!kdl_parser::treeFromString(urdf, tree)) {
      throw std::runtime_error("Cannot parse the iiwa robot description");
    }
    const auto gripper = tree.getSegment("iiwa_open_gripper");
    const bool has_gripper = gripper != tree.getSegments().end();
    const auto tip = has_gripper ? "iiwa_open_gripper" : "iiwa_tool0";
    if (!tree.getChain("iiwa_link_0", tip, chain_) ||
      chain_.getNrOfJoints() != joint_count)
    {
      throw std::runtime_error("Cannot construct the seven-joint iiwa chain");
    }
    // Fold the two fingers at their open positions into the flange inertia.
    // The finger joints are controlled independently of the seven-joint arm.
    if (has_gripper) {
      KDL::RigidBodyInertia fingers = KDL::RigidBodyInertia::Zero();
      for (const auto name : {"iiwa_upper_finger", "iiwa_lower_finger"}) {
        const auto finger = tree.getSegment(name);
        if (finger == tree.getSegments().end()) {
          throw std::runtime_error("Missing gripper finger in the robot description");
        }
        const auto & segment = GetTreeElementSegment(finger->second);
        fingers = fingers + segment.pose(0.0) * segment.getInertia();
      }
      auto & flange = chain_.segments.back();
      flange.setInertia(flange.getInertia() + fingers);
    }
    urdf::Model model;
    if (!model.initString(urdf)) {
      throw std::runtime_error("Cannot read iiwa joint limits");
    }
    std::size_t index = 0;
    for (const auto & segment : chain_.segments) {
      const auto & joint = segment.getJoint();
      if (joint.getType() != KDL::Joint::Fixed) {
        if (joint.getName() != "iiwa_joint_a" + std::to_string(index + 1)) {
          throw std::runtime_error("KDL joint order differs from the effort controller");
        }
        names_[index] = joint.getName();
        const auto limit = model.getJoint(names_[index])->limits;
        lower_[index] = limit->lower;
        upper_[index] = limit->upper;
        ++index;
      }
    }
    fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
    dynamics_ = std::make_unique<KDL::ChainDynParam>(chain_, KDL::Vector(0, 0, -9.81));
    command_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "effort_controller/commands", 1);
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
    }
    state_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_state_broadcaster/joint_states", rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr state) { update(*state); });
  }

private:
  KDL::Vector segment_delta() const
  {
    return machine_approach_demo_ ? KDL::Vector(0.0, machine_approach_mm / 1000.0, 0.0) : KDL::Vector(0.0, 0.0, -0.03);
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
      const KDL::Frame expected(KDL::Rotation::RotX(-std::acos(0.0)), {0.0, 0.715, 0.235});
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
      machine_approach_demo_ ? "80 mm toward machine (+Y)" : "30 mm down");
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
    if (!start_ || stamp < *start_) {
      start_ = stamp;
      initial_ = position_;
      plan_attempted_ = false;
      plan_ready_ = false;
      reported_final_ = false;
      extraction_requested_ = false;
      extraction_start_.reset();
      extraction_reported_ = false;
      peak_tracking_error_ = 0.0;
      peak_lateral_error_ = 0.0;
      peak_orientation_error_ = 0.0;
      tracking_samples_ = 0;
      if (machine_pregrasp_demo_) {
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
    const double ramp_duration = machine_pregrasp_demo_ ? 12.0 : 4.0;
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
      const double duration = 5.0 * std::max(1.0, extraction_distance_mm_ / machine_approach_mm);
      const double t = (stamp - *extraction_start_).seconds();
      const double v = std::clamp(t / duration, 0.0, 1.0);
      const double reverse_steps = segment_steps * extraction_distance_mm_ / machine_approach_mm;
      index = segment_steps - reverse_steps * v * v * (3.0 - 2.0 * v);
      index_rate = -reverse_steps * 6.0 * v * (1.0 - v) / duration;
      if (t >= duration + 2.0 && !extraction_reported_) {
        KDL::Frame actual;
        if (fk_->JntToCart(position_, actual) >= 0) {
          RCLCPP_INFO(
            get_logger(), "Extraction arm result: flange Y %.2f mm from approach start (expected %.2f mm)",
            (actual.p[1] - segment_start_.p[1]) * 1000.0,
            machine_approach_mm - extraction_distance_mm_);
          extraction_reported_ = true;
        }
      }
    }
    const int k = std::min(static_cast<int>(std::floor(index)), static_cast<int>(segment_steps) - 1);
    const double fraction = index - k;
    const double active_kp = extraction_requested_ ? extraction_kp_ : kp;
    const double active_kd = extraction_requested_ ? 2.0 * std::sqrt(active_kp) : kd;
    std::array<double, joint_count> acceleration{};
    for (std::size_t i = 0; i < joint_count; ++i) {
      double offset = i == 1 ? 0.15 : 0.0;
      if (cartesian_demo_ && i == 3) {
        offset = 0.45;
      }
      if (machine_pregrasp_demo_) {
        offset = machine_pregrasp_joints[i] - initial_(i);
      }
      double desired = initial_(i) + offset * blend;
      double desired_velocity = offset * blend_rate;
      if (plan_ready_) {
        const double increment = waypoint(k + 1)(i) - waypoint(k)(i);
        desired = waypoint(k)(i) + fraction * increment;
        desired_velocity = index_rate * increment;
      }
      const double error = desired - position_(i);
      const double velocity_error = desired_velocity - velocity[i];
      acceleration[i] = active_kp * error + active_kd * velocity_error; //PD in azione
    }

    std_msgs::msg::Float64MultiArray torque;
    torque.data.resize(joint_count);
    for (std::size_t i = 0; i < joint_count; ++i) {
      double reference = gravity_(i);
      for (std::size_t j = 0; j < joint_count; ++j) {
        reference += inertia_(i, j) * acceleration[j];
        //moltiplicato per la matrice di inerzia e ottenuto la reference, il torque.
      }
      torque.data[i] = std::clamp(reference, -limit[i], limit[i]); //clamping per saturazione
    }
    command_->publish(torque);

    if (machine_pregrasp_demo_ && !machine_approach_demo_ && !reported_final_ && elapsed >= ramp_duration + 3.0) {
      KDL::Frame flange;
      if (fk_->JntToCart(position_, flange) >= 0) {
        const auto tcp = flange * KDL::Frame(KDL::Vector(0.0, 0.0, 0.08));
        const KDL::Frame goal(KDL::Rotation::RotX(-std::acos(0.0)), {0.0, 0.715, 0.235});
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
          peak_lateral_error_, std::hypot(error.vel[0], error.vel[machine_approach_demo_ ? 2 : 1]));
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
            (tcp.p - KDL::Vector(0.0, 0.795, 0.235)).Norm() * 1000.0);
        }
        reported_final_ = true;
      }
    }
  }

  static constexpr std::size_t joint_count = 7;
  static constexpr double kp = 9.0;
  static constexpr double kd = 6.0;
  static constexpr std::array<double, joint_count> limit{50, 90, 50, 45, 20, 12, 8};
  static constexpr std::size_t segment_steps = 30;
  static constexpr double segment_begin = 9.0;
  static constexpr double segment_duration = 5.0;
  // In-limit IK solution for the nominal machine pregrasp, ordered A1-A7.
  static constexpr std::array<double, joint_count> machine_pregrasp_joints{
    -0.647441, -1.84864, 1.67661, -1.84198, 0.31373, -0.937288, -0.030226};
  bool machine_approach_demo_{false};
  bool machine_pregrasp_demo_{false};
  bool cartesian_demo_{false};
  bool plan_attempted_{false};
  bool plan_ready_{false};
  bool reported_final_{false};
  static constexpr double machine_approach_mm = 80.0;
  static constexpr double max_extraction_mm = 160.0;
  double extraction_distance_mm_{32.0};
  double extraction_kp_{18.0};
  bool extraction_requested_{false};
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
  std::array<std::string, joint_count> names_;
  KDL::JntArray position_{joint_count};
  KDL::JntArray initial_{joint_count};
  KDL::JntArray gravity_{joint_count};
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
