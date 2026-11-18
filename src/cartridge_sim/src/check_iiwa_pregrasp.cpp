#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>
#include <string>

#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf/model.h>

int check_pickup_path(const urdf::Model & model, const KDL::Chain & chain)
{
  KDL::ChainIkSolverPos_LMA ik(chain);
  KDL::ChainFkSolverPos_recursive fk(chain);
  KDL::JntArray previous(7), solution(7);
  previous.data << -1.36464, -0.976268, -0.762561, 0.572605, 0.616872, -1.71714, 1.38891;
  KDL::Frame pregrasp;
  if (fk.JntToCart(previous, pregrasp) < 0) {
    return 1;
  }

  constexpr int samples = 32;
  double margin = 10.0;
  for (int k = 1; k <= samples; ++k) {
    auto target = pregrasp;
    target.p[2] -= 0.080 * k / samples;
    KDL::Frame actual;
    if (ik.CartToJnt(previous, target, solution) < 0 || fk.JntToCart(solution, actual) < 0) {
      std::cerr << "Top approach IK failed at sample " << k << '\n';
      return 1;
    }
    const auto error = KDL::diff(actual, target);
    if (error.vel.Norm() > 0.001 || error.rot.Norm() > 0.01) {
      return 1;
    }
    for (unsigned i = 0; i < 7; ++i) {
      const auto joint = model.getJoint("iiwa_joint_a" + std::to_string(i + 1));
      if (!joint || !joint->limits || !std::isfinite(solution(i))) {
        return 1;
      }
      margin = std::min({margin, solution(i) - joint->limits->lower,
        joint->limits->upper - solution(i)});
      if (margin <= 0.0 || std::abs(solution(i) - previous(i)) > 0.04) {
        std::cerr << "Top approach rejected at sample " << k << ", A" << i + 1 << '\n';
        return 1;
      }
    }
    previous = solution;
  }
  std::cout << "Top approach and reverse lift: " << samples
            << " samples each, minimum joint margin " << margin << " rad\n";
  return 0;
}

int check_nominal_transfer(const urdf::Model & model, const KDL::Chain & chain, double bay_x, double bay_y, double bay_yaw_deg)
{
  KDL::ChainIkSolverPos_LMA ik(chain);
  KDL::ChainFkSolverPos_recursive fk(chain);
  KDL::JntArray previous(7), solution(7);
  previous.data << -1.36464, -0.976268, -0.762561, 0.572605, 0.616872, -1.71714, 1.38891;
  const double pi = std::acos(-1.0);
  const auto down = KDL::Rotation::RotX(pi);
  const KDL::Vector tcp_offset(0.0, 0.0, 0.080);
  const auto check = [&](const char * segment, const auto & pose) {
      double margin = 10.0;
      constexpr int samples = 240;
      for (int sample = 1; sample <= samples; ++sample) {
        const KDL::Frame tcp = pose(static_cast<double>(sample) / samples);
        const KDL::Frame target(tcp.M, tcp.p - tcp.M * tcp_offset);
        KDL::Frame actual;
        if (ik.CartToJnt(previous, target, solution) < 0 || fk.JntToCart(solution, actual) < 0) {
          std::cerr << segment << ": IK/FK failed at sample " << sample << '\n';
          return false;
        }
        const auto error = KDL::diff(actual, target);
        if (error.vel.Norm() > 0.001 || error.rot.Norm() > 0.01) {
          return false;
        }
        for (unsigned joint = 0; joint < 7; ++joint) {
          const auto limits = model.getJoint("iiwa_joint_a" + std::to_string(joint + 1))->limits;
          const double q = solution(joint);
          margin = std::min({margin, q - limits->lower, limits->upper - q});
          if (!std::isfinite(q) || margin < 0.0 || std::abs(q - previous(joint)) > 0.04) {
            std::cerr << segment << ": A" << joint + 1 << " rejected at sample "
                      << sample << '/' << samples << ", margin " << margin << " rad\n";
            return false;
          }
        }
        previous = solution;
      }
      std::cout << segment << ": minimum joint margin " << margin << " rad\n";
      return true;
    };

  const double yaw = std::remainder(bay_yaw_deg * pi / 180.0 + pi, 2.0 * pi);
  const double sweep = std::atan2(-bay_x, bay_y);
  const auto yaw_rotation = KDL::Rotation::RotZ(yaw);
  const KDL::Vector high_bay = KDL::Vector(bay_x, bay_y, 0.42) +
    yaw_rotation * KDL::Vector(0.0, -0.006658, 0.0);
  const auto place = yaw_rotation * down;
  const auto arc_end = KDL::Vector(-0.73 * std::sin(sweep), 0.73 * std::cos(sweep), 0.42);
  const bool valid =
    check("Arc away from the machine", [&](double u) {
      const double angle = u * sweep;
      return KDL::Frame(KDL::Rotation::RotZ(u * yaw) * down,
        {-0.73 * std::sin(angle), 0.73 * std::cos(angle), 0.42});
    }) &&
    check("Move above return bay", [&](double u) {
      return KDL::Frame(place, arc_end + (high_bay - arc_end) * u);
    }) &&
    check("Lower into return bay", [&](double u) {
      return KDL::Frame(place, high_bay - KDL::Vector(0.0, 0.0, 0.322 * u));
    });
  return valid ? 0 : 1;
}

int main(int argc, char ** argv)
{
  KDL::Tree tree;
  KDL::Chain chain;
  urdf::Model model;
  if (argc < 2 || argc > 6 || !model.initFile(argv[1]) ||
    !kdl_parser::treeFromUrdfModel(model, tree) ||
    !tree.getChain("iiwa_link_0", "iiwa_tool0", chain) || chain.getNrOfJoints() != 7)
  {
    std::cerr << "Usage: check_iiwa_pregrasp <expanded workshop iiwa URDF> [tcp_offset_m] [target_y_offset_m] | <expanded URDF> [--pickup-path | --nominal-transfer [bay_x_m [bay_y_m [bay_yaw_deg]]]]\n";
    return 2;
  }

  double tcp_offset = 0.0;
  double target_y_offset = 0.0;
  try {
    if (argc == 3 && std::string(argv[2]) == "--pickup-path") {
      return check_pickup_path(model, chain);
    }
    if (argc >= 3 && std::string(argv[2]) == "--nominal-transfer") {
      const double bay_x = argc >= 4 ? std::stod(argv[3]) : -0.96;
      const double bay_y = argc >= 5 ? std::stod(argv[4]) : 0.24;
      const double bay_yaw = argc == 6 ? std::stod(argv[5]) : -90.0;
      if (!std::isfinite(bay_x) || !std::isfinite(bay_y) || !std::isfinite(bay_yaw) ||
        bay_x >= 0.0)
      {
        throw std::invalid_argument("Return bay needs finite coordinates and negative X");
      }
      return check_nominal_transfer(model, chain, bay_x, bay_y, bay_yaw);
    }
    if (argc > 4) {
      throw std::invalid_argument("Unexpected pregrasp argument");
    }
    if (argc >= 3) {
      tcp_offset = std::stod(argv[2]);
    }
    if (argc == 4) {
      target_y_offset = std::stod(argv[3]);
    }
    if (!std::isfinite(tcp_offset) || tcp_offset < 0.0 || !std::isfinite(target_y_offset)) {
      throw std::invalid_argument("Invalid TCP or target offset");
    }
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 2;
  }

  // Point the flange's +Z axis downward to reach the top handle.
  const double pi = 2.0 * std::acos(0.0);
  const auto approach = KDL::Rotation::RotX(pi);
  KDL::ChainIkSolverPos_LMA ik(chain);
  KDL::ChainFkSolverPos_recursive fk(chain);
  std::mt19937 generator(42);
  std::uniform_real_distribution<double> angle(-1.8, 1.8);
  for (int roll_degrees = 0; roll_degrees < 1; roll_degrees += 15) {
    const auto rotation = approach * KDL::Rotation::RotZ(roll_degrees * pi / 180.0);
    const KDL::Frame tcp_goal(rotation, {0.0, 0.73 + target_y_offset, 0.42});
    const KDL::Frame flange_to_tcp(KDL::Vector(0.0, 0.0, tcp_offset));
    const KDL::Frame target = tcp_goal * flange_to_tcp.Inverse();
    for (int attempt = 0; attempt < 80; ++attempt) {
      KDL::JntArray seed(7), solution(7);
      for (unsigned i = 0; i < 7; ++i) {
        seed(i) = angle(generator);
      }
      if (ik.CartToJnt(seed, target, solution) < 0) {
        continue;
      }
      bool within_limits = true;
      // KDL may return an equivalent angle outside the principal revolution.
      for (unsigned i = 0; i < 7; ++i) {
        solution(i) = std::remainder(solution(i), 2.0 * pi);
        const auto joint = model.getJoint("iiwa_joint_a" + std::to_string(i + 1));
        if (!joint || !joint->limits || !std::isfinite(solution(i)) ||
          solution(i) < joint->limits->lower || solution(i) > joint->limits->upper)
        {
          within_limits = false;
          break;
        }
      }
      KDL::Frame actual;
      if (!within_limits || fk.JntToCart(solution, actual) < 0) {
        continue;
      }
      const auto error = KDL::diff(actual * flange_to_tcp, tcp_goal);
      if (error.vel.Norm() > 0.001 || error.rot.Norm() > 0.01) {
        continue;
      }
      std::cout << "Pregrasp IK: tool roll " << roll_degrees << " deg, position error " << 1000.0 * error.vel.Norm()
                << " mm, orientation error " << error.rot.Norm() << " rad\n";
      std::cout << "Joint solution A1-A7 [rad]: " << solution.data.transpose() << '\n';
      return 0;
    }
  }
  std::cerr << "No in-limit pregrasp solution found across the tested rolls and seeds\n";
  return 1;
}
