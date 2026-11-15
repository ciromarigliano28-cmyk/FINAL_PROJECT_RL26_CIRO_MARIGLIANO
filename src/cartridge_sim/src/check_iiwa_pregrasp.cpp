#include <cmath>
#include <iostream>
#include <random>
#include <string>

#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf/model.h>

int main(int argc, char ** argv)
{
  KDL::Tree tree;
  KDL::Chain chain;
  urdf::Model model;
  if (argc < 2 || argc > 4 || !model.initFile(argv[1]) ||
    !kdl_parser::treeFromUrdfModel(model, tree) ||
    !tree.getChain("iiwa_link_0", "iiwa_tool0", chain) || chain.getNrOfJoints() != 7)
  {
    std::cerr << "Usage: check_iiwa_pregrasp <expanded workshop iiwa URDF> [tcp_offset_m] [target_y_offset_m]\n";
    return 2;
  }

  double tcp_offset = 0.0;
  double target_y_offset = 0.0;
  try {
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

  // Rotate the flange's +Z axis toward the machine (+Y in iiwa_link_0).
  const double pi = 2.0 * std::acos(0.0);
  const auto approach = KDL::Rotation::RotX(-pi / 2.0);
  KDL::ChainIkSolverPos_LMA ik(chain);
  KDL::ChainFkSolverPos_recursive fk(chain);
  std::mt19937 generator(42);
  std::uniform_real_distribution<double> angle(-1.8, 1.8);
  for (int roll_degrees = 0; roll_degrees < 360; roll_degrees += 15) {
    const auto rotation = approach * KDL::Rotation::RotZ(roll_degrees * pi / 180.0);
    const KDL::Frame tcp_goal(rotation, {0.0, 0.465 + target_y_offset, 0.235});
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
