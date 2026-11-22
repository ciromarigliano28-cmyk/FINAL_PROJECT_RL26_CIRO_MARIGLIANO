// Standalone numerical check: Jacobian compensation versus KDL added point mass.
#include <cmath>
#include <iostream>
#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include "cartridge_sim/payload_gravity.hpp"

int main()
{
  KDL::Chain chain;
  chain.addSegment(KDL::Segment(KDL::Joint(KDL::Joint::RotZ),
    KDL::Frame(KDL::Rotation::RotX(0.4), KDL::Vector(0.2, 0.1, 0.3))));
  chain.addSegment(KDL::Segment(KDL::Joint(KDL::Joint::RotY),
    KDL::Frame(KDL::Rotation::RotY(-0.7), KDL::Vector(0.4, 0.1, 0.1))));
  chain.addSegment(KDL::Segment(KDL::Joint(KDL::Joint::RotX),
    KDL::Frame(KDL::Rotation::RotZ(0.3), KDL::Vector(0.1, -0.2, 0.2))));
  KDL::ChainFkSolverPos_recursive fk(chain);
  KDL::ChainJntToJacSolver jac_solver(chain);
  unsigned int cases = 0;
  for (const double mass : {0.0, 0.14062491, 0.44999969}) {
    for (const KDL::Vector center : {KDL::Vector(0, 0, 0),
      KDL::Vector(0.03, -0.04, 0.14), KDL::Vector(-0.12, 0.08, -0.09)})
    {
      KDL::Chain loaded = chain;
      loaded.segments.back().setInertia(KDL::RigidBodyInertia(mass, center));
      KDL::ChainDynParam dynamics(loaded, KDL::Vector(0, 0, -9.81));
      for (int sample = 0; sample < 40; ++sample) {
        KDL::JntArray q(3), actual(3), expected(3);
        for (int i = 0; i < 3; ++i) { q(i) = std::sin(0.4 * sample + i) * 1.8; }
        KDL::Frame tip;
        KDL::Jacobian jac(3);
        if (fk.JntToCart(q, tip) < 0 || jac_solver.JntToJac(q, jac) < 0 ||
          dynamics.JntToGravity(q, expected) < 0) { return 1; }
        cartridge_sim::payload_gravity(jac, tip.M, center, mass, actual);
        for (int i = 0; i < 3; ++i) {
          if (std::abs(actual(i) - expected(i)) > 1e-10) {
            std::cerr << "Payload gravity mismatch: " << actual(i) << " vs " << expected(i) << '\n';
            return 1;
          }
        }
        ++cases;
      }
    }
  }
  std::cout << "PASS: " << cases << " payload configurations agree with KDL gravity\n";
}
