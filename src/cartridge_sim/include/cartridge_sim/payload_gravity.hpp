#pragma once

#include <kdl/frames.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>

namespace cartridge_sim
{
// Jacobian and tip rotation are expressed in the arm base frame.
// Gravity is -Z; supporting the load requires an upward m*g force.
inline void payload_gravity(
  KDL::Jacobian & jacobian, const KDL::Rotation & tip_rotation,
  const KDL::Vector & center_in_tip, double mass, KDL::JntArray & torque)
{
  jacobian.changeRefPoint(tip_rotation * center_in_tip);
  for (unsigned int i = 0; i < jacobian.columns(); ++i) {
    torque(i) = mass * 9.81 * jacobian(2, i);
  }
}
}  // namespace cartridge_sim
