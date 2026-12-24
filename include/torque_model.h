#ifndef ZEBRA_ZERO_TORQUE_MODEL_H
#define ZEBRA_ZERO_TORQUE_MODEL_H

#include <algorithm>
#include <cmath>

namespace zebra_zero
{
  struct TorqueModel
  {
    double torque_constant = 0.0365; // N m/A
    double back_emf_constant = 0.0365; // V/(rad/s)
    double resistance = 2.96; // ohms
    double continuous_torque = 6.1 * 0.00706155183333; // motor-shaft N m
    double encoder_counts_per_revolution = 4000.0; // motor-shaft counts

    bool to_pwm(double motor_torque, double encoder_velocity, int & pwm, bool & limited) const
    {
      if (!std::isfinite(motor_torque) || !std::isfinite(encoder_velocity)) {
        return false;
      }
      const double torque = std::clamp(motor_torque, -continuous_torque, continuous_torque);
      const double speed = encoder_velocity * (2.0 * std::acos(-1.0)) /
        encoder_counts_per_revolution;
      const double voltage = resistance * torque / torque_constant + back_emf_constant * speed;
      if (!std::isfinite(voltage)) {
        return false;
      }
      limited = torque != motor_torque || std::abs(voltage) > 24.0;
      pwm = static_cast < int > (std::lround(std::clamp(voltage / 24.0, -1.0, 1.0) * 255.0));
      return true;
    }
  };
}

#endif
