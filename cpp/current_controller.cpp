// current_controller.cpp
//
// Discrete PI current controller with output saturation and conditional
// integration (clamping) anti-windup.
//
//   e[k]     = i_ref[k] - i_meas[k]
//   v_un[k]  = kp*e[k] + integ[k]
//   v[k]     = clamp(v_un[k], -v_max, v_max)
//   integ[k+1] = integ[k] + ki*Ts*e[k]      only if that does not deepen saturation
//
// The C++ class is the "real" controller; the extern "C" function is a thin
// adapter so it can be called from Julia (or from an FMU, a test harness, the
// flight computer...).
#include "current_controller.h"

#include <algorithm>

namespace actuator {

class PICurrentController {
public:
    PICurrentController(const CurrentCtrlParams& p, CurrentCtrlState& s)
        : p_(p), s_(s) {}

    double step(double i_ref, double i_meas) {
        const double e = i_ref - i_meas;
        const double v_unsat = p_.kp * e + s_.integ;
        const double v = std::clamp(v_unsat, -p_.v_max, p_.v_max);

        // Anti-windup: freeze the integrator while saturated in the direction
        // the error would push it further.
        const bool saturated_high = v_unsat > p_.v_max && e > 0.0;
        const bool saturated_low = v_unsat < -p_.v_max && e < 0.0;
        if (!(saturated_high || saturated_low)) {
            s_.integ += p_.ki * p_.Ts * e;
        }
        return v;
    }

private:
    const CurrentCtrlParams& p_;
    CurrentCtrlState& s_;
};

}  // namespace actuator

extern "C" {

CC_EXPORT double current_ctrl_step(const CurrentCtrlParams* params,
                                   CurrentCtrlState* state,
                                   double i_ref, double i_meas) {
    actuator::PICurrentController ctrl(*params, *state);
    return ctrl.step(i_ref, i_meas);
}

CC_EXPORT int current_ctrl_version(void) { return 1; }

}  // extern "C"
