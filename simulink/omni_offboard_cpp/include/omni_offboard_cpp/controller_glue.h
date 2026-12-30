#pragma once
// Thin abstraction over the 6-DoF controller: lets the ROS node call a stable
// C++ interface regardless of whether the body is the Simulink-Coder-generated
// step() or the built-in fallback port of the Phase-1 cascade.
#include <array>

namespace omni {

using Vec3 = std::array<double, 3>;
using Vec4 = std::array<double, 4>;

struct CtrlIn {
  Vec3 p_ref, v_ref, a_ref, w_ref;
  Vec4 q_ref;
  // state (ENU/FLU): p(3) v(3) q(4) w(3)
  Vec3 p, v, w;
  Vec4 q;
};
struct CtrlOut { Vec3 F_b, tau_b; };   // body frame, N and N.m

// Reference generator (ported from PID_tune_matlab/lib/omni_refgen.m)
void refgen(double t, int scn, CtrlIn& in);     // fills *_ref fields
double scenario_tend(int scn);

class OmniCtrl {
 public:
  OmniCtrl();
  void reset();
  void step(const CtrlIn& in, CtrlOut& out);     // dt fixed = Ts
 private:
  // persistent PID states (vel, rate)
  Vec3 vI_, vD_, vE_, rI_, rD_, rE_;
};

}  // namespace omni
