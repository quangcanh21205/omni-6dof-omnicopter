//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// omni_ctrl_codegen.cpp
//
// Code generation for function 'omni_ctrl_codegen'
//

// Include files
#include "omni_ctrl_codegen.h"
#include "norm.h"
#include "omni_ctrl_codegen_data.h"
#include "omni_ctrl_codegen_initialize.h"
#include "rt_nonfinite.h"
#include "sign.h"
#include <cmath>
#include <cstring>
#include <emmintrin.h>

// Variable Definitions
static double vI[3];

static double vD[3];

static double vE[3];

static double rI[3];

static double rD[3];

static double rE[3];

// Function Definitions
void omni_ctrl_codegen(const double p_ref[3], const double v_ref[3],
                       const double a_ref[3], const double q_ref[4],
                       const double w_ref[3], const double xm[13],
                       double F_b[3], double tau_b[3])
{
  static const double b_a[9]{0.02, 0.0, 0.0, 0.0, 0.02, 0.0, 0.0, 0.0, 0.023};
  static const double Ki[3]{1.65084922, 1.65084922, 1.8984766};
  static const double Kp[3]{0.47371354, 0.47371354, 0.54477057};
  static const double dv4[3]{0.90901668173231764, 0.90901668173231764,
                             1.0453689051988728};
  __m128d r;
  __m128d r1;
  __m128d r2;
  __m128d r3;
  __m128d r4;
  double dv1[9];
  double a[4];
  double q[4];
  double qe[4];
  double b_u_un_tmp[3];
  double dv[3];
  double u_un[3];
  double u_un_tmp[3];
  double v_sp[3];
  double w_sp[3];
  double y[3];
  double dv2[2];
  double dv3[2];
  double dv5[2];
  double dv6[2];
  double d;
  double d1;
  double d2;
  double d3;
  double d4;
  double d5;
  double nv;
  if (!isInitialized_omni_ctrl_codegen) {
    omni_ctrl_codegen_initialize();
  }
  // OMNI_CTRL_CODEGEN Standalone 6-DoF cascade controller (codegen-ready).
  //    Faithful port of the Phase-1 cascade (omni_ctrl_outer + Discrete PID
  //    banks
  //    + wrench generation from omni_alloc), WITHOUT the B^+ allocation (PX4
  //    does that). All I/O in the Phase-1 ENU/FLU frame.
  //
  //    Inputs : p_ref,v_ref,a_ref (3), q_ref (4), w_ref (3), xm (13)=[p;v;q;w]
  //    Outputs: F_b (3) [N], tau_b (3) [N.m]  (body frame)
  //
  //    PID = parallel, Backward-Euler integrator + Backward-Euler filtered
  //    derivative (filter coeff N), clamping anti-windup — matching the
  //    Simulink "Discrete PID Controller" blocks of build_omnicopter_sim.m.
  //  must equal the model fixed-step
  //  ---- Phase-1 tuned gains (results/phase1_results.mat) ----
  //  ---- persistent PID states (per axis) ----
  r = _mm_set1_pd(coder::b_norm(&xm[6]));
  _mm_storeu_pd(&q[0], _mm_div_pd(_mm_loadu_pd(&xm[6]), r));
  _mm_storeu_pd(&q[2], _mm_div_pd(_mm_loadu_pd(&xm[8]), r));
  //  ----- outer P loops (reuse Phase-1 structure) -----
  _mm_storeu_pd(&v_sp[0], _mm_mul_pd(_mm_set1_pd(1.76762683),
                                     _mm_sub_pd(_mm_loadu_pd(&p_ref[0]),
                                                _mm_loadu_pd(&xm[0]))));
  v_sp[2] = 1.76762683 * (p_ref[2] - xm[2]);
  nv = coder::c_norm(v_sp);
  if (nv > 2.0) {
    nv = 2.0 / nv;
    r = _mm_loadu_pd(&v_sp[0]);
    _mm_storeu_pd(&v_sp[0], _mm_mul_pd(r, _mm_set1_pd(nv)));
    v_sp[2] *= nv;
  }
  a[0] = q[0];
  r = _mm_loadu_pd(&v_sp[0]);
  _mm_storeu_pd(&v_sp[0], _mm_sub_pd(_mm_add_pd(r, _mm_loadu_pd(&v_ref[0])),
                                     _mm_loadu_pd(&xm[3])));
  r = _mm_loadu_pd(&q[1]);
  r1 = _mm_set1_pd(-1.0);
  _mm_storeu_pd(&a[1], _mm_mul_pd(r, r1));
  v_sp[2] = (v_sp[2] + v_ref[2]) - xm[5];
  qe[0] = ((a[0] * q_ref[0] - a[1] * q_ref[1]) - a[2] * q_ref[2]) -
          -q[3] * q_ref[3];
  qe[1] = ((a[0] * q_ref[1] + q_ref[0] * a[1]) + a[2] * q_ref[3]) -
          q_ref[2] * -q[3];
  qe[2] = ((a[0] * q_ref[2] - a[1] * q_ref[3]) + q_ref[0] * a[2]) +
          q_ref[1] * -q[3];
  qe[3] = ((a[0] * q_ref[3] + a[1] * q_ref[2]) - q_ref[1] * a[2]) +
          q_ref[0] * -q[3];
  if (qe[0] < 0.0) {
    r = _mm_loadu_pd(&qe[0]);
    _mm_storeu_pd(&qe[0], _mm_mul_pd(r, r1));
    r = _mm_loadu_pd(&qe[2]);
    _mm_storeu_pd(&qe[2], _mm_mul_pd(r, r1));
  }
  dv[0] = qe[1];
  dv[1] = qe[2];
  dv[2] = qe[3];
  r = _mm_loadu_pd(&qe[0]);
  r1 = _mm_set1_pd(coder::b_norm(qe));
  _mm_storeu_pd(&qe[0], _mm_div_pd(r, r1));
  r = _mm_loadu_pd(&qe[2]);
  _mm_storeu_pd(&qe[2], _mm_div_pd(r, r1));
  d = qe[3] * qe[3];
  d1 = qe[2] * qe[2];
  dv1[0] = 1.0 - 2.0 * (d1 + d);
  nv = qe[1] * qe[2];
  d2 = qe[0] * qe[3];
  dv1[3] = 2.0 * (nv - d2);
  d3 = qe[1] * qe[3];
  d4 = qe[0] * qe[2];
  dv1[6] = 2.0 * (d3 + d4);
  dv1[1] = 2.0 * (nv + d2);
  d2 = qe[1] * qe[1];
  dv1[4] = 1.0 - 2.0 * (d2 + d);
  nv = qe[2] * qe[3];
  d5 = qe[0] * qe[1];
  dv1[7] = 2.0 * (nv - d5);
  dv1[2] = 2.0 * (d3 - d4);
  dv1[5] = 2.0 * (nv + d5);
  dv1[8] = 1.0 - 2.0 * (d2 + d1);
  nv = w_ref[0];
  d2 = w_ref[1];
  d5 = w_ref[2];
  r = _mm_loadu_pd(&dv[0]);
  r = _mm_mul_pd(_mm_set1_pd(2.0), r);
  r2 = _mm_mul_pd(_mm_set1_pd(5.33039387), r);
  r = _mm_loadu_pd(&dv1[0]);
  r1 = _mm_mul_pd(r, _mm_set1_pd(nv));
  r = _mm_loadu_pd(&dv1[3]);
  r = _mm_mul_pd(r, _mm_set1_pd(d2));
  r1 = _mm_add_pd(r1, r);
  r = _mm_loadu_pd(&dv1[6]);
  r = _mm_mul_pd(r, _mm_set1_pd(d5));
  r = _mm_add_pd(r1, r);
  r = _mm_add_pd(r2, r);
  _mm_storeu_pd(&w_sp[0], r);
  w_sp[2] =
      5.33039387 * (2.0 * dv[2]) + ((dv1[2] * nv + dv1[5] * d2) + dv1[8] * d5);
  nv = coder::c_norm(w_sp);
  if (nv > 6.0) {
    nv = 6.0 / nv;
    r = _mm_loadu_pd(&w_sp[0]);
    _mm_storeu_pd(&w_sp[0], _mm_mul_pd(r, _mm_set1_pd(nv)));
    w_sp[2] *= nv;
  }
  //  ----- inner Discrete PID banks (Backward Euler) -----
  //  Backward-Euler integrator + Backward-Euler filtered derivative, clamp AW.
  //  freeze integrator on axes that saturate while pushing further out
  r = _mm_loadu_pd(&w_sp[0]);
  _mm_storeu_pd(&w_sp[0], _mm_sub_pd(r, _mm_loadu_pd(&xm[10])));
  r3 = _mm_loadu_pd(&v_sp[0]);
  r = _mm_loadu_pd(&vE[0]);
  r1 = _mm_loadu_pd(&vD[0]);
  r2 = _mm_div_pd(
      _mm_add_pd(_mm_mul_pd(_mm_set1_pd(1.601228107625333), _mm_sub_pd(r3, r)),
                 r1),
      _mm_set1_pd(1.04034626495));
  _mm_storeu_pd(&vD[0], r2);
  _mm_storeu_pd(&vE[0], r3);
  r = _mm_loadu_pd(&vI[0]);
  r4 = _mm_set1_pd(0.005);
  r = _mm_add_pd(r, _mm_mul_pd(_mm_mul_pd(_mm_set1_pd(12.73617107), r3), r4));
  _mm_storeu_pd(&vI[0], r);
  r1 = _mm_mul_pd(_mm_set1_pd(9.03067222), r3);
  _mm_storeu_pd(&u_un_tmp[0], r1);
  r = _mm_add_pd(_mm_add_pd(r1, r), r2);
  _mm_storeu_pd(&u_un[0], r);
  _mm_storeu_pd(&dv2[0], r);
  dv2[0] = std::abs(dv2[0]);
  dv2[1] = std::abs(dv2[1]);
  r = _mm_loadu_pd(&dv2[0]);
  _mm_storeu_pd(&y[0], r);
  _mm_storeu_pd(&dv[0], r3);
  w_sp[2] -= xm[12];
  nv = (1.601228107625333 * (v_sp[2] - vE[2]) + vD[2]) / 1.04034626495;
  vD[2] = nv;
  vE[2] = v_sp[2];
  d = 12.73617107 * v_sp[2] * 0.005;
  d2 = vI[2] + d;
  vI[2] = d2;
  d5 = 9.03067222 * v_sp[2];
  u_un_tmp[2] = d5;
  nv += d5 + d2;
  u_un[2] = nv;
  dv[2] = v_sp[2];
  coder::b_sign(u_un);
  coder::b_sign(dv);
  if ((y[0] >= 7.2) && (u_un[0] == dv[0])) {
    vI[0] -= 12.73617107 * v_sp[0] * 0.005;
  }
  if ((y[1] >= 7.2) && (u_un[1] == dv[1])) {
    vI[1] -= 12.73617107 * v_sp[1] * 0.005;
  }
  if ((std::abs(nv) >= 7.2) && (u_un[2] == dv[2])) {
    vI[2] -= d;
  }
  //  undo on held axes
  //  Backward-Euler integrator + Backward-Euler filtered derivative, clamp AW.
  //  freeze integrator on axes that saturate while pushing further out
  r = _mm_loadu_pd(&u_un_tmp[0]);
  r1 = _mm_loadu_pd(&vI[0]);
  r2 = _mm_loadu_pd(&vD[0]);
  _mm_storeu_pd(&dv3[0], _mm_add_pd(_mm_add_pd(r, r1), r2));
  dv2[0] = std::fmin(std::fmax(dv3[0], -7.2), 7.2);
  dv2[1] = std::fmin(std::fmax(dv3[1], -7.2), 7.2);
  r = _mm_loadu_pd(&dv2[0]);
  _mm_storeu_pd(&u_un_tmp[0], r);
  r3 = _mm_loadu_pd(&w_sp[0]);
  r = _mm_loadu_pd(&rE[0]);
  r1 = _mm_loadu_pd(&rD[0]);
  r2 = _mm_div_pd(
      _mm_add_pd(_mm_mul_pd(_mm_loadu_pd(&dv4[0]), _mm_sub_pd(r3, r)), r1),
      _mm_set1_pd(1.34849161555));
  _mm_storeu_pd(&rD[0], r2);
  _mm_storeu_pd(&rE[0], r3);
  r = _mm_loadu_pd(&rI[0]);
  r = _mm_add_pd(r, _mm_mul_pd(_mm_mul_pd(_mm_loadu_pd(&Ki[0]), r3), r4));
  _mm_storeu_pd(&rI[0], r);
  r1 = _mm_mul_pd(_mm_loadu_pd(&Kp[0]), r3);
  _mm_storeu_pd(&b_u_un_tmp[0], r1);
  r = _mm_add_pd(_mm_add_pd(r1, r), r2);
  _mm_storeu_pd(&u_un[0], r);
  _mm_storeu_pd(&dv5[0], r);
  dv2[0] = std::abs(dv5[0]);
  dv2[1] = std::abs(dv5[1]);
  r = _mm_loadu_pd(&dv2[0]);
  _mm_storeu_pd(&y[0], r);
  _mm_storeu_pd(&dv[0], r3);
  u_un_tmp[2] = std::fmin(std::fmax((u_un_tmp[2] + vI[2]) + vD[2], -7.2), 7.2);
  nv = (1.0453689051988728 * (w_sp[2] - rE[2]) + rD[2]) / 1.34849161555;
  rD[2] = nv;
  rE[2] = w_sp[2];
  d = 1.8984766 * w_sp[2] * 0.005;
  d2 = rI[2] + d;
  rI[2] = d2;
  d5 = 0.54477057 * w_sp[2];
  b_u_un_tmp[2] = d5;
  nv += d5 + d2;
  u_un[2] = nv;
  dv[2] = w_sp[2];
  coder::b_sign(u_un);
  coder::b_sign(dv);
  if ((y[0] >= 2.29645215) && (u_un[0] == dv[0])) {
    rI[0] -= 1.65084922 * w_sp[0] * 0.005;
  }
  if ((y[1] >= 2.60543932) && (u_un[1] == dv[1])) {
    rI[1] -= 1.65084922 * w_sp[1] * 0.005;
  }
  if ((std::abs(nv) >= 2.69966317) && (u_un[2] == dv[2])) {
    rI[2] -= d;
  }
  //  undo on held axes
  r = _mm_loadu_pd(&b_u_un_tmp[0]);
  r1 = _mm_loadu_pd(&rI[0]);
  r2 = _mm_loadu_pd(&rD[0]);
  _mm_storeu_pd(&dv6[0], _mm_add_pd(_mm_add_pd(r, r1), r2));
  dv2[0] = std::fmin(std::fmax(dv6[0], -2.29645215), 2.29645215);
  dv2[1] = std::fmin(std::fmax(dv6[1], -2.60543932), 2.60543932);
  r = _mm_loadu_pd(&dv2[0]);
  _mm_storeu_pd(&b_u_un_tmp[0], r);
  //  ----- wrench generation (omni_alloc.m:13-14, no B^+) -----
  r = _mm_loadu_pd(&q[0]);
  r1 = _mm_set1_pd(coder::b_norm(q));
  _mm_storeu_pd(&q[0], _mm_div_pd(r, r1));
  r = _mm_loadu_pd(&q[2]);
  _mm_storeu_pd(&q[2], _mm_div_pd(r, r1));
  d2 = q[3] * q[3];
  d1 = q[2] * q[2];
  dv1[0] = 1.0 - 2.0 * (d1 + d2);
  nv = q[1] * q[2];
  d = q[0] * q[3];
  dv1[1] = 2.0 * (nv - d);
  d3 = q[1] * q[3];
  d4 = q[0] * q[2];
  dv1[2] = 2.0 * (d3 + d4);
  dv1[3] = 2.0 * (nv + d);
  d5 = q[1] * q[1];
  dv1[4] = 1.0 - 2.0 * (d5 + d2);
  nv = q[2] * q[3];
  d = q[0] * q[1];
  dv1[5] = 2.0 * (nv - d);
  dv1[6] = 2.0 * (d3 - d4);
  dv1[7] = 2.0 * (nv + d);
  dv1[8] = 1.0 - 2.0 * (d5 + d1);
  std::memset(&F_b[0], 0, 3U * sizeof(double));
  nv = u_un_tmp[0] + 1.2 * a_ref[0];
  r = _mm_loadu_pd(&dv1[0]);
  r1 = _mm_loadu_pd(&F_b[0]);
  _mm_storeu_pd(&F_b[0], _mm_add_pd(r1, _mm_mul_pd(r, _mm_set1_pd(nv))));
  F_b[2] += dv1[2] * nv;
  nv = u_un_tmp[1] + 1.2 * a_ref[1];
  r = _mm_loadu_pd(&dv1[3]);
  r1 = _mm_loadu_pd(&F_b[0]);
  _mm_storeu_pd(&F_b[0], _mm_add_pd(r1, _mm_mul_pd(r, _mm_set1_pd(nv))));
  F_b[2] += dv1[5] * nv;
  nv = u_un_tmp[2] + 1.2 * (a_ref[2] + 9.81);
  r = _mm_loadu_pd(&dv1[6]);
  r1 = _mm_loadu_pd(&F_b[0]);
  _mm_storeu_pd(&F_b[0], _mm_add_pd(r1, _mm_mul_pd(r, _mm_set1_pd(nv))));
  F_b[2] += dv1[8] * nv;
  std::memset(&v_sp[0], 0, 3U * sizeof(double));
  r = _mm_loadu_pd(&v_sp[0]);
  _mm_storeu_pd(&v_sp[0], _mm_add_pd(r, _mm_mul_pd(_mm_loadu_pd(&b_a[0]),
                                                   _mm_set1_pd(xm[10]))));
  v_sp[2] += 0.0 * xm[10];
  r = _mm_loadu_pd(&v_sp[0]);
  _mm_storeu_pd(&v_sp[0], _mm_add_pd(r, _mm_mul_pd(_mm_loadu_pd(&b_a[3]),
                                                   _mm_set1_pd(xm[11]))));
  v_sp[2] += 0.0 * xm[11];
  r = _mm_loadu_pd(&v_sp[0]);
  _mm_storeu_pd(&v_sp[0], _mm_add_pd(r, _mm_mul_pd(_mm_loadu_pd(&b_a[6]),
                                                   _mm_set1_pd(xm[12]))));
  v_sp[2] += 0.023 * xm[12];
  tau_b[0] = b_u_un_tmp[0] + (v_sp[2] * xm[11] - v_sp[1] * xm[12]);
  tau_b[1] = b_u_un_tmp[1] + (v_sp[0] * xm[12] - v_sp[2] * xm[10]);
  tau_b[2] = std::fmin(std::fmax((b_u_un_tmp[2] + rI[2]) + rD[2], -2.69966317),
                       2.69966317) +
             (v_sp[1] * xm[10] - v_sp[0] * xm[11]);
}

void omni_ctrl_codegen_init()
{
  vI[0] = 0.0;
  vD[0] = 0.0;
  vE[0] = 0.0;
  rI[0] = 0.0;
  rD[0] = 0.0;
  rE[0] = 0.0;
  vI[1] = 0.0;
  vD[1] = 0.0;
  vE[1] = 0.0;
  rI[1] = 0.0;
  rD[1] = 0.0;
  rE[1] = 0.0;
  vI[2] = 0.0;
  vD[2] = 0.0;
  vE[2] = 0.0;
  rI[2] = 0.0;
  rD[2] = 0.0;
  rE[2] = 0.0;
}

// End of code generation (omni_ctrl_codegen.cpp)
