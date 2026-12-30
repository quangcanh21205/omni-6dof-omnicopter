/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * omni_ctrl_codegen.c
 *
 * Code generation for function 'omni_ctrl_codegen'
 *
 */

/* Include files */
#include "omni_ctrl_codegen.h"
#include "omni_ctrl_codegen_data.h"
#include "rt_nonfinite.h"
#include "mwmathutil.h"
#include "omp.h"
#include <emmintrin.h>
#include <string.h>

/* Variable Definitions */
static real_T vI[3];

static real_T vD[3];

static real_T vE[3];

static real_T rI[3];

static real_T rD[3];

static real_T rE[3];

/* Function Definitions */
emlrtCTX emlrtGetRootTLSGlobal(void)
{
  return emlrtRootTLSGlobal;
}

void emlrtLockerFunction(EmlrtLockeeFunction aLockee, emlrtConstCTX aTLS,
                         void *aData)
{
  omp_set_lock(&emlrtLockGlobal);
  emlrtCallLockeeFunction(aLockee, aTLS, aData);
  omp_unset_lock(&emlrtLockGlobal);
}

void omni_ctrl_codegen(const emlrtStack *sp, const real_T p_ref[3],
                       const real_T v_ref[3], const real_T a_ref[3],
                       const real_T q_ref[4], const real_T w_ref[3],
                       const real_T xm[13], real_T F_b[3], real_T tau_b[3])
{
  static const real_T b_a[9] = {0.02, 0.0, 0.0, 0.0,  0.02,
                                0.0,  0.0, 0.0, 0.023};
  static const real_T Ki[3] = {1.65084922, 1.65084922, 1.8984766};
  __m128d r;
  __m128d r1;
  __m128d r2;
  real_T dv[9];
  real_T a[4];
  real_T q[4];
  real_T qe[4];
  real_T b_tmp_data[3];
  real_T c_tmp_data[3];
  real_T u_un[3];
  real_T v_sp[3];
  real_T w_sp[3];
  real_T dv1[2];
  real_T dv2[2];
  real_T absxk;
  real_T b_scale;
  real_T d;
  real_T d1;
  real_T scale;
  real_T t;
  real_T y_tmp;
  int32_T k;
  int32_T partialTrueCount;
  int32_T trueCount;
  int8_T d_tmp_data[3];
  int8_T tmp_data[3];
  boolean_T b;
  boolean_T b1;
  boolean_T b2;
  (void)sp;
  /* OMNI_CTRL_CODEGEN Standalone 6-DoF cascade controller (codegen-ready). */
  /*    Faithful port of the Phase-1 cascade (omni_ctrl_outer + Discrete PID
   * banks */
  /*    + wrench generation from omni_alloc), WITHOUT the B^+ allocation (PX4
   * does */
  /*    that). All I/O in the Phase-1 ENU/FLU frame. */
  /*  */
  /*    Inputs : p_ref,v_ref,a_ref (3), q_ref (4), w_ref (3), xm (13)=[p;v;q;w]
   */
  /*    Outputs: F_b (3) [N], tau_b (3) [N.m]  (body frame) */
  /*  */
  /*    PID = parallel, Backward-Euler integrator + Backward-Euler filtered */
  /*    derivative (filter coeff N), clamping anti-windup — matching the
   * Simulink */
  /*    "Discrete PID Controller" blocks of build_omnicopter_sim.m. */
  /*  must equal the model fixed-step */
  /*  ---- Phase-1 tuned gains (results/phase1_results.mat) ---- */
  /*  ---- persistent PID states (per axis) ---- */
  scale = 3.3121686421112381E-170;
  absxk = muDoubleScalarAbs(xm[6]);
  if (absxk > 3.3121686421112381E-170) {
    b_scale = 1.0;
    scale = absxk;
  } else {
    t = absxk / 3.3121686421112381E-170;
    b_scale = t * t;
  }
  absxk = muDoubleScalarAbs(xm[7]);
  if (absxk > scale) {
    t = scale / absxk;
    b_scale = b_scale * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    b_scale += t * t;
  }
  absxk = muDoubleScalarAbs(xm[8]);
  if (absxk > scale) {
    t = scale / absxk;
    b_scale = b_scale * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    b_scale += t * t;
  }
  absxk = muDoubleScalarAbs(xm[9]);
  if (absxk > scale) {
    t = scale / absxk;
    b_scale = b_scale * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    b_scale += t * t;
  }
  b_scale = scale * muDoubleScalarSqrt(b_scale);
  r = _mm_set1_pd(b_scale);
  _mm_storeu_pd(&q[0], _mm_div_pd(_mm_loadu_pd(&xm[6]), r));
  _mm_storeu_pd(&q[2], _mm_div_pd(_mm_loadu_pd(&xm[8]), r));
  /*  ----- outer P loops (reuse Phase-1 structure) ----- */
  b_scale = 3.3121686421112381E-170;
  scale = 1.76762683 * (p_ref[0] - xm[0]);
  v_sp[0] = scale;
  scale = muDoubleScalarAbs(scale);
  if (scale > 3.3121686421112381E-170) {
    t = 1.0;
    b_scale = scale;
  } else {
    absxk = scale / 3.3121686421112381E-170;
    t = absxk * absxk;
  }
  scale = 1.76762683 * (p_ref[1] - xm[1]);
  v_sp[1] = scale;
  scale = muDoubleScalarAbs(scale);
  if (scale > b_scale) {
    absxk = b_scale / scale;
    t = t * absxk * absxk + 1.0;
    b_scale = scale;
  } else {
    absxk = scale / b_scale;
    t += absxk * absxk;
  }
  scale = 1.76762683 * (p_ref[2] - xm[2]);
  v_sp[2] = scale;
  scale = muDoubleScalarAbs(scale);
  if (scale > b_scale) {
    absxk = b_scale / scale;
    t = t * absxk * absxk + 1.0;
    b_scale = scale;
  } else {
    absxk = scale / b_scale;
    t += absxk * absxk;
  }
  t = b_scale * muDoubleScalarSqrt(t);
  if (t > 2.0) {
    scale = 2.0 / t;
    r = _mm_loadu_pd(&v_sp[0]);
    _mm_storeu_pd(&v_sp[0], _mm_mul_pd(r, _mm_set1_pd(scale)));
    v_sp[2] *= scale;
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
  u_un[0] = qe[1];
  u_un[1] = qe[2];
  u_un[2] = qe[3];
  scale = 3.3121686421112381E-170;
  absxk = muDoubleScalarAbs(qe[0]);
  if (absxk > 3.3121686421112381E-170) {
    b_scale = 1.0;
    scale = absxk;
  } else {
    t = absxk / 3.3121686421112381E-170;
    b_scale = t * t;
  }
  absxk = muDoubleScalarAbs(qe[1]);
  if (absxk > scale) {
    t = scale / absxk;
    b_scale = b_scale * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    b_scale += t * t;
  }
  absxk = muDoubleScalarAbs(qe[2]);
  if (absxk > scale) {
    t = scale / absxk;
    b_scale = b_scale * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    b_scale += t * t;
  }
  absxk = muDoubleScalarAbs(qe[3]);
  if (absxk > scale) {
    t = scale / absxk;
    b_scale = b_scale * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    b_scale += t * t;
  }
  b_scale = scale * muDoubleScalarSqrt(b_scale);
  r = _mm_loadu_pd(&qe[0]);
  r1 = _mm_set1_pd(b_scale);
  _mm_storeu_pd(&qe[0], _mm_div_pd(r, r1));
  r = _mm_loadu_pd(&qe[2]);
  _mm_storeu_pd(&qe[2], _mm_div_pd(r, r1));
  t = qe[3] * qe[3];
  y_tmp = qe[2] * qe[2];
  dv[0] = 1.0 - 2.0 * (y_tmp + t);
  scale = qe[1] * qe[2];
  absxk = qe[0] * qe[3];
  dv[3] = 2.0 * (scale - absxk);
  d = qe[1] * qe[3];
  d1 = qe[0] * qe[2];
  dv[6] = 2.0 * (d + d1);
  dv[1] = 2.0 * (scale + absxk);
  b_scale = qe[1] * qe[1];
  dv[4] = 1.0 - 2.0 * (b_scale + t);
  scale = qe[2] * qe[3];
  absxk = qe[0] * qe[1];
  dv[7] = 2.0 * (scale - absxk);
  dv[2] = 2.0 * (d - d1);
  dv[5] = 2.0 * (scale + absxk);
  dv[8] = 1.0 - 2.0 * (b_scale + y_tmp);
  t = 0.0;
  b_scale = 3.3121686421112381E-170;
  y_tmp = w_ref[0];
  d = w_ref[1];
  d1 = w_ref[2];
  for (k = 0; k < 3; k++) {
    scale = 5.33039387 * (2.0 * u_un[k]) +
            ((dv[k] * y_tmp + dv[k + 3] * d) + dv[k + 6] * d1);
    w_sp[k] = scale;
    scale = muDoubleScalarAbs(scale);
    if (scale > b_scale) {
      absxk = b_scale / scale;
      t = t * absxk * absxk + 1.0;
      b_scale = scale;
    } else {
      absxk = scale / b_scale;
      t += absxk * absxk;
    }
  }
  t = b_scale * muDoubleScalarSqrt(t);
  if (t > 6.0) {
    scale = 6.0 / t;
    r = _mm_loadu_pd(&w_sp[0]);
    _mm_storeu_pd(&w_sp[0], _mm_mul_pd(r, _mm_set1_pd(scale)));
    w_sp[2] *= scale;
  }
  r = _mm_loadu_pd(&w_sp[0]);
  _mm_storeu_pd(&w_sp[0], _mm_sub_pd(r, _mm_loadu_pd(&xm[10])));
  w_sp[2] -= xm[12];
  /*  ----- inner Discrete PID banks (Backward Euler) ----- */
  /*  Backward-Euler integrator + Backward-Euler filtered derivative, clamp AW.
   */
  /*  freeze integrator on axes that saturate while pushing further out */
  scale = (1.601228107625333 * (v_sp[0] - vE[0]) + vD[0]) / 1.04034626495;
  vD[0] = scale;
  vE[0] = v_sp[0];
  absxk = vI[0] + 12.73617107 * v_sp[0] * 0.005;
  vI[0] = absxk;
  t = 9.03067222 * v_sp[0];
  u_un[0] = t;
  b_scale = (t + absxk) + scale;
  scale = (1.601228107625333 * (v_sp[1] - vE[1]) + vD[1]) / 1.04034626495;
  vD[1] = scale;
  vE[1] = v_sp[1];
  absxk = vI[1] + 12.73617107 * v_sp[1] * 0.005;
  vI[1] = absxk;
  t = 9.03067222 * v_sp[1];
  u_un[1] = t;
  y_tmp = (t + absxk) + scale;
  scale = (1.601228107625333 * (v_sp[2] - vE[2]) + vD[2]) / 1.04034626495;
  vD[2] = scale;
  vE[2] = v_sp[2];
  absxk = vI[2] + 12.73617107 * v_sp[2] * 0.005;
  vI[2] = absxk;
  t = 9.03067222 * v_sp[2];
  u_un[2] = t;
  scale += t + absxk;
  trueCount = 0;
  b = ((muDoubleScalarAbs(b_scale) >= 7.2) &&
       (muDoubleScalarSign(b_scale) == muDoubleScalarSign(v_sp[0])));
  if (b) {
    trueCount = 1;
  }
  b1 = ((muDoubleScalarAbs(y_tmp) >= 7.2) &&
        (muDoubleScalarSign(y_tmp) == muDoubleScalarSign(v_sp[1])));
  if (b1) {
    trueCount++;
  }
  b2 = ((muDoubleScalarAbs(scale) >= 7.2) &&
        (muDoubleScalarSign(scale) == muDoubleScalarSign(v_sp[2])));
  if (b2) {
    trueCount++;
  }
  partialTrueCount = 0;
  if (b) {
    tmp_data[0] = 0;
    partialTrueCount = 1;
  }
  if (b1) {
    tmp_data[partialTrueCount] = 1;
    partialTrueCount++;
  }
  if (b2) {
    tmp_data[partialTrueCount] = 2;
  }
  for (k = 0; k < trueCount; k++) {
    b_tmp_data[k] = 12.73617107 * v_sp[tmp_data[k]] * 0.005;
  }
  for (k = 0; k < trueCount; k++) {
    c_tmp_data[k] = vI[tmp_data[k]] - b_tmp_data[k];
  }
  for (k = 0; k < trueCount; k++) {
    vI[tmp_data[k]] = c_tmp_data[k];
  }
  /*  undo on held axes */
  r = _mm_loadu_pd(&u_un[0]);
  r1 = _mm_loadu_pd(&vI[0]);
  r2 = _mm_loadu_pd(&vD[0]);
  _mm_storeu_pd(&dv1[0], _mm_add_pd(_mm_add_pd(r, r1), r2));
  dv1[0] = muDoubleScalarMin(muDoubleScalarMax(dv1[0], -7.2), 7.2);
  dv1[1] = muDoubleScalarMin(muDoubleScalarMax(dv1[1], -7.2), 7.2);
  r = _mm_loadu_pd(&dv1[0]);
  _mm_storeu_pd(&u_un[0], r);
  u_un[2] = muDoubleScalarMin(
      muDoubleScalarMax((u_un[2] + vI[2]) + vD[2], -7.2), 7.2);
  /*  Backward-Euler integrator + Backward-Euler filtered derivative, clamp AW.
   */
  /*  freeze integrator on axes that saturate while pushing further out */
  scale = (0.90901668173231764 * (w_sp[0] - rE[0]) + rD[0]) / 1.34849161555;
  rD[0] = scale;
  rE[0] = w_sp[0];
  absxk = rI[0] + 1.65084922 * w_sp[0] * 0.005;
  rI[0] = absxk;
  t = 0.47371354 * w_sp[0];
  v_sp[0] = t;
  b_scale = (t + absxk) + scale;
  scale = (0.90901668173231764 * (w_sp[1] - rE[1]) + rD[1]) / 1.34849161555;
  rD[1] = scale;
  rE[1] = w_sp[1];
  absxk = rI[1] + 1.65084922 * w_sp[1] * 0.005;
  rI[1] = absxk;
  t = 0.47371354 * w_sp[1];
  v_sp[1] = t;
  y_tmp = (t + absxk) + scale;
  scale = (1.0453689051988728 * (w_sp[2] - rE[2]) + rD[2]) / 1.34849161555;
  rD[2] = scale;
  rE[2] = w_sp[2];
  absxk = rI[2] + 1.8984766 * w_sp[2] * 0.005;
  rI[2] = absxk;
  t = 0.54477057 * w_sp[2];
  v_sp[2] = t;
  scale += t + absxk;
  trueCount = 0;
  b = ((muDoubleScalarAbs(b_scale) >= 2.29645215) &&
       (muDoubleScalarSign(b_scale) == muDoubleScalarSign(w_sp[0])));
  if (b) {
    trueCount = 1;
  }
  b1 = ((muDoubleScalarAbs(y_tmp) >= 2.60543932) &&
        (muDoubleScalarSign(y_tmp) == muDoubleScalarSign(w_sp[1])));
  if (b1) {
    trueCount++;
  }
  b2 = ((muDoubleScalarAbs(scale) >= 2.69966317) &&
        (muDoubleScalarSign(scale) == muDoubleScalarSign(w_sp[2])));
  if (b2) {
    trueCount++;
  }
  partialTrueCount = 0;
  if (b) {
    d_tmp_data[0] = 0;
    partialTrueCount = 1;
  }
  if (b1) {
    d_tmp_data[partialTrueCount] = 1;
    partialTrueCount++;
  }
  if (b2) {
    d_tmp_data[partialTrueCount] = 2;
  }
  for (k = 0; k < trueCount; k++) {
    int8_T i;
    i = d_tmp_data[k];
    scale = Ki[i];
    c_tmp_data[k] = scale * w_sp[i] * 0.005;
  }
  for (k = 0; k < trueCount; k++) {
    b_tmp_data[k] = rI[d_tmp_data[k]] - c_tmp_data[k];
  }
  for (k = 0; k < trueCount; k++) {
    rI[d_tmp_data[k]] = b_tmp_data[k];
  }
  /*  undo on held axes */
  r = _mm_loadu_pd(&v_sp[0]);
  r1 = _mm_loadu_pd(&rI[0]);
  r2 = _mm_loadu_pd(&rD[0]);
  _mm_storeu_pd(&dv2[0], _mm_add_pd(_mm_add_pd(r, r1), r2));
  dv1[0] =
      muDoubleScalarMin(muDoubleScalarMax(dv2[0], -2.29645215), 2.29645215);
  dv1[1] =
      muDoubleScalarMin(muDoubleScalarMax(dv2[1], -2.60543932), 2.60543932);
  r = _mm_loadu_pd(&dv1[0]);
  _mm_storeu_pd(&v_sp[0], r);
  /*  ----- wrench generation (omni_alloc.m:13-14, no B^+) ----- */
  scale = 3.3121686421112381E-170;
  absxk = muDoubleScalarAbs(q[0]);
  if (absxk > 3.3121686421112381E-170) {
    b_scale = 1.0;
    scale = absxk;
  } else {
    t = absxk / 3.3121686421112381E-170;
    b_scale = t * t;
  }
  absxk = muDoubleScalarAbs(q[1]);
  if (absxk > scale) {
    t = scale / absxk;
    b_scale = b_scale * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    b_scale += t * t;
  }
  absxk = muDoubleScalarAbs(q[2]);
  if (absxk > scale) {
    t = scale / absxk;
    b_scale = b_scale * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    b_scale += t * t;
  }
  absxk = muDoubleScalarAbs(q[3]);
  if (absxk > scale) {
    t = scale / absxk;
    b_scale = b_scale * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    b_scale += t * t;
  }
  b_scale = scale * muDoubleScalarSqrt(b_scale);
  r = _mm_loadu_pd(&q[0]);
  r1 = _mm_set1_pd(b_scale);
  _mm_storeu_pd(&q[0], _mm_div_pd(r, r1));
  r = _mm_loadu_pd(&q[2]);
  _mm_storeu_pd(&q[2], _mm_div_pd(r, r1));
  t = q[3] * q[3];
  y_tmp = q[2] * q[2];
  dv[0] = 1.0 - 2.0 * (y_tmp + t);
  scale = q[1] * q[2];
  absxk = q[0] * q[3];
  dv[1] = 2.0 * (scale - absxk);
  d = q[1] * q[3];
  d1 = q[0] * q[2];
  dv[2] = 2.0 * (d + d1);
  dv[3] = 2.0 * (scale + absxk);
  b_scale = q[1] * q[1];
  dv[4] = 1.0 - 2.0 * (b_scale + t);
  scale = q[2] * q[3];
  absxk = q[0] * q[1];
  dv[5] = 2.0 * (scale - absxk);
  dv[6] = 2.0 * (d - d1);
  dv[7] = 2.0 * (scale + absxk);
  dv[8] = 1.0 - 2.0 * (b_scale + y_tmp);
  memset(&F_b[0], 0, 3U * sizeof(real_T));
  scale = u_un[0] + 1.2 * a_ref[0];
  r = _mm_loadu_pd(&dv[0]);
  r1 = _mm_loadu_pd(&F_b[0]);
  _mm_storeu_pd(&F_b[0], _mm_add_pd(r1, _mm_mul_pd(r, _mm_set1_pd(scale))));
  F_b[2] += dv[2] * scale;
  scale = u_un[1] + 1.2 * a_ref[1];
  r = _mm_loadu_pd(&dv[3]);
  r1 = _mm_loadu_pd(&F_b[0]);
  _mm_storeu_pd(&F_b[0], _mm_add_pd(r1, _mm_mul_pd(r, _mm_set1_pd(scale))));
  F_b[2] += dv[5] * scale;
  scale = u_un[2] + 1.2 * (a_ref[2] + 9.81);
  r = _mm_loadu_pd(&dv[6]);
  r1 = _mm_loadu_pd(&F_b[0]);
  _mm_storeu_pd(&F_b[0], _mm_add_pd(r1, _mm_mul_pd(r, _mm_set1_pd(scale))));
  F_b[2] += dv[8] * scale;
  memset(&u_un[0], 0, 3U * sizeof(real_T));
  r = _mm_loadu_pd(&u_un[0]);
  _mm_storeu_pd(&u_un[0], _mm_add_pd(r, _mm_mul_pd(_mm_loadu_pd(&b_a[0]),
                                                   _mm_set1_pd(xm[10]))));
  u_un[2] += 0.0 * xm[10];
  r = _mm_loadu_pd(&u_un[0]);
  _mm_storeu_pd(&u_un[0], _mm_add_pd(r, _mm_mul_pd(_mm_loadu_pd(&b_a[3]),
                                                   _mm_set1_pd(xm[11]))));
  u_un[2] += 0.0 * xm[11];
  r = _mm_loadu_pd(&u_un[0]);
  _mm_storeu_pd(&u_un[0], _mm_add_pd(r, _mm_mul_pd(_mm_loadu_pd(&b_a[6]),
                                                   _mm_set1_pd(xm[12]))));
  u_un[2] += 0.023 * xm[12];
  tau_b[0] = v_sp[0] + (u_un[2] * xm[11] - u_un[1] * xm[12]);
  tau_b[1] = v_sp[1] + (u_un[0] * xm[12] - u_un[2] * xm[10]);
  tau_b[2] = muDoubleScalarMin(
                 muDoubleScalarMax((v_sp[2] + rI[2]) + rD[2], -2.69966317),
                 2.69966317) +
             (u_un[1] * xm[10] - u_un[0] * xm[11]);
}

void omni_ctrl_codegen_init(void)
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

/* End of code generation (omni_ctrl_codegen.c) */
