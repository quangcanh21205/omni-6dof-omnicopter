// Fallback C++ port of the Phase-1 6-DoF cascade (equivalent to
// omni_ctrl_codegen.m / controller.py). To use Simulink-Coder output instead,
// define USE_SIMULINK_CODEGEN and forward step() to the generated step().
#include "omni_offboard_cpp/controller_glue.h"
#include <cmath>
#ifdef USE_SIMULINK_CODEGEN
#include "omni_ctrl_codegen.h"
#include "omni_ctrl_codegen_initialize.h"
#endif

namespace omni {

static constexpr double Ts = 1.0 / 200.0;
static constexpr double M = 1.20, G = 9.81;
static const Vec3 Jdiag = {0.0200, 0.0200, 0.0230};

static const Vec3 KP_POS = {1.76762683, 1.76762683, 1.76762683};
static const Vec3 KP_ATT = {5.33039387, 5.33039387, 5.33039387};
static constexpr double V_MAX = 2.0, W_MAX = 6.0;
static const Vec3 vKp = {9.03067222, 9.03067222, 9.03067222};
static const Vec3 vKi = {12.73617107, 12.73617107, 12.73617107};
static const Vec3 vKd = {0.19843573, 0.19843573, 0.19843573};
static const Vec3 vN  = {8.06925299, 8.06925299, 8.06925299};
static const Vec3 vUmax = {7.2, 7.2, 7.2};
static const Vec3 rKp = {0.47371354, 0.47371354, 0.54477057};
static const Vec3 rKi = {1.65084922, 1.65084922, 1.8984766};
static const Vec3 rKd = {0.01304216, 0.01304216, 0.01499848};
static const Vec3 rN  = {69.69832311, 69.69832311, 69.69832311};
static const Vec3 rUmax = {2.29645215, 2.60543932, 2.69966317};

static double norm3(const Vec3& a) { return std::sqrt(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]); }

static Vec4 qmul(const Vec4& a, const Vec4& b) {
  return {a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
          a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
          a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],
          a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]};
}
// rotation matrix rows as 3 Vec3 (body->world)
static void q2R(const Vec4& q, Vec3 R[3]) {
  double n = std::sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
  double w=q[0]/n, x=q[1]/n, y=q[2]/n, z=q[3]/n;
  R[0] = {1-2*(y*y+z*z), 2*(x*y-w*z),   2*(x*z+w*y)};
  R[1] = {2*(x*y+w*z),   1-2*(x*x+z*z), 2*(y*z-w*x)};
  R[2] = {2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x*x+y*y)};
}

static Vec3 pid_be(const Vec3& e, const Vec3& Kp, const Vec3& Ki, const Vec3& Kd,
                   const Vec3& N, const Vec3& Umax, Vec3& I, Vec3& D, Vec3& Eprev) {
  Vec3 u;
  for (int i = 0; i < 3; ++i) {
    D[i] = (Kd[i]*N[i]*(e[i]-Eprev[i]) + D[i]) / (1 + N[i]*Ts);
    Eprev[i] = e[i];
    double Itry = I[i] + Ki[i]*e[i]*Ts;
    double u_un = Kp[i]*e[i] + Itry + D[i];
    bool sat = std::abs(u_un) >= Umax[i];
    bool push = (u_un > 0) == (e[i] > 0);
    I[i] = (sat && push) ? I[i] : Itry;          // freeze on saturating push
    double uu = Kp[i]*e[i] + I[i] + D[i];
    u[i] = std::min(std::max(uu, -Umax[i]), Umax[i]);
  }
  return u;
}

OmniCtrl::OmniCtrl() { reset(); }
void OmniCtrl::reset() {
  vI_ = vD_ = vE_ = rI_ = rD_ = rE_ = Vec3{0, 0, 0};
#ifdef USE_SIMULINK_CODEGEN
  omni_ctrl_codegen_initialize();   // reset generated persistent state
#endif
}

void OmniCtrl::step(const CtrlIn& in, CtrlOut& out) {
#ifdef USE_SIMULINK_CODEGEN
  // Forward to the Simulink-Coder-generated controller (bit-equivalent to the
  // fallback below; verified SIL max|Δ|=6.2e-15). xm = [p; v; q; w].
  double xm[13] = {in.p[0],in.p[1],in.p[2], in.v[0],in.v[1],in.v[2],
                   in.q[0],in.q[1],in.q[2],in.q[3], in.w[0],in.w[1],in.w[2]};
  omni_ctrl_codegen(in.p_ref.data(), in.v_ref.data(), in.a_ref.data(),
                    in.q_ref.data(), in.w_ref.data(), xm,
                    out.F_b.data(), out.tau_b.data());
  return;
#endif
  Vec4 q = in.q; double qn = std::sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
  for (auto& c : q) c /= qn;

  // outer position P -> velocity setpoint
  Vec3 v_sp;
  for (int i = 0; i < 3; ++i) v_sp[i] = KP_POS[i]*(in.p_ref[i]-in.p[i]);
  double nv = norm3(v_sp); if (nv > V_MAX) for (auto& c : v_sp) c *= V_MAX/nv;
  Vec3 ev; for (int i=0;i<3;++i) ev[i] = v_sp[i] + in.v_ref[i] - in.v[i];
  Vec3 F_pid = pid_be(ev, vKp, vKi, vKd, vN, vUmax, vI_, vD_, vE_);

  // outer attitude P (quaternion) -> body-rate setpoint
  Vec4 qc = {q[0], -q[1], -q[2], -q[3]};
  Vec4 qe = qmul(qc, in.q_ref);
  if (qe[0] < 0) for (auto& c : qe) c = -c;
  Vec3 e_att = {2*qe[1], 2*qe[2], 2*qe[3]};
  Vec3 Rqe[3]; q2R(qe, Rqe);
  Vec3 w_sp;
  for (int i=0;i<3;++i)
    w_sp[i] = KP_ATT[i]*e_att[i] + Rqe[i][0]*in.w_ref[0] + Rqe[i][1]*in.w_ref[1] + Rqe[i][2]*in.w_ref[2];
  double nw = norm3(w_sp); if (nw > W_MAX) for (auto& c : w_sp) c *= W_MAX/nw;
  Vec3 ew; for (int i=0;i<3;++i) ew[i] = w_sp[i] - in.w[i];
  Vec3 tau_pid = pid_be(ew, rKp, rKi, rKd, rN, rUmax, rI_, rD_, rE_);

  // wrench generation (omni_alloc.m:13-14, no B^+)
  Vec3 R[3]; q2R(q, R);
  Vec3 F_w; for (int i=0;i<3;++i) F_w[i] = F_pid[i] + M*(in.a_ref[i] + (i==2?G:0.0));
  // F_b = R^T * F_w
  for (int i=0;i<3;++i) out.F_b[i] = R[0][i]*F_w[0] + R[1][i]*F_w[1] + R[2][i]*F_w[2];
  // tau_b = tau_pid + w x (J w)
  Vec3 Jw = {Jdiag[0]*in.w[0], Jdiag[1]*in.w[1], Jdiag[2]*in.w[2]};
  Vec3 wxJw = {in.w[1]*Jw[2]-in.w[2]*Jw[1], in.w[2]*Jw[0]-in.w[0]*Jw[2], in.w[0]*Jw[1]-in.w[1]*Jw[0]};
  for (int i=0;i<3;++i) out.tau_b[i] = tau_pid[i] + wxJw[i];
}

// ---------- reference generator (omni_refgen.m) ----------
static const Vec3 P0 = {0, 0, 1};
static double min_jerk(double t, double t0, double t1, double& sd) {
  double T = t1 - t0, tau = std::min(std::max((t-t0)/T, 0.0), 1.0);
  double s = 10*tau*tau*tau - 15*tau*tau*tau*tau + 6*tau*tau*tau*tau*tau;
  sd = (tau>0 && tau<1) ? (30*tau*tau - 60*tau*tau*tau + 30*tau*tau*tau*tau)/T : 0.0;
  return s;
}
double scenario_tend(int scn) { return scn==1?17.0:scn==2?27.0:25.0; }

void refgen(double t, int scn, CtrlIn& in) {
  in.p_ref = P0; in.v_ref = {0,0,0}; in.a_ref = {0,0,0};
  in.q_ref = {1,0,0,0}; in.w_ref = {0,0,0};
  if (scn == 1) {
    const double T = 1.0;
    const double ev[4][4] = {{1,1,0,0},{5,0,1,0},{9,0,0,1},{13,-1,-1,-1}};
    for (auto& e : ev) {
      double sd, s = min_jerk(t, e[0], e[0]+T, sd);
      for (int i=0;i<3;++i){ in.p_ref[i]+=s*e[i+1]; in.v_ref[i]+=sd*e[i+1]; }
    }
  } else if (scn == 3) {
    const double per=10,Ax=1.0,Ay=0.6,Az=0.4,tb0=0.5,tb1=3.5, W=2*M_PI/per;
    Vec3 g={Ax*std::sin(W*t),Ay*std::sin(2*W*t),Az*std::sin(W*t)};
    Vec3 gd={Ax*W*std::cos(W*t),2*Ay*W*std::cos(2*W*t),Az*W*std::cos(W*t)};
    Vec3 gdd={-Ax*W*W*std::sin(W*t),-4*Ay*W*W*std::sin(2*W*t),-Az*W*W*std::sin(W*t)};
    double sd,s=min_jerk(t,tb0,tb1,sd);
    double sdd; { double s2=min_jerk(t+1e-4,tb0,tb1,sdd); sdd=(sdd-sd)/1e-4; (void)s2; }
    for (int i=0;i<3;++i){ in.p_ref[i]=P0[i]+s*g[i]; in.v_ref[i]=sd*g[i]+s*gd[i];
      in.a_ref[i]=sdd*g[i]+2*sd*gd[i]+s*gdd[i]; }
  }
  // attitude maneuvers (S2 mainly)
  struct Seg{double t0,t1,ax,ay,az,a0,a1;};
  static const Seg s2[] = {{1,3,1,0,0,0,M_PI/2},{5,7,1,0,0,M_PI/2,0},
    {8,10,0,1,0,0,M_PI/2},{12,14,0,1,0,M_PI/2,0},
    {15,18,1,0,0,0,M_PI},{21,24,1,0,0,M_PI,0}};
  static const Seg s3[] = {{2,4,1,1,0,0,M_PI/6},{18,20,1,1,0,M_PI/6,0}};
  const Seg* seg=nullptr; int n=0;
  if (scn==2){ seg=s2; n=6; } else if (scn==3){ seg=s3; n=2; }
  int k=-1; for (int i=0;i<n;++i) if (t>=seg[i].t0) k=i;
  if (k>=0){
    double ax[3]={seg[k].ax,seg[k].ay,seg[k].az};
    double na=std::sqrt(ax[0]*ax[0]+ax[1]*ax[1]+ax[2]*ax[2]); if(na<1e-9)na=1;
    for(auto&c:ax)c/=na;
    double sd,s=min_jerk(t,seg[k].t0,seg[k].t1,sd);
    double ang=seg[k].a0+(seg[k].a1-seg[k].a0)*s, rate=(seg[k].a1-seg[k].a0)*sd;
    in.q_ref={std::cos(ang/2),std::sin(ang/2)*ax[0],std::sin(ang/2)*ax[1],std::sin(ang/2)*ax[2]};
    in.w_ref={rate*ax[0],rate*ax[1],rate*ax[2]};
  }
}

}  // namespace omni
