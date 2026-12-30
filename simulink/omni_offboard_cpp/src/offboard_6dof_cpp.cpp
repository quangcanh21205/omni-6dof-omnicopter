// Phase-2 6-DoF Offboard controller node (C++), mirroring offboard_6dof.py.
// Drives PX4 as a pure allocator via thrust_and_torque. Controller body comes
// from controller_glue (fallback cascade or Simulink-Coder-generated step()).
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_thrust_setpoint.hpp>
#include <px4_msgs/msg/vehicle_torque_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include "omni_offboard_cpp/controller_glue.h"
#include <algorithm>
#include <fstream>
#include <ctime>
#include <cstdlib>

using namespace std::chrono_literals;
using px4_msgs::msg::VehicleStatus;
static constexpr int NAV_OFFBOARD = VehicleStatus::NAVIGATION_STATE_OFFBOARD;
static constexpr int ARM_ARMED = VehicleStatus::ARMING_STATE_ARMED;

class Offboard6Dof : public rclcpp::Node {
 public:
  Offboard6Dof() : Node("offboard_6dof_cpp") {
    scn_ = declare_parameter<int>("scenario", 1);
    tmax_ = declare_parameter<double>("tmax", 30.37);
    std::string ldir = declare_parameter<std::string>(
        "log_dir", std::string(getenv("HOME") ? getenv("HOME") : ".") + "/Documents/Omni/sitl/logs");
    tend_ = omni::scenario_tend(scn_);
    char ts[32]; std::time_t tt = std::time(nullptr);
    std::strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", std::localtime(&tt));
    std::string fn = ldir + "/S" + std::to_string(scn_) + "_6dof_cpp_" + ts + ".csv";
    csv_.open(fn);
    csv_ << "t,px,py,pz,vx,vy,vz,qw,qx,qy,qz,px_ref,py_ref,pz_ref,qw_ref,qx_ref,qy_ref,qz_ref\n";
    RCLCPP_INFO(get_logger(), "Logging to %s", fn.c_str());
    rclcpp::QoS qos(10); qos.best_effort(); qos.durability_volatile();
    auto p = "/fmu/in/"; auto o = "/fmu/out/";
    pub_ocm_ = create_publisher<px4_msgs::msg::OffboardControlMode>(std::string(p)+"offboard_control_mode", qos);
    pub_thr_ = create_publisher<px4_msgs::msg::VehicleThrustSetpoint>(std::string(p)+"vehicle_thrust_setpoint", qos);
    pub_trq_ = create_publisher<px4_msgs::msg::VehicleTorqueSetpoint>(std::string(p)+"vehicle_torque_setpoint", qos);
    pub_cmd_ = create_publisher<px4_msgs::msg::VehicleCommand>(std::string(p)+"vehicle_command_v1", qos);
    sub_odom_ = create_subscription<px4_msgs::msg::VehicleOdometry>(std::string(o)+"vehicle_odometry", qos,
                  [this](px4_msgs::msg::VehicleOdometry::SharedPtr m){ odom_=*m; have_odom_=true; });
    sub_st_ = create_subscription<VehicleStatus>(std::string(o)+"vehicle_status_v5", qos,
                  [this](VehicleStatus::SharedPtr m){ nav_=m->nav_state; arm_=m->arming_state; });
    sub_ack_ = create_subscription<px4_msgs::msg::VehicleCommandAck>(std::string(o)+"vehicle_command_ack_v2", qos,
                  [this](px4_msgs::msg::VehicleCommandAck::SharedPtr m){
                    RCLCPP_INFO(get_logger(),"cmd %u -> result %u", m->command, m->result); });
    timer_ = create_wall_timer(5ms, [this]{ loop(); });   // 200 Hz
    RCLCPP_INFO(get_logger(), "6-DoF C++ node, S%d, tmax=%.2f", scn_, tmax_);
  }

 private:
  uint64_t now_us(){ return get_clock()->now().nanoseconds()/1000; }
  void send_cmd(uint16_t c,float p1=0,float p2=0){
    px4_msgs::msg::VehicleCommand m; m.timestamp=now_us(); m.param1=p1; m.param2=p2;
    m.command=c; m.target_system=1; m.target_component=1; m.source_system=1;
    m.source_component=1; m.from_external=true; pub_cmd_->publish(m);
  }
  void pub_ocm(){ px4_msgs::msg::OffboardControlMode m; m.timestamp=now_us();
    m.thrust_and_torque=true; pub_ocm_->publish(m); }
  void pub_wrench(const omni::Vec3& thr,const omni::Vec3& trq){
    auto ts=now_us();
    px4_msgs::msg::VehicleThrustSetpoint a; a.timestamp=ts; a.timestamp_sample=ts;
    a.xyz={(float)thr[0],(float)thr[1],(float)thr[2]}; pub_thr_->publish(a);
    px4_msgs::msg::VehicleTorqueSetpoint b; b.timestamp=ts; b.timestamp_sample=ts;
    b.xyz={(float)trq[0],(float)trq[1],(float)trq[2]}; pub_trq_->publish(b);
  }
  // NED->ENU (flip y,z); quaternion flip y,z
  static omni::Vec3 ne(const std::array<float,3>&v){return {v[0],-v[1],-v[2]};}
  static omni::Vec4 neq(const std::array<float,4>&q){return {q[0],q[1],-q[2],-q[3]};}

  void compute_and_pub(double t, bool do_log=false){
    omni::CtrlIn in; omni::CtrlOut out;
    in.p=ne(odom_.position); in.v=ne(odom_.velocity);
    in.q=neq(odom_.q); in.w=ne(odom_.angular_velocity);
    omni::refgen(t, scn_, in);
    ctrl_.step(in, out);
    omni::Vec3 thr, trq;   // ENU->FRD flip + normalize by tmax + wide clip
    omni::Vec3 Ff={out.F_b[0],-out.F_b[1],-out.F_b[2]};
    omni::Vec3 Tf={out.tau_b[0],-out.tau_b[1],-out.tau_b[2]};
    for(int i=0;i<3;++i){
      thr[i]=std::min(std::max(Ff[i]/tmax_,-4.0),4.0);
      trq[i]=std::min(std::max(Tf[i]/tmax_,-4.0),4.0);
    }
    pub_wrench(thr,trq);
    if(do_log && csv_.is_open()){           // odom NED/FRD + ref ENU (as Python)
      auto&o=odom_;
      csv_<<t<<','<<o.position[0]<<','<<o.position[1]<<','<<o.position[2]<<','
          <<o.velocity[0]<<','<<o.velocity[1]<<','<<o.velocity[2]<<','
          <<o.q[0]<<','<<o.q[1]<<','<<o.q[2]<<','<<o.q[3]<<','
          <<in.p_ref[0]<<','<<in.p_ref[1]<<','<<in.p_ref[2]<<','
          <<in.q_ref[0]<<','<<in.q_ref[1]<<','<<in.q_ref[2]<<','<<in.q_ref[3]<<'\n';
    }
  }

  void loop(){
    pub_ocm();
    if(phase_==0){ pub_wrench({0,0,0},{0,0,0}); if(++cyc_>=400) phase_=1; return; }
    if(phase_==1){ pub_wrench({0,0,0},{0,0,0});
      double n=now(); if(n-last_cmd_>=0.5){ last_cmd_=n;
        send_cmd(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,1,6);
        send_cmd(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,1); }
      if(arm_==ARM_ARMED && nav_==NAV_OFFBOARD){ phase_=2; ctrl_.reset(); tk0_=now();
        RCLCPP_INFO(get_logger(),"ARMED+OFFBOARD -> takeoff"); } return; }
    if(phase_==2){ if(!have_odom_) return; compute_and_pub(0.0);   // hold P0 settle
      if(now()-tk0_>=6.0){ phase_=3; t0_=now(); RCLCPP_INFO(get_logger(),"run"); } return; }
    if(phase_==3){ double t=now()-t0_;
      if(t<=tend_) compute_and_pub(t, true);
      else{ phase_=4; send_cmd(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,0);
        if(csv_.is_open()) csv_.close();
        RCLCPP_INFO(get_logger(),"S%d done",scn_); } return; }
    pub_wrench({0,0,0},{0,0,0});   // done
  }
  double now(){ return get_clock()->now().seconds(); }

  int scn_; double tmax_, tend_, last_cmd_=0, tk0_=0, t0_=0;
  int phase_=0, cyc_=0; int nav_=-1, arm_=-1; bool have_odom_=false;
  px4_msgs::msg::VehicleOdometry odom_;
  omni::OmniCtrl ctrl_;
  std::ofstream csv_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr pub_ocm_;
  rclcpp::Publisher<px4_msgs::msg::VehicleThrustSetpoint>::SharedPtr pub_thr_;
  rclcpp::Publisher<px4_msgs::msg::VehicleTorqueSetpoint>::SharedPtr pub_trq_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr pub_cmd_;
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<VehicleStatus>::SharedPtr sub_st_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr sub_ack_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc,char**argv){ rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<Offboard6Dof>()); rclcpp::shutdown(); return 0; }
