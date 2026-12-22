// Physical ODE construction hoist. No SetWorldPose / vehicle attachment.
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/common/UpdateInfo.hh>
#include <gazebo_ros/node.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <mutex>
#include <sstream>
#include <string>

namespace mall {
class Lift final : public gazebo::ModelPlugin {
  enum Phase {OPENING, IDLE, CLOSING, MOVING};
  using Joint=gazebo::physics::JointPtr;
public:
  void Load(gazebo::physics::ModelPtr model,sdf::ElementPtr sdf) override {
    node_=gazebo_ros::Node::Get(sdf); world_=model->GetWorld();
    platform_=model->GetJoint("hoist_z"); cage_=model->GetJoint("cage_gate_z");
    for(int i=0;i<3;++i) gates_[i]=model->GetJoint("landing_gate_"+std::to_string(i+1)+"_z");
    if(!platform_ || !cage_ || !gates_[0] || !gates_[1] || !gates_[2]) {
      RCLCPP_ERROR(node_->get_logger(),"Hoist missing prismatic joints");return;
    }
    sub_=node_->create_subscription<std_msgs::msg::Int32>("/mall/lift/target_floor",10,[this](std_msgs::msg::Int32::ConstSharedPtr m){
      std::lock_guard<std::mutex> lock(mutex_); request_=m->data;
    });
    floor_pub_=node_->create_publisher<std_msgs::msg::Int32>("/mall/lift/current_floor",10);
    z_pub_=node_->create_publisher<std_msgs::msg::Float64>("/mall/lift/height",10);
    status_pub_=node_->create_publisher<std_msgs::msg::String>("/mall/lift/status",10);
    event_=gazebo::event::Events::ConnectWorldUpdateBegin(std::bind(&Lift::Update,this,std::placeholders::_1));
  }
  void Reset() override {
    std::lock_guard<std::mutex> lock(mutex_); request_=0; floor_=target_=1; phase_=OPENING;
    last_=-1.; pub_=-1.; motor_speed_=0.; reason_="reset";
  }
private:
  static constexpr double spacing_=4.5, gate_travel_=2.30;
  static bool at(const Joint &j,double goal) {
    return std::abs(j->Position(0)-goal)<.015 && std::abs(j->GetVelocity(0))<.04;
  }
  static void motor(const Joint &j,double goal,double speed,double force) {
    const double error=goal-j->Position(0);
    j->SetParam("fmax",0,force);
    j->SetParam("vel",0,std::clamp(5.*error,-speed,speed));
  }
  // Conservative 3 x 1.6 m conservative rectangle, rotated with the supplied vehicle.
  // Reject entry/exit straddling either gate or cage side before closing.
  bool safe_to_close() const {
    const auto model=world_->ModelByName("four_ws");
    if(!model) return true;  // empty hoist is allowed
    auto link=model->GetLink("base_link"); if(!link) return false;
    const auto p=link->WorldPose();
    const double ground=(floor_-1)*spacing_;
    if(std::abs(p.Pos().Z()-(ground+.175))>.65) return true;
    const double a=p.Rot().Yaw();
    const double hx=1.5*std::abs(std::cos(a))+.8*std::abs(std::sin(a));
    const double hy=1.5*std::abs(std::sin(a))+.8*std::abs(std::cos(a));
    const double xmin=p.Pos().X()-hx,xmax=p.Pos().X()+hx;
    const double ymin=p.Pos().Y()-hy,ymax=p.Pos().Y()+hy;
    if(ymin>1.9 || ymax< -1.9 || xmax<47.45 || xmin>53.2) return true;
    // Near the landing/cage: entire vehicle must be inside clear cage, stationary.
    return xmin>48.35 && xmax<52.80 && ymin> -1.58 && ymax<1.58 &&
      link->WorldLinearVel().Length()<.08 && link->WorldAngularVel().Length()<.08;
  }
  void Update(const gazebo::common::UpdateInfo &info) {
    const double now=info.simTime.Double();
    if(now<last_) Reset();
    const double dt=last_<0?.002:std::clamp(now-last_,0.,.05); last_=now;
    int request=0; { std::lock_guard<std::mutex> lock(mutex_); std::swap(request,request_); }
    if(request!=0) {
      if(request<1 || request>3) reason_="invalid floor (1..3)";
      else if(phase_!=IDLE) reason_="busy; request ignored";
      else if(request==floor_) reason_="already at requested floor";
      else if(!safe_to_close()) reason_="blocked: vehicle straddling gate or moving";
      else {target_=request;phase_=CLOSING;reason_="accepted";}
    }
    if(phase_==CLOSING && !safe_to_close()) {
      target_=floor_;phase_=OPENING;reason_="blocked during closing; reopening";
    }
    const bool open=phase_==OPENING || phase_==IDLE;
    for(int i=0;i<3;++i) motor(gates_[i],open && i+1==floor_?gate_travel_:0.,.85,6000.);
    motor(cage_,open?gate_travel_:0.,.85,6000.);
    bool closed=at(cage_,0.);
    for(const auto &j:gates_) closed=closed && at(j,0.);
    if(phase_==CLOSING && closed) { phase_=MOVING; motor_speed_=0.; }
    const double goal=(phase_==MOVING?target_-1:floor_-1)*spacing_;
    const double err=goal-platform_->Position(0);
    const double requested=std::clamp(3.*err,-.65,.65);
    motor_speed_+=std::clamp(requested-motor_speed_,-.45*dt,.45*dt);
    platform_->SetParam("fmax",0,35000.);
    platform_->SetParam("vel",0,motor_speed_);
    if(phase_==MOVING && at(platform_,goal)) {
      floor_=target_;phase_=OPENING;reason_="arrived; opening";
    }
    if(phase_==OPENING && at(platform_,(floor_-1)*spacing_) && at(cage_,gate_travel_) && at(gates_[floor_-1],gate_travel_)) {
      phase_=IDLE;reason_="ready";
    }
    if(pub_>=0 && now-pub_<.1) return;
    pub_=now;
    std_msgs::msg::Int32 f; f.data=phase_==MOVING?0:floor_; floor_pub_->publish(f);
    std_msgs::msg::Float64 z; z.data=platform_->Position(0); z_pub_->publish(z);
    const char * phases[]={"OPENING","IDLE","CLOSING","MOVING"};
    std_msgs::msg::String s; std::ostringstream ss;
    ss<<phases[phase_]<<" floor="<<f.data<<" target="<<target_<<" height="<<z.data<<" reason="<<reason_;
    s.data=ss.str();status_pub_->publish(s);
  }
  gazebo_ros::Node::SharedPtr node_; gazebo::physics::WorldPtr world_; Joint platform_,cage_; std::array<Joint,3> gates_;
  std::mutex mutex_; int request_=0,floor_=1,target_=1; Phase phase_=OPENING;
  double last_=-1.,pub_=-1.,motor_speed_=0.; std::string reason_="initializing";
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr floor_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr z_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  gazebo::event::ConnectionPtr event_;
};
GZ_REGISTER_MODEL_PLUGIN(Lift)
}
