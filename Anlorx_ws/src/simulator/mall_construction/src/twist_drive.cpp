// Standalone ROS Twist adapter for the supplied physical 4WS URDF.
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/common/UpdateInfo.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <mutex>
#include <string>

namespace mall {
class TwistDrive final : public gazebo::ModelPlugin {
  using Twist = geometry_msgs::msg::Twist;
  using Feedback = geometry_msgs::msg::TwistWithCovarianceStamped;
  using Joints = sensor_msgs::msg::JointState;
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override {
    node_ = gazebo_ros::Node::Get(sdf);
    base_ = model->GetLink("base_link");
    const std::array<std::string,4> corners{"FL","FR","RL","RR"};
    if (!base_) { RCLCPP_ERROR(node_->get_logger(), "Missing base_link"); return; }
    for (size_t i=0; i<4; ++i) {
      steer_[i] = model->GetJoint("steer_"+corners[i]+"_joint");
      drive_[i] = model->GetJoint("wheel_"+corners[i]+"_joint");
      if (!steer_[i] || !drive_[i]) { RCLCPP_ERROR(node_->get_logger(),"Missing wheel joints"); return; }
      joint_.name.push_back(steer_[i]->GetName()); joint_.name.push_back(drive_[i]->GetName());
    }
    joint_.position.resize(8); joint_.velocity.resize(8);
    sub_=node_->create_subscription<Twist>("/cmd_vel",rclcpp::QoS(1),[this](Twist::ConstSharedPtr m){
      std::lock_guard<std::mutex> lock(mutex_); pending_=m;
    });
    joints_=node_->create_publisher<Joints>("/joint_states",10);
    feedback_=node_->create_publisher<Feedback>("/sensing/vehicle_velocity_converter/twist_with_covariance",10);
    event_=gazebo::event::Events::ConnectWorldUpdateBegin(std::bind(&TwistDrive::Update,this,std::placeholders::_1));
  }
  void Reset() override {
    std::lock_guard<std::mutex> lock(mutex_); pending_.reset(); active_=Twist{};
    last_rx_=-1; last_pub_=-1; last_time_=-1; desired_.fill(0.);
  }
private:
  void Update(const gazebo::common::UpdateInfo &info) {
    const double now=info.simTime.Double();
    if (now<last_time_) Reset();
    last_time_=now;
    { std::lock_guard<std::mutex> lock(mutex_);
      if (pending_) { active_=*pending_; pending_.reset(); last_rx_=now; }
    }
    double vx=active_.linear.x, vy=active_.linear.y, wz=active_.angular.z;
    if (last_rx_<0 || now-last_rx_>0.35 || !std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) vx=vy=wz=0.;
    const double vnorm=std::hypot(vx,vy);
    if(vnorm>1.2) {vx*=1.2/vnorm;vy*=1.2/vnorm;}
    wz=std::clamp(wz,-0.8,0.8);
    // Steering pivots are symmetric in the source CAD; wheel offsets are ~3 mm.
    const std::array<double,4> x{.60825,.60825,-.60825,-.60825};
    const std::array<double,4> y{.340148044,-.339851956,.339851956,-.340148044};
    std::array<double,4> speed{}; double maxspeed=0.; bool aligned=true;
    constexpr double pi=3.141592653589793;
    for(size_t i=0;i<4;++i) {
      double u=vx-wz*y[i], v=vy+wz*x[i], s=std::hypot(u,v);
      if(s>1e-4) {
        double angle=std::atan2(v,u);
        if(angle>pi/2) {angle-=pi;s=-s;} else if(angle< -pi/2){angle+=pi;s=-s;}
        desired_[i]=angle; speed[i]=s/.175;
      }
      maxspeed=std::max(maxspeed,std::abs(speed[i]));
      const double a=steer_[i]->Position(0);
      aligned=aligned && std::isfinite(a) && std::abs(desired_[i]-a)<.12;
      steer_[i]->SetParam("fmax",0,110.0);
      steer_[i]->SetParam("vel",0,std::isfinite(a)?std::clamp(8.*(desired_[i]-a),-1.,1.):0.);
    }
    const double scale=maxspeed>8.57?8.57/maxspeed:1.;
    for(size_t i=0;i<4;++i) {
      drive_[i]->SetParam("fmax",0,65.0);
      drive_[i]->SetParam("vel",0,aligned?speed[i]*scale:0.);
      joint_.position[2*i]=steer_[i]->Position(0); joint_.position[2*i+1]=drive_[i]->Position(0);
      joint_.velocity[2*i]=steer_[i]->GetVelocity(0); joint_.velocity[2*i+1]=drive_[i]->GetVelocity(0);
    }
    if(last_pub_>=0 && now-last_pub_<.02) return;
    last_pub_=now; joint_.header.stamp.sec=info.simTime.sec; joint_.header.stamp.nanosec=info.simTime.nsec;
    joint_.header.frame_id="base_link"; joints_->publish(joint_);
    Feedback f; f.header=joint_.header;
    const auto rot=base_->WorldPose().Rot();
    const auto v=rot.RotateVectorReverse(base_->WorldLinearVel());
    const auto w=rot.RotateVectorReverse(base_->WorldAngularVel());
    f.twist.twist.linear.x=v.X(); f.twist.twist.linear.y=v.Y(); f.twist.twist.linear.z=v.Z();
    f.twist.twist.angular.x=w.X(); f.twist.twist.angular.y=w.Y(); f.twist.twist.angular.z=w.Z();
    for(size_t i=0;i<6;++i) f.twist.covariance[7*i]=.0001;
    feedback_->publish(f);
  }
  gazebo_ros::Node::SharedPtr node_; gazebo::physics::LinkPtr base_;
  std::array<gazebo::physics::JointPtr,4> steer_,drive_; std::array<double,4> desired_{};
  std::mutex mutex_; Twist::ConstSharedPtr pending_; Twist active_{};
  double last_rx_=-1,last_pub_=-1,last_time_=-1;
  Joints joint_; rclcpp::Subscription<Twist>::SharedPtr sub_;
  rclcpp::Publisher<Joints>::SharedPtr joints_; rclcpp::Publisher<Feedback>::SharedPtr feedback_;
  gazebo::event::ConnectionPtr event_;
};
GZ_REGISTER_MODEL_PLUGIN(TwistDrive)
}
