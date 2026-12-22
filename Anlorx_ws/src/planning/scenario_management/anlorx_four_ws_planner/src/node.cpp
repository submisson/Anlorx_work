// SPDX-License-Identifier: Apache-2.0
#include "anlorx_four_ws_planner/docking.hpp"
#include <anlorx_control_msgs/msg/anlorx_task.hpp>
#include <anlorx_control_msgs/msg/anlorx_plan.hpp>
#include <anlorx_control_msgs/msg/anlorx_fork_command.hpp>
#include <anlorx_vehicle_msgs/msg/anlorx_fork_status.hpp>
#include <anlorx_vehicle_msgs/msg/anlorx_pallet_mask.hpp>
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_planning_msgs/msg/route_state.hpp>
#include <autoware_vehicle_msgs/msg/velocity_report.hpp>
#include <autoware_vehicle_msgs/msg/control_mode_report.hpp>
#include <tier4_vehicle_msgs/msg/vehicle_emergency_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/create_timer.hpp>
#include <future>
#include <optional>
#include <chrono>
#include <utility>

namespace anlorx
{
using Task=anlorx_control_msgs::msg::AnlorxTask;
using Plan=anlorx_control_msgs::msg::AnlorxPlan;
using Control=anlorx_control_msgs::msg::AnlorxControl;
using ForkStatus=anlorx_vehicle_msgs::msg::AnlorxForkStatus;
using Mask=anlorx_vehicle_msgs::msg::AnlorxPalletMask;
using ForkCmd=anlorx_control_msgs::msg::AnlorxForkCommand;
using Mode=autoware_adapi_v1_msgs::msg::OperationModeState;
using Report=autoware_vehicle_msgs::msg::ControlModeReport;
using Wheels=autoware_vehicle_msgs::msg::VelocityReport;
using Emergency=tier4_vehicle_msgs::msg::VehicleEmergencyStamped;
using Route=autoware_planning_msgs::msg::RouteState;
using Trajectory=autoware_planning_msgs::msg::Trajectory;
using Map=nav_msgs::msg::OccupancyGrid;
using Odom=nav_msgs::msg::Odometry;
using RosPose=geometry_msgs::msg::Pose;
using namespace std::chrono_literals;

Pose convert(const RosPose & msg) {
  const auto & q=msg.orientation;
  if(!(std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)<0.001) ||
     !std::isfinite(msg.position.x+msg.position.y))
    throw std::invalid_argument("invalid map pose");
  return {msg.position.x,msg.position.y,
    std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))};
}
RosPose rosPose(Pose p) {
  RosPose out;
  out.position.x=p.x;
  out.position.y=p.y;
  out.orientation.z=std::sin(p.yaw/2.);
  out.orientation.w=std::cos(p.yaw/2.);
  return out;
}

class Planner : public rclcpp::Node {
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::Publisher<Plan>::SharedPtr plan_pub_;
  rclcpp::Publisher<ForkCmd>::SharedPtr fork_pub_;
  rclcpp::Publisher<Trajectory>::SharedPtr traj_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  Task::ConstSharedPtr task_, detection_;
  Odom::ConstSharedPtr odom_;
  Mode::ConstSharedPtr mode_;
  Emergency::ConstSharedPtr emergency_;
  Control::ConstSharedPtr gated_;
  Report::ConstSharedPtr report_;
  Wheels::ConstSharedPtr wheels_;
  Route::ConstSharedPtr route_;
  ForkStatus::ConstSharedPtr fork_;
  Mask::ConstSharedPtr mask_;
  std::shared_ptr<Grid> world_,local_;
  rclcpp::Time local_stamp_{0,0,RCL_ROS_TIME};
  Path path_;
  size_t index_{},end_{};
  uint64_t generation_{},pending_{};
  std::future<Path> search_;
  double limit_{},last_{},stopped_{-1.},arrived_{-1.},blocked_{-1.};
  bool calibrated_{},turning_{},initialized_{},valid_pose_{};
  Body body_;
  Dock dock_;
  MPPI mppi_;
  Pose target_{};
  std::string phase_,detail_;
  int static_limit_,local_limit_;
  bool active() const {return task_ && task_->kind!=Task::INACTIVE;}
  bool handling() const {return active() && task_->kind!=Task::GRID;}
  bool recent(rclcpp::Time stamp,double ttl=0.2) const {
    const auto age=(now()-stamp).seconds();
    return stamp.nanoseconds()>0 && age>=0. && age<ttl;
  }
  template<class T,class Callback>
  void listen(const char * topic,rclcpp::QoS qos,Callback cb) {
    subscriptions_.push_back(create_subscription<T>(topic,qos,std::move(cb)));
  }
  void readGrid(Map::ConstSharedPtr m,bool global) {
    auto & slot=global?world_:local_;
    try {
      if(m->header.frame_id!="map") throw std::invalid_argument("grid must use map frame");
      auto g=std::make_shared<Grid>();
      g->width=int(m->info.width);
      g->height=int(m->info.height);
      g->origin=convert(m->info.origin);
      g->res=m->info.resolution;
      g->lethal=global?static_limit_:local_limit_;
      // Some static map servers republish the same grid with a new stamp.
      // A heartbeat must not interrupt a moving vehicle or restart its search.
      if(global && slot && g->width==slot->width && g->height==slot->height &&
         g->res==slot->res && distance(g->origin,slot->origin)<1.e-9 &&
         std::abs(wrap(g->origin.yaw-slot->origin.yaw))<1.e-9 && slot->data==m->data) return;
      g->data=m->data;
      g->prepare();
      slot=g;
      if(global) {
        ++generation_;
        path_.clear();
        mppi_.reset();
        if(active() && dock_.phase=="TRANSIT" && phase_!="FAULT" && phase_!="DONE") {
          phase_="PLANNING";
          turning_=false;
          arrived_=stopped_=blocked_=-1.;
        }
      } else local_stamp_=m->header.stamp;
    } catch(const std::exception & e) {
      slot.reset();
      RCLCPP_WARN(get_logger(),"%s",e.what());
    }
  }
  void forkOut(const Demand & d) {
    ForkCmd msg;
    msg.header.frame_id="base_link";
    msg.header.stamp=now();
    msg.valid_until=now()+rclcpp::Duration::from_seconds(0.14);
    msg.enable=d.enable;
    msg.lift_velocity_mps=d.lift;
    msg.slide_velocity_mps=d.slide;
    fork_pub_->publish(msg);
  }
  void accept(Task::ConstSharedPtr m) {
    if(handling()) forkOut({});
    ++generation_;
    task_=m;
    path_.clear();
    phase_="PLANNING";
    detail_.clear();
    index_=end_=0;
    stopped_=arrived_=blocked_=-1.;
    turning_=initialized_=false;
    mppi_.reset();
    dock_.phase="TRANSIT";
    nav_msgs::msg::Path empty;
    empty.header.frame_id="map";
    empty.header.stamp=now();
    path_pub_->publish(empty);
    if(!active()) return;
    try {
      if(task_->header.frame_id!="map" || (task_->kind!=Task::GRID &&
         task_->kind!=Task::PICK && task_->kind!=Task::DROP))
        throw std::invalid_argument("invalid task frame or kind");
      target_=convert(task_->target);
      if(handling()) {
        dock_.configure(task_->kind==Task::PICK,target_,task_->fork_height_m);
        if(!calibrated_ || !dock_.cfg.valid(dock_.z)) {
          phase_="FAULT";
          detail_="fork geometry uncalibrated or target outside travel";
        }
        target_=dock_.stage;
      }
    } catch(const std::exception & e) {phase_="FAULT";detail_=e.what();}
  }
  void plan(Pose ego,Body body) {
    if(search_.valid()) {
      if(search_.wait_for(0ms)!=std::future_status::ready) return;
      auto result=search_.get();
      if(pending_!=generation_) return;
      if(result.empty()) {phase_="FAULT";detail_="no collision-free connection";return;}
      path_=std::move(result);
      index_=0;
      findEnd();
      nav_msgs::msg::Path msg;
      msg.header.frame_id="map";
      msg.header.stamp=now();
      for(const auto & p:path_) {
        geometry_msgs::msg::PoseStamped point;
        point.header=msg.header;
        point.pose=rosPose(p.pose);
        msg.poses.push_back(point);
      }
      path_pub_->publish(msg);
      phase_="TRACK";
      return;
    }
    std::vector<Pose> via;
    for(const auto & p:task_->road) via.push_back(convert(p));
    for(const auto & p:task_->via) via.push_back(convert(p));
    const auto goal=target_;
    const auto grid=world_;
    const bool dock=handling();
    const auto final=dock_.final;
    const auto fork_width=dock_.cfg.loaded_right+dock_.cfg.slide_out;
    pending_=generation_;
    search_=std::async(std::launch::async,[grid,body,ego,via,goal,dock,final,fork_width]() {
      Scene scene{*grid,nullptr,body};
      if(dock) {
        auto lateral=scene;
        lateral.body.right=std::max(body.right,fork_width);
        const int n=std::max(1,int(std::ceil(distance(goal,final)/0.04)));
        for(int i=0;i<=n;++i)
          if(lateral.gap(offset(goal,0.,-distance(goal,final)*i/n))<0.) return Path{};
      }
      auto path=connect(scene,ego,via,goal,dock);
      if(dock && path.empty()) path=connect(scene,ego,via,goal,false);
      return path;
    });
  }
  void findEnd() {
    end_=index_;
    if(end_+1>=path_.size()) return;
    ++end_;
    while(end_+1<path_.size() && path_[end_+1].dir==path_[end_].dir) ++end_;
    mppi_.reset();
  }
  void reference(Pose p,const Motion & cmd) {
    Trajectory out;
    out.header.frame_id="map";
    out.header.stamp=now();
    const bool tracking=phase_=="TRACK" && path_.size()>1 && index_<end_;
    // The validator requires a nonzero reference segment. At rest use a short
    // tangent ending at the current pose with zero velocity at both points.
    const bool stopped=!tracking && std::hypot(cmd.vx,cmd.vy)<=1.e-5;
    const int n=tracking?int(std::min<size_t>(99,end_-index_)):
      (stopped?1:10);
    for(int i=0;i<=n;++i) {
      autoware_planning_msgs::msg::TrajectoryPoint pt;
      const double t=i*0.1;
      const Pose q=tracking?path_[index_+i].pose:
        (stopped?offset(p,(i-1)*0.02,0.):offset(p,t*cmd.vx,t*cmd.vy,t*cmd.omega));
      pt.pose=rosPose(q);
      pt.longitudinal_velocity_mps=tracking && index_+i==end_?0.F:float(cmd.vx);
      pt.lateral_velocity_mps=float(cmd.vy);
      pt.heading_rate_rps=float(cmd.omega);
      pt.time_from_start=rclcpp::Duration::from_seconds(t);
      out.points.push_back(pt);
    }
    traj_pub_->publish(out);
  }
  void send(Pose ego,Demand d={},const std::string & hold="") {
    Plan out;
    out.header.frame_id="map";
    out.header.stamp=now();
    out.uuid=task_->uuid;
    out.phase=hold.empty()?phase_:"HOLD";
    out.detail=hold.empty()?detail_:hold;
    out.finished=out.phase=="DONE";
    auto & c=out.command;
    c.stamp=c.control_time=c.lateral.stamp=c.longitudinal.stamp=out.header.stamp;
    c.lateral.control_time=c.longitudinal.control_time=c.stamp;
    c.mode=uint8_t(d.motion.mode);
    if(out.phase=="LEVEL" || out.phase=="EXTEND" || out.phase=="TRANSFER" ||
       out.phase=="RETRACT" || out.phase=="STOW") c.fork_request=Control::FORK_ENABLE;
    c.longitudinal.velocity=float(d.motion.vx);
    c.lateral_velocity_mps=float(d.motion.vy);
    c.lateral.virtual_steering_angle_rad=float(d.motion.steer);
    c.yaw_rate_radps=float(d.motion.omega);
    out.right_extent_m=rightExtent();
    if(handling()) forkOut(d);
    if(valid_pose_) reference(ego,d.motion);
    plan_pub_->publish(out);
  }
  void hold(Pose p,const std::string & why) {
    stopped_=arrived_=dock_.stable=-1.;
    send(p,{},why);
  }
  bool forkReady() const {
    return fork_ && recent(fork_->header.stamp) && fork_->header.frame_id=="base_link" &&
      fork_->healthy && fork_->homed && fork_->clear_to_move &&
      std::isfinite(fork_->height_m+fork_->slide_m) &&
      fork_->height_m>=dock_.cfg.min_z-0.01 && fork_->height_m<=dock_.cfg.max_z+0.01 &&
      std::abs(fork_->slide_m)<=dock_.cfg.max_slide+0.01;
  }
  bool travelReady() const {
    return forkReady() && !fork_->inserted && std::abs(fork_->slide_m)<0.01 &&
      std::abs(fork_->height_m-dock_.cfg.travel_z)<0.015;
  }
  double rightExtent() const {
    if(!calibrated_ || !fork_) return body_.right;
    return std::max(body_.right,(fork_->loaded?dock_.cfg.loaded_right:dock_.cfg.tip_right)-fork_->slide_m);
  }
  void nativeStatus() {
    Plan state;
    state.header.stamp=now();
    state.header.frame_id="map";
    state.uuid=task_->uuid;
    state.phase=(!calibrated_ || travelReady())?"NATIVE_READY":"HOLD";
    state.right_extent_m=rightExtent();
    plan_pub_->publish(state);
  }
  void step() {
    if(!task_) return;
    valid_pose_=false;
    if(!odom_ || odom_->header.frame_id!="map" || !recent(odom_->header.stamp)) {
      if(active()) hold({},"waiting for localization");
      return;
    }
    const Pose ego=convert(odom_->pose.pose);
    valid_pose_=true;
    if(!active()) {
      nativeStatus();
      if(!route_ || route_->state!=Route::SET || task_->header.frame_id.empty())
        reference(ego,{});
      return;
    }
    const auto t=now().seconds();
    const double dt=std::clamp(t-last_,0.001,0.1);
    if(t<last_ || t-last_>0.2) {stopped_=arrived_=dock_.stable=-1.;mppi_.reset();}
    last_=t;
    if(phase_=="FAULT" || phase_=="DONE") return send(ego);
    if(!world_ || !route_ || route_->state!=Route::SET) return hold(ego,"waiting for map or route");
    if(!calibrated_ && !handling() && path_.empty()) {
      plan(ego,body_);
      return send(ego);
    }
    if(!local_ || !recent(local_stamp_,0.45) ||
       !wheels_ || !recent(wheels_->header.stamp) || wheels_->header.frame_id!="base_link" ||
       rclcpp::Time(route_->stamp)<task_->header.stamp) return hold(ego,"waiting for grid, route or feedback");
    const auto & v=odom_->twist.twist;
    const double speed=std::max(std::hypot(v.linear.x,v.linear.y),
      std::hypot(double(wheels_->longitudinal_velocity),double(wheels_->lateral_velocity)));
    const double w=std::abs(v.angular.z)>std::abs(wheels_->heading_rate)?v.angular.z:wheels_->heading_rate;
    if(!std::isfinite(speed+w+v.linear.x+v.linear.y+v.angular.z+wheels_->heading_rate+
       wheels_->longitudinal_velocity+wheels_->lateral_velocity)) return hold(ego,"invalid feedback");
    Fork f;
    Body body=body_;
    if(calibrated_) {
      if(!forkReady()) return hold(ego,"fork unavailable");
      f={fork_->height_m,fork_->slide_m,true,fork_->loaded,fork_->inserted,fork_->clear_to_move,
         fork_->lift_upper_limit,fork_->lift_lower_limit,fork_->slide_left_limit,fork_->slide_right_limit};
      body.right=rightExtent();
      if(dock_.phase=="TRANSIT" && (!travelReady() ||
         (handling() && f.loaded==dock_.pick))) return hold(ego,"check load and stow forks");
      if(dock_.phase=="EXTEND" || dock_.phase=="TRANSFER")
        body.right=std::max(body.right,(dock_.phase=="TRANSFER" || f.loaded?
          dock_.cfg.loaded_right:dock_.cfg.tip_right)+dock_.cfg.slide_out);
    }
    if(handling() && dock_.pick && dock_.phase!="RETREAT" && dock_.phase!="STOW" &&
       dock_.phase!="RETRACT" && dock_.phase!="TRANSFER") {
      if(!detection_ || !recent(detection_->header.stamp,0.35) ||
         detection_->pallet_id!=task_->pallet_id || detection_->header.frame_id!="map")
        return hold(ego,"waiting for identified pallet");
      const Pose observed=convert(detection_->target);
      if(distance(observed,convert(task_->target))>0.12 ||
         std::abs(wrap(observed.yaw-convert(task_->target).yaw))>0.12)
        return hold(ego,"pallet moved beyond correction range");
      if(!initialized_ || dock_.phase!="TRANSIT") {
        dock_.update(observed);
        target_=dock_.stage;
        initialized_=true;
      }
    }
    std::optional<Contact> contact;
    if(handling() && (dock_.phase=="INSERT" || dock_.phase=="TRANSFER" || dock_.phase=="RETREAT") &&
       !task_->pallet_id.empty() && mask_ && mask_->pallet_id==task_->pallet_id &&
       mask_->header.frame_id=="map" && rclcpp::Time(mask_->header.stamp)==local_stamp_ &&
       std::is_sorted(mask_->cells.begin(),mask_->cells.end())) {
      contact.emplace(Contact{dock_.pocket,mask_->cells,body_.right,
                              dock_.cfg.pallet_half_width,dock_.cfg.pallet_depth});
    }
    const Scene scene{*world_,local_.get(),body,contact?&*contact:nullptr};
    if(path_.empty() && dock_.phase=="TRANSIT") {plan(ego,body);return send(ego);}
    if(!mode_ || mode_->mode!=Mode::AUTONOMOUS || mode_->is_in_transition ||
       !mode_->is_autoware_control_enabled || !report_ || report_->mode!=Report::AUTONOMOUS ||
       !recent(report_->stamp) || !emergency_ || emergency_->emergency ||
       !recent(emergency_->stamp)) return hold(ego,"autonomy or emergency interlock");
    if(scene.gap(ego)<0.) return hold(ego,"occupied footprint");
    const bool still=speed<=0.01 && std::abs(w)<=0.01;
    if(!still) stopped_=-1.;
    else if(stopped_<0.) stopped_=t;
    const bool settled=still && t-stopped_>=0.3;
    if(dock_.phase!="TRANSIT") {
      if(t<dock_.entered || t-dock_.entered>dock_.cfg.timeout) {
        dock_.fault("fork phase timed out");
        phase_=dock_.phase;
        detail_=dock_.error;
        return send(ego);
      }
      if(dock_.phase!="INSERT" && dock_.phase!="RETREAT" &&
         (!gated_ || !recent(gated_->stamp,0.14) ||
          rclcpp::Time(gated_->stamp)<task_->header.stamp ||
          gated_->fork_request!=Control::FORK_ENABLE || gated_->mode!=Control::ACKERMANN ||
          gated_->longitudinal.velocity!=0.F || gated_->yaw_rate_radps!=0.F ||
          gated_->lateral_velocity_mps!=0.F)) {
        dock_.stable=-1.;
        return send(ego);
      }
      auto out=dock_.step(t,ego,speed,std::abs(w),f,scene);
      phase_=dock_.phase;
      detail_=dock_.error;
      return send(ego,out);
    }
    while(index_<end_ && distance(ego,path_[index_+1].pose)<distance(ego,path_[index_].pose))
      ++index_;
    const bool last=end_+1==path_.size();
    const auto goal=last?target_:path_[end_].pose;
    const double dist=distance(ego,goal);
    if(dist<=0.03 || turning_) {
      if(dist>0.03) return hold(ego,"drift during terminal rotation");
      if(!last) {
        if(settled) {index_=end_;findEnd();stopped_=-1.;}
        return send(ego);
      }
      if(!turning_ && !settled) return send(ego);
      turning_=true;
      if(speed>0.01 || std::abs(w)>0.4) return hold(ego,"unstable turn");
      phase_="ROTATE";
      const double error=wrap(goal.yaw-ego.yaw);
      const double rate=turnRate(scene,ego,goal.yaw,w,dt);
      detail_=std::abs(error)>0.034 && rate==0.?"waiting for safe rotation":"";
      if(std::abs(error)<=0.034 && still) {
        if(arrived_<0.) arrived_=t;
        if(t-arrived_>=1.) {
          if(handling()) {dock_.set("LEVEL",t);phase_="LEVEL";}
          else phase_="DONE";
          return send(ego);
        }
      } else arrived_=-1.;
      return send(ego,{{0.,0.,rate,0.,1}});
    }
    if(distance(ego,path_[index_].pose)>1.25) return hold(ego,"outside tracking corridor");
    phase_="TRACK";
    const size_t first=std::min(index_,end_?end_-1:0);
    Motion cmd;
    if(end_==0) return hold(ego,"goal out of reach");
    if(!handling()) {
      cmd=mppi_.run(scene,ego,path_,first,end_,speed,limit_,dt);
    } else {
      // Global path follower only. Local occupancy is a stop interlock, never a docking detour.
      const auto look=relative(ego,path_[std::min(end_,first+6)].pose);
      const int dir=path_[end_].dir;
      const double delta=clamp(std::atan2(2*body.length*look.y,look.x*look.x+look.y*look.y),body.steer);
      const double u=std::min({0.28,0.7*dist,speed+0.35*dt});
      const double ds=0.12+0.2*speed+speed*speed/0.9;
      if(scene.sweep(ego,dir*ds,std::tan(delta)/body.length)) cmd={dir*u,0.,0.,delta,0};
    }
    if(std::abs(cmd.vx)<0.001 || (speed<0.01 && dist>0.15)) {
      if(blocked_<0.) blocked_=t;
      if(!handling() && t-blocked_>1.0 && settled && last && std::abs(cmd.vx)<0.01) {
        // A persistent local blockage can require a wider detour than the MPPI horizon.
        // Replan globally against the latest local window, retaining all unpassed road guides.
        const auto grid=world_, live=local_;
        const auto dest=target_;
        const auto old=path_;
        const auto begin=index_;
        pending_=generation_;
        search_=std::async(std::launch::async,[grid,live,body,ego,dest,old,begin]() {
          const Scene window{*grid,live.get(),body};
          for(size_t j=begin+45;j<old.size();j+=15) {
            if(window.gap(old[j].pose)<0.) continue;
            auto detour=HybridAStar{}.solve(window,ego,old[j].pose,true,12000,old[j].dir);
            if(detour.empty()) continue;
            detour.insert(detour.end(),old.begin()+j+1,old.end());
            return detour;
          }
          if(old.size()-begin<46 && window.gap(dest)>=0.) {
            auto path=HybridAStar{}.solve(window,ego,dest,false,12000);
            if(!path.empty()) return path;
          }
          return Path(old.begin()+std::min(begin,old.size()-2),old.end());
        });
        path_.clear();
        phase_="PLANNING";
        blocked_=-1.;
        return send(ego);
      }
    } else blocked_=-1.;
    send(ego,{cmd});
  }
public:
  Planner():Node("anlorx_four_ws_planner") {
    const auto durable=rclcpp::QoS(1).transient_local();
    limit_=declare_parameter("cruise_mps",0.7);
    static_limit_=declare_parameter("global_lethal",100);
    local_limit_=declare_parameter("local_lethal",65);
    if(!(limit_>0 && limit_<=0.85) || static_limit_<1 || static_limit_>100 ||
       local_limit_<1 || local_limit_>100) throw std::invalid_argument("invalid planner limits");
    calibrated_=declare_parameter("fork.calibrated",false);
    auto & cfg=dock_.cfg;
    cfg.mount_x=declare_parameter("fork.mount_x",cfg.mount_x);
    cfg.tip_right=declare_parameter("fork.tip_right",cfg.tip_right);
    cfg.insertion=declare_parameter("fork.insertion",cfg.insertion);
    cfg.approach=declare_parameter("fork.approach",cfg.approach);
    cfg.slide_out=declare_parameter("fork.slide_out",cfg.slide_out);
    cfg.lift=declare_parameter("fork.lift",cfg.lift);
    cfg.min_z=declare_parameter("fork.min_z",cfg.min_z);
    cfg.max_z=declare_parameter("fork.max_z",cfg.max_z);
    cfg.max_slide=declare_parameter("fork.max_slide",cfg.max_slide);
    cfg.travel_z=declare_parameter("fork.travel_z",cfg.travel_z);
    cfg.loaded_right=declare_parameter("fork.loaded_right",cfg.loaded_right);
    cfg.pallet_half_width=declare_parameter("fork.pallet_half_width",cfg.pallet_half_width);
    cfg.pallet_depth=declare_parameter("fork.pallet_depth",cfg.pallet_depth);
    cfg.timeout=declare_parameter("fork.timeout",cfg.timeout);
    if(calibrated_ && !cfg.valid(cfg.min_z)) throw std::invalid_argument("invalid fork geometry");
    plan_pub_=create_publisher<Plan>("/planning/anlorx/plan",1);
    fork_pub_=create_publisher<ForkCmd>("/vehicle/command/anlorx_fork",1);
    traj_pub_=create_publisher<Trajectory>("/planning/trajectory",1);
    path_pub_=create_publisher<nav_msgs::msg::Path>("/planning/anlorx/global_path",durable);
    listen<Task>("/planning/anlorx/active_task",durable,[this](Task::ConstSharedPtr p){accept(p);});
    listen<Map>("/map/global_costmap",durable,[this](Map::ConstSharedPtr p){readGrid(p,true);});
    listen<Map>("/perception/occupancy_grid_map/map",rclcpp::QoS(1).best_effort(),
      [this](Map::ConstSharedPtr p){readGrid(p,false);});
    listen<Trajectory>("/planning/anlorx/native_trajectory",1,[this](Trajectory::ConstSharedPtr p){
      if(!active() && task_ && !task_->header.frame_id.empty() && route_ &&
         route_->state==Route::SET && recent(p->header.stamp,0.5) &&
         rclcpp::Time(p->header.stamp)>=task_->header.stamp)
        traj_pub_->publish(*p);
    });
    listen<Task>("/perception/anlorx/pallet",1,[this](Task::ConstSharedPtr p){detection_=p;});
    listen<Mask>("/perception/anlorx/pallet_mask",rclcpp::QoS(1).best_effort(),
      [this](Mask::ConstSharedPtr p){mask_=p;});
    listen<ForkStatus>("/vehicle/status/anlorx_fork",1,[this](ForkStatus::ConstSharedPtr p){fork_=p;});
    listen<Route>("/planning/mission_planning/state",durable,[this](Route::ConstSharedPtr p){route_=p;});
    listen<Mode>("/system/operation_mode/state",durable,[this](Mode::ConstSharedPtr p){mode_=p;});
    listen<Report>("/vehicle/status/control_mode",1,[this](Report::ConstSharedPtr p){report_=p;});
    listen<Control>("/control/command/control_cmd",1,[this](Control::ConstSharedPtr p){gated_=p;});
    listen<Emergency>("/control/command/emergency_cmd",1,[this](Emergency::ConstSharedPtr p){emergency_=p;});
    listen<Wheels>("/vehicle/status/velocity_status",1,[this](Wheels::ConstSharedPtr p){wheels_=p;});
    listen<Odom>("/localization/kinematic_state",1,[this](Odom::ConstSharedPtr p){odom_=p;});
    timer_=rclcpp::create_timer(this,get_clock(),50ms,[this]() {
      try {step();} catch(const std::exception & e) {
        phase_="FAULT";detail_=e.what();
        valid_pose_=false;
        if(active()) send({});
      }
    });
  }
};
}  // namespace anlorx
int main(int argc,char ** argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<anlorx::Planner>());
  rclcpp::shutdown();
  return 0;
}
