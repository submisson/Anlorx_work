#include "fleet_bridge/inspect.hpp"
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <autoware_adapi_v1_msgs/msg/mrm_state.hpp>
#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_adapi_v1_msgs/srv/change_operation_mode.hpp>
#include <autoware_adapi_version_msgs/srv/interface_version.hpp>
#if __has_include(<autoware_adapi_v1_msgs/srv/get_vehicle_dimensions.hpp>)
#include <autoware_adapi_v1_msgs/srv/get_vehicle_dimensions.hpp>
#endif
#if __has_include(<autoware_adapi_v1_msgs/srv/get_door_layout.hpp>)
#include <autoware_adapi_v1_msgs/srv/get_door_layout.hpp>
#endif
#ifdef FLEET_LEGACY_GEAR
#include <autoware_auto_vehicle_msgs/msg/gear_report.hpp>
#else
#include <autoware_vehicle_msgs/msg/gear_report.hpp>
#endif
#include <tier4_external_api_msgs/msg/control_command_stamped.hpp>
#include <tier4_external_api_msgs/msg/gear_shift_stamped.hpp>
#include <tier4_external_api_msgs/msg/heartbeat.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/image_encodings.hpp>
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <std_msgs/msg/bool.hpp>
#include <algorithm>
#include <cmath>
#include <csignal>
#include <deque>
#include <functional>
#include <mutex>
#include <regex>
#include <set>
#include <thread>

using namespace std::chrono_literals;
namespace fleet {
using Mode=autoware_adapi_v1_msgs::msg::OperationModeState;
using Mrm=autoware_adapi_v1_msgs::msg::MrmState;
#ifdef FLEET_LEGACY_GEAR
using Gear=autoware_auto_vehicle_msgs::msg::GearReport;
#else
using Gear=autoware_vehicle_msgs::msg::GearReport;
#endif
using Control=tier4_external_api_msgs::msg::ControlCommandStamped;
using Shift=tier4_external_api_msgs::msg::GearShiftStamped;
using Beat=tier4_external_api_msgs::msg::Heartbeat;
using Stop=autoware_adapi_v1_msgs::srv::ChangeOperationMode;
using Odom=nav_msgs::msg::Odometry;
using Image=sensor_msgs::msg::CompressedImage;
using Strings=std::vector<std::string>;
template<class M> auto stamp(M &m,rclcpp::Time t,int) -> decltype(m.stamp=t,void()) {m.stamp=t;}
template<class M> auto stamp(M &m,rclcpp::Time t,long) -> decltype(m.header.stamp=t,void()) {m.header.stamp=t;}

class Bridge final : public rclcpp::Node {
public:
  Bridge() : Node("fleet_bridge") {
    auto str=[this](const char *k,const char *v){return declare_parameter<std::string>(k,v);};
    net_.car=str("vehicle_id","AV-001"); net_.host=str("server_host","fleet.local");
    net_.port=std::to_string(declare_parameter<int>("server_port",7443));
    net_.ca=str("ca_file","/etc/fleet/ca.crt"); net_.certificate=str("cert_file",""); net_.key=str("key_file","");
    files_.sources={{"pcd",str("source_pcd","")},{"osm",str("source_osm","")},{"projector",str("source_projector","")}};
    files_.pcd_root=str("pcd_save_root","/data/received/clouds"); files_.osm_root=str("osm_save_root","/data/received/lanes");
    files_.reference=str("coordinate_ref","");
    map_frame_=str("map_frame","map"); base_frame_=str("base_frame","base_link");
    enabled_=declare_parameter<bool>("remote_enabled",false);
    prefixes_=declare_parameter<Strings>("status_prefixes",{"/api/","/vehicle/status/"});
    extras_=declare_parameter<Strings>("extra_status_topics",{"/diagnostics","/autoware/state"});
    slow_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions opts;
    opts.callback_group=slow_;
    auto names=declare_parameter<Strings>("camera_names",{"front"});
    auto topics=declare_parameter<Strings>("camera_topics",{"/sensing/camera/camera0/image_rect_color/compressed"});
    auto formats=declare_parameter<Strings>("camera_formats",Strings{});
    if (topics.size()!=names.size() || topics.size()>16 || (!formats.empty() && formats.size()!=topics.size()))
      throw std::runtime_error("camera configuration");
    for (size_t i=0;i<names.size();++i) {
      auto name=names[i];
      if (!std::regex_match(name,std::regex("[A-Za-z0-9][A-Za-z0-9_-]{0,47}"))) throw std::runtime_error("invalid camera name");
      const auto format=formats.empty()?(topics[i].find("/compressed")!=std::string::npos?"compressed":"raw"):formats[i];
      auto qos=rclcpp::SensorDataQoS().keep_last(1);
      if(format=="raw") {
        subscriptions_.push_back(create_subscription<sensor_msgs::msg::Image>(topics[i],qos,
          [this,name](sensor_msgs::msg::Image::ConstSharedPtr m){
            if(!camera_due(name,m->header) || m->data.size()>(64u<<20)) return;
            try {
              auto image=cv_bridge::toCvShare(m,sensor_msgs::image_encodings::BGR8);
              publish_image(name,m->header,jpeg(image->image));
            } catch(const std::exception &e){RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Camera: %s",e.what());}
          },opts));
      } else if(format=="compressed") {
        subscriptions_.push_back(create_subscription<Image>(topics[i],qos,[this,name](Image::ConstSharedPtr m){
          if(!camera_due(name,m->header) || m->data.size()<4 || m->data.size()>(16u<<20)) return;
          try {
            if(m->data[0]==0xff && m->data[1]==0xd8 && m->data.size()<=(2u<<20))
              publish_image(name,m->header,m->data);
            else publish_image(name,m->header,jpeg(cv::imdecode(m->data,cv::IMREAD_COLOR)));
          } catch(const std::exception &e){RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Camera: %s",e.what());}
        },opts));
      } else throw std::runtime_error("camera_formats must be raw or compressed");
    }
    auto latched=rclcpp::QoS(1).reliable().transient_local();
    mode_sub_=create_subscription<Mode>("/api/operation_mode/state",latched,[this](Mode::ConstSharedPtr m){
      std::lock_guard<std::mutex> g(mu_); mode_=m->mode; remote_=mode_==Mode::REMOTE && m->is_autoware_control_enabled && !m->is_in_transition;
    });
    mrm_sub_=create_subscription<Mrm>("/api/fail_safe/mrm_state",latched,[this](Mrm::ConstSharedPtr m){
      std::lock_guard<std::mutex> g(mu_); normal_=m->state==Mrm::NORMAL;
    });
    subscriptions_.push_back(create_subscription<std_msgs::msg::Bool>(str("permit_topic","/fleet/local_remote_permit"),rclcpp::SensorDataQoS().keep_last(1),
      [this](std_msgs::msg::Bool::ConstSharedPtr m){std::lock_guard<std::mutex> g(mu_); permit_=m->data; permit_at_=Clock::now();}));
    subscriptions_.push_back(create_subscription<Gear>(str("gear_report_topic","/vehicle/status/gear_status"),rclcpp::SensorDataQoS().keep_last(1),
      [this](Gear::ConstSharedPtr m){std::lock_guard<std::mutex> g(mu_); drive_gear_=m->report==Gear::DRIVE; gear_at_=Clock::now();}));
    subscriptions_.push_back(create_subscription<Odom>(str("odometry_topic","/localization/kinematic_state"),rclcpp::SensorDataQoS().keep_last(1),
      [this](Odom::ConstSharedPtr m){
        auto pos=m->pose.pose.position; auto q=m->pose.pose.orientation; auto speed=m->twist.twist.linear.x;
        const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
        double lag=(now()-rclcpp::Time(m->header.stamp,get_clock()->get_clock_type())).seconds();
        bool valid=std::isfinite(pos.x)&&std::isfinite(pos.y)&&std::isfinite(pos.z)&&std::isfinite(speed)&&
                   norm>.9&&norm<1.1&&m->header.frame_id==map_frame_&&m->child_frame_id==base_frame_&&lag>=-.1&&lag<.5;
        std::lock_guard<std::mutex> g(mu_);
        if (!valid) {pose_=nullptr;return;}
        speed_=speed; odom_at_=Clock::now();
        pose_={{"x",pos.x},{"y",pos.y},{"z",pos.z},{"qx",q.x},{"qy",q.y},{"qz",q.z},{"qw",q.w},
               {"speed",speed},{"frame",m->header.frame_id},{"stamp",rclcpp::Time(m->header.stamp).seconds()}};
      }));
    control_=create_publisher<Control>(str("remote_control_topic","/api/external/set/command/remote/control"),1);
    heart_=create_publisher<Beat>(str("remote_heartbeat_topic","/api/external/set/command/remote/heartbeat"),1);
    shift_=create_publisher<Shift>(str("remote_gear_topic","/api/external/set/command/remote/shift"),1);
    stop_=create_client<Stop>("/api/operation_mode/change_to_stop");
    add_read<autoware_adapi_version_msgs::srv::InterfaceVersion>("/api/interface/version","autoware_adapi_version_msgs/srv/InterfaceVersion");
#if __has_include(<autoware_adapi_v1_msgs/srv/get_vehicle_dimensions.hpp>)
    add_read<autoware_adapi_v1_msgs::srv::GetVehicleDimensions>("/api/vehicle/dimensions","autoware_adapi_v1_msgs/srv/GetVehicleDimensions");
#endif
#if __has_include(<autoware_adapi_v1_msgs/srv/get_door_layout.hpp>)
    add_read<autoware_adapi_v1_msgs::srv::GetDoorLayout>("/api/vehicle/doors/layout","autoware_adapi_v1_msgs/srv/GetDoorLayout");
#endif
    sample_timer_=create_wall_timer(350ms,[this]{
      auto batch=std::move(samples_); samples_.clear();
      for(auto &item:batch) item.second();
    },slow_);
    graph_timer_=create_wall_timer(3s,[this]{discover();},slow_);
    service_timer_=create_wall_timer(5s,[this]{for (auto &read:readers_) read();},slow_);
    guard_timer_=create_wall_timer(50ms,[this]{actuate();});
    for (auto name:{"live","data","maps"}) workers_.emplace_back([this,name]{channel(name);});
  }
  ~Bridge() override {running_=false; for(auto &w:workers_) if(w.joinable()) w.join();}
private:
  Network net_; Files files_;
  std::string map_frame_,base_frame_,key_,lease_id_;
  Strings prefixes_,extras_;
  bool enabled_=false,remote_=false,normal_=false,permit_=false,drive_gear_=false,applied_=false;
  int mode_=0; int64_t seq_=0,ack_=0;
  double speed_=0,steer_=0,throttle_=0;
  Clock::time_point permit_at_{},gear_at_{},odom_at_{},deadline_{},brake_until_{};
  Json pose_=nullptr;
  std::mutex mu_,data_mu_; std::atomic_bool running_{true};
  std::vector<std::thread> workers_;
  std::map<std::string,std::string> latest_;
  std::set<std::string> pending_;
  std::deque<std::string> queue_;
  std::map<std::string,Clock::time_point> last_camera_;
  std::map<std::string,std::function<void()>> samples_;
  std::map<std::string,rclcpp::GenericSubscription::SharedPtr> generic_;
  std::map<std::string,std::string> signatures_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  std::vector<std::function<void()>> readers_;
  rclcpp::CallbackGroup::SharedPtr slow_;
  rclcpp::TimerBase::SharedPtr graph_timer_,sample_timer_,service_timer_,guard_timer_;
  rclcpp::Subscription<Mode>::SharedPtr mode_sub_;
  rclcpp::Subscription<Mrm>::SharedPtr mrm_sub_;
  rclcpp::Publisher<Control>::SharedPtr control_; rclcpp::Publisher<Beat>::SharedPtr heart_;
  rclcpp::Publisher<Shift>::SharedPtr shift_; rclcpp::Client<Stop>::SharedPtr stop_;

  bool camera_due(const std::string &name,const std_msgs::msg::Header &header) {
    auto tick=Clock::now();
    double lag=(now()-rclcpp::Time(header.stamp,get_clock()->get_clock_type())).seconds();
    if(lag<-.1 || lag>1. || tick-last_camera_[name]<200ms) return false;
    last_camera_[name]=tick; return true;
  }
  static std::vector<uint8_t> jpeg(const cv::Mat &input) {
    if(input.empty()) return {};
    cv::Mat image=input;
    if(image.cols>960) cv::resize(input,image,cv::Size(),960./input.cols,960./input.cols,cv::INTER_AREA);
    std::vector<uint8_t> bytes;
    cv::imencode(".jpg",image,bytes,{cv::IMWRITE_JPEG_QUALITY,78}); return bytes;
  }
  void publish_image(const std::string &name,const std_msgs::msg::Header &header,const std::vector<uint8_t> &bytes) {
    if(bytes.size()<4 || bytes.size()>(2u<<20)) return;
    auto ts=rclcpp::Time(header.stamp,get_clock()->get_clock_type());
    double lag=(now()-ts).seconds();
    if(lag<-.1 || lag>1.) return;
    post("image:"+name,{{"op","image"},{"name",name},{"source_ms",ts.nanoseconds()/1000000},
         {"captured_wall_ms",wall_ms()-static_cast<int64_t>(1000*std::max(0.,lag))},{"jpeg",base64(bytes.data(),bytes.size())}});
  }
  void post(const std::string &key,Json msg) {
    auto bytes=msg.dump(-1,' ',false,Json::error_handler_t::replace);
    if(bytes.size()>(3u<<20) && msg.value("op","")=="field") {
      msg["value"]=nullptr; msg["error"]="展开后超过 3 MiB，保留接口和类型"; bytes=msg.dump();
    }
    std::lock_guard<std::mutex> lock(data_mu_); latest_[key]=std::move(bytes);
    if(pending_.insert(key).second) queue_.push_back(key);
  }
  template<class S> void add_read(const std::string &name,const std::string &type) {
    auto client=create_client<S>(name,rmw_qos_profile_services_default,slow_);
    readers_.push_back([this,client,name,type]{
      client->prune_pending_requests();
      if(!client->service_is_ready()) return;
      auto cb=[this,name,type](typename rclcpp::Client<S>::SharedFuture future){
        try {post(name,{{"op","field"},{"name",name},{"type",type},{"source_ms",wall_ms()},{"value",to_yaml(*future.get())}});}
        catch(const std::exception &e){post(name,{{"op","field"},{"name",name},{"type",type},{"error",e.what()}});}
      };
      client->async_send_request(std::make_shared<typename S::Request>(),cb);
    });
  }
  void discover() {
    Json topics=Json::object(),services=Json::object();
    for(auto &[name,types]:get_service_names_and_types()) if(name.rfind("/api/",0)==0) services[name]=types;
    std::set<std::string> found;
    for(auto &[name,types]:get_topic_names_and_types()) {
      bool include=std::find(extras_.begin(),extras_.end(),name)!=extras_.end() ||
        std::any_of(prefixes_.begin(),prefixes_.end(),[&](auto &p){return name.rfind(p,0)==0;});
      if(!include || types.empty()) continue;
      topics[name]=types;
      if(name==control_->get_topic_name() || name==shift_->get_topic_name() || name==heart_->get_topic_name()) continue;
      auto pubs=get_publishers_info_by_topic(name);
      if(pubs.empty()) continue;
      found.insert(name);
      bool latched=std::all_of(pubs.begin(),pubs.end(),[](auto &i){return i.qos_profile().durability()==rclcpp::DurabilityPolicy::TransientLocal;});
      auto type=types.front(); auto sig=type+(latched?"#T":"#V");
      if(signatures_[name]==sig && generic_.count(name)) continue;
      try {
        auto dec=std::make_shared<Decoder>(type);
        auto qos=rclcpp::QoS(1).best_effort(); if(latched) qos.transient_local();
        rclcpp::SubscriptionOptions opts; opts.callback_group=slow_;
        generic_[name]=create_generic_subscription(name,type,qos,[this,dec,name,type](std::shared_ptr<rclcpp::SerializedMessage> m){
          auto received=wall_ms();
          samples_[name]=[this,dec,name,type,m=std::move(m),received]{
            Json field={{"op","field"},{"name",name},{"type",type},{"source_ms",received}};
            try {field["value"]=dec->decode(*m);} catch(const std::exception &e){field["error"]=e.what();}
            post(name,std::move(field));
          };
        },opts);
        signatures_[name]=sig;
      } catch(const std::exception &e){post(name,{{"op","field"},{"name",name},{"type",type},{"error",e.what()}});}
    }
    for(auto it=generic_.begin();it!=generic_.end();) {
      if(!found.count(it->first)) it=generic_.erase(it); else ++it;
    }
    post("@graph",{{"op","graph"},{"topics",topics},{"services",services}});
  }
  std::string interlock(Clock::time_point t) const {
    if(!enabled_) return "车端未启用遥控";
    if(t<brake_until_) return "等待上一轮停车结束";
    if(!permit_ || t-permit_at_>500ms) return "等待车端本地许可";
    if(!remote_ || !mode_sub_->get_publisher_count()) return "Autoware 未处于已接管的 REMOTE 模式";
    if(!normal_ || !mrm_sub_->get_publisher_count()) return "MRM 未就绪";
    if(pose_.is_null() || t-odom_at_>400ms) return "定位或速度过期";
    if(!drive_gear_ || t-gear_at_>500ms) return "等待车辆前进挡反馈";
    if(speed_<-.05 || speed_>1.) return "超出低速遥控范围";
    if(!control_->get_subscription_count() || !heart_->get_subscription_count() || !shift_->get_subscription_count())
      return "外部指令选择器未连接";
    return {};
  }
  void actuate() {
    std::lock_guard<std::mutex> g(mu_);
    auto t=Clock::now();
    bool drive=t<deadline_ && interlock(t).empty();
    if(applied_ && !drive) {
      deadline_={}; brake_until_=t+800ms;
      if(remote_ && stop_->service_is_ready()) {
        stop_->prune_pending_requests();
        stop_->async_send_request(std::make_shared<Stop::Request>());
      }
    }
    applied_=drive;
    if(!remote_ || (!drive && t>=brake_until_)) return;
    Control c; stamp(c,now(),0);
    c.control.steering_angle=drive?steer_:0.; c.control.steering_angle_velocity=0.35;
    c.control.throttle=drive && speed_<.8?throttle_:0.;
    c.control.brake=!drive?.5:(speed_>=.8?.18:0.);
    control_->publish(c);
    if(drive) {
      Shift sh; stamp(sh,now(),0); sh.gear_shift.data=decltype(sh.gear_shift)::DRIVE; shift_->publish(sh);
      Beat b; stamp(b,now(),0); heart_->publish(b); ack_=seq_;
    }
  }
  void live(Tls &s) {
    {std::lock_guard<std::mutex> g(mu_); seq_=0; lease_id_.clear(); deadline_={};}
    while(running_) {
      auto start=Clock::now(); Json out;
      {
        std::lock_guard<std::mutex> g(mu_); auto why=interlock(start); Json pose=pose_;
        if(!pose.is_null()) pose["age"]=std::chrono::duration<double>(start-odom_at_).count();
        out={{"op","tick"},{"pose",pose},{"map_key",key_},{"reference",files_.reference},{"mode",mode_},{"ready",why.empty()},
             {"reason",why},{"ack",ack_},{"applied",applied_}};
      }
      send(s,out); auto c=recv(s);
      {
        std::lock_guard<std::mutex> g(mu_); auto t=Clock::now();
        auto remaining=c.value("expires",int64_t(0))-wall_ms();
        if(c.value("action","idle")!="drive" || remaining<=0 || remaining>500 || t-start>250ms || !interlock(t).empty()) {
          deadline_={};
        } else {
          auto seq=c.at("seq").get<int64_t>(); auto lease=c.at("lease").get<std::string>();
          double throttle=c.at("throttle"),steer=c.at("steer");
          if(lease!=lease_id_) {seq_=0; lease_id_=lease;}
          if(seq>seq_ && std::isfinite(throttle) && std::isfinite(steer) && throttle>=0 && throttle<=.12 && std::abs(steer)<=.25) {
            seq_=seq; throttle_=throttle; steer_=steer;
            deadline_=t+std::chrono::milliseconds(std::min<int64_t>(remaining,320));
          }
        }
      }
      std::this_thread::sleep_until(start+70ms);
    }
  }
  void data(Tls &s) {
    {
      std::lock_guard<std::mutex> g(data_mu_);
      for(const auto &[k,_]:latest_) if(k.rfind("image:",0)!=0 && pending_.insert(k).second) queue_.push_back(k);
    }
    auto ping_at=Clock::now();
    while(running_) {
      std::string payload;
      {
        std::lock_guard<std::mutex> g(data_mu_);
        if(!queue_.empty()) {auto k=queue_.front(); queue_.pop_front(); pending_.erase(k); payload=latest_.at(k);}
      }
      if(payload.empty() && Clock::now()-ping_at<5s) {std::this_thread::sleep_for(12ms);continue;}
      if(payload.empty()) payload=R"({"op":"ping"})";
      s.send_frame(payload); recv(s); ping_at=Clock::now();
    }
  }
  void channel(const std::string &name) {
    bool key_known=false;
    while(running_) {
      try {
        if(name=="maps" && !key_known) {
          try {
            auto k=fingerprint(manifest(files_,running_));
            std::lock_guard<std::mutex> g(mu_); key_=k; key_known=true;
          } catch(const std::exception &e){RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),30000,"Active map: %s",e.what());}
        }
        Tls s(net_,running_);
        send(s,{{"v",1},{"car",net_.car},{"channel",name}});
        auto reply=recv(s);
        if(name=="maps") {
          try { map_job(s,files_,reply,running_); }
          catch(const std::exception &e) {try{send(s,{{"op","error"},{"message",e.what()}});}catch(...){} throw;}
        } else if(reply.at("op")=="welcome") {
          if(name=="live") live(s); else data(s);
        }
      } catch(const std::exception &e){
        if(name=="live") {std::lock_guard<std::mutex> g(mu_); deadline_={};}
        if(running_) RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"%s: %s",name.c_str(),e.what());
      }
      for(int i=0;i<20 && running_;++i) std::this_thread::sleep_for(100ms);
    }
  }
};
}
int main(int argc,char **argv) {
  std::signal(SIGPIPE,SIG_IGN);
  rclcpp::init(argc,argv);
  auto node=std::make_shared<fleet::Bridge>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),3);
  executor.add_node(node); executor.spin(); executor.remove_node(node); node.reset();
  rclcpp::shutdown();
  return 0;
}
