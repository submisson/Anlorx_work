#include "core.hpp"
#include "latest.hpp"
#include "preview.hpp"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <iomanip>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <rmw/rmw.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <yaml-cpp/yaml.h>

namespace mid360 {
using Cloud=sensor_msgs::msg::PointCloud2;
using Ptr=Cloud::ConstSharedPtr;
using Topics=std::vector<std::string>;
using Clock=std::chrono::steady_clock;
using namespace std::chrono_literals;

static int64_t steady_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

static int64_t stamp(const Ptr &p) {
  const auto &s=p->header.stamp;
  return int64_t(s.sec)*1000000000LL+s.nanosec;
}

static int64_t duration_ns(double seconds,const char *name,bool allow_zero) {
  const auto ns=seconds*1e9;
  if(!std::isfinite(ns) || ns<0 || ns>=double(INT64_MAX) ||
     (ns<1 && (!allow_zero || seconds!=0)))
    throw std::invalid_argument(std::string("Invalid ")+name);
  return static_cast<int64_t>(ns);
}

static rclcpp::SubscriptionOptions tf_subscription_options() {
  rclcpp::SubscriptionOptions options;
  // Keep the latched /tf_static subscription on DDS even with cloud IPC on.
  options.use_intra_process_comm=rclcpp::IntraProcessSetting::Disable;
  return options;
}

Box load_box(const std::string &path) {
  auto params=YAML::LoadFile(path)["/**"]["ros__parameters"];
  Box b;
  for(int i=0;i<3;++i) {
    std::string axis(1,"xyz"[i]);
    b.lo[i]=params["min_"+axis].as<double>();
    b.hi[i]=params["max_"+axis].as<double>();
    if(!std::isfinite(b.lo[i]) || !std::isfinite(b.hi[i]) || b.lo[i]>b.hi[i])
      throw std::invalid_argument("Invalid bounds in "+path);
  }
  return b;
}

class Merger final : public rclcpp::Node {
  using Matcher=Sync<Ptr>;
  struct InputStats {
    uint64_t received=0,bad_stamp=0,out_of_order=0;
    std::optional<int64_t> last_stamp;
    int64_t youngest_age=INT64_MAX,oldest_age=INT64_MIN;
  };
  struct Output {
    std::unique_ptr<Cloud> cloud;
    int64_t oldest_rx,oldest_stamp,newest_stamp;
  };

  tf2_ros::Buffer buffer;
  tf2_ros::TransformListener listener;
  std::vector<Box> boxes;
  OutputFormat format=OutputFormat::XYZI;
  int64_t max_queue_age;
  int64_t max_stamp_age;
  double expected_rate_hz=0.0;
  bool log_rates=false;
  int64_t report_start=0;
  std::optional<Matcher> sync;
  std::mutex sync_mutex;
  std::condition_variable sync_cv;
  bool changed=false,stopping=false;
  rclcpp::Publisher<Cloud>::SharedPtr pub;
  struct Branch {
    rclcpp::Publisher<Cloud>::SharedPtr publisher;
    Latest<Output> queue;
    std::thread thread;
    std::atomic<uint64_t> sent{0},expired{0},errors{0},late{0};
    std::atomic<int64_t> max_publish_ns{0};
  };
  Branch perception,preview;
  uint32_t preview_limit=0;
  std::vector<rclcpp::Subscription<Cloud>::SharedPtr> inputs;
  rclcpp::CallbackGroup::SharedPtr rx_group;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> rx_executor;
  std::atomic<bool> quit{false};
  std::mutex stats_mutex;
  std::set<std::string> incompatible;
  rclcpp::TimerBase::SharedPtr status_timer;
  std::array<InputStats,Matcher::stream_count> input_stats{};
  Latest<Output> pending;
  std::atomic<uint64_t> built{0},published{0},expired{0},failed{0},late{0};
  std::atomic<int64_t> max_work_ns{0};
  std::atomic<int64_t> max_group_span_ns{0},max_output_age_ns{0},max_publish_ns{0};
  std::atomic<int64_t> max_return_age_ns{0},max_gap_ns{0};
  std::thread receiver,worker,sender;

  static void record_max(std::atomic<int64_t> &slot,int64_t value) {
    auto old=slot.load();
    while(value>old && !slot.compare_exchange_weak(old,value)) {}
  }

  bool stamp_is_fresh(int64_t ns,int64_t now) const {
    // The lower bound rejects stale acquisition stamps and the upper bound
    // catches a sensor clock running ahead of the ROS clock.
    return max_stamp_age==0 || (now-ns<max_stamp_age && ns-now<max_stamp_age);
  }

  bool group_is_fresh(const Matcher::Group &group) {
    if(steady_ns()-group.oldest_rx>max_queue_age) return false;
    if(max_stamp_age==0) return true;
    const auto now=get_clock()->now().nanoseconds();
    return stamp_is_fresh(group.oldest_stamp,now) &&
           stamp_is_fresh(stamp(group.messages[group.newest_index]),now);
  }

  void receive(size_t i,Ptr msg) {
    const auto ns=stamp(msg);
    const auto now=get_clock()->now().nanoseconds();
    std::lock_guard<std::mutex> stats_guard(stats_mutex);
    auto &stats=input_stats[i];
    ++stats.received;
    stats.last_stamp=ns;
    const auto age=now-ns;
    stats.youngest_age=std::min(stats.youngest_age,age);
    stats.oldest_age=std::max(stats.oldest_age,age);
    if(msg->header.stamp.nanosec>=1000000000U ||
       !stamp_is_fresh(ns,now)) {
      ++stats.bad_stamp;
      return;
    }
    const auto rx=steady_ns();
    {
      std::lock_guard<std::mutex> lock(sync_mutex);
      if(!sync->push(i,ns,rx,std::move(msg))) {
        ++stats.out_of_order;
        return;
      }
      changed=true;
    }
    sync_cv.notify_one();
  }

  void build_group(const Matcher::Group &group) {
    std::array<Pose,Matcher::stream_count> poses;
    uint64_t points=0;
    for(size_t i=0;i<group.messages.size();++i) {
      const auto &msg=group.messages[i];
      const auto &src=msg->header.frame_id;
      if(src.empty()) throw std::runtime_error("Empty frame_id");
      // Fixed extrinsics. Resolve all TFs before walking the point clouds.
      if(src!="base_link")
        poses[i]=Pose(buffer.lookupTransform("base_link",src,tf2::TimePointZero).transform);
      const auto count=uint64_t(msg->width)*msg->height;
      if(count>UINT32_MAX/point_bytes-points)
        throw std::runtime_error("Output row too large");
      points+=count;
    }
    auto out=std::make_unique<Cloud>();
    out->header.frame_id="base_link";
    out->header.stamp=group.messages[group.newest_index]->header.stamp;
    out->data.reserve(static_cast<size_t>(points)*point_bytes);
    for(size_t i=0;i<group.messages.size();++i)
      append(*group.messages[i],poses[i],boxes,out->data,format);
    set_output_layout(*out,format);
    if(!group_is_fresh(group)) {
      ++expired;
      return;
    }
    const auto newest=stamp(group.messages[group.newest_index]);
    // Keep the full-resolution public, IPC and RViz paths independent.
    // A blocked DDS writer may only replace its own pending frame.
    if(perception.publisher) {
      perception.queue.put(Output{std::make_unique<Cloud>(*out),group.oldest_rx,
                                  group.oldest_stamp,newest});
    }
    if(preview.publisher && preview.publisher->get_subscription_count()>0) {
      auto small=std::make_unique<Cloud>();
      make_preview(*out,*small,preview_limit);
      preview.queue.put(Output{std::move(small),group.oldest_rx,group.oldest_stamp,newest});
    }
    ++built;
    pending.put(Output{std::move(out),group.oldest_rx,group.oldest_stamp,newest});
  }

  bool output_is_fresh(const Output &frame,int64_t now) const {
    return steady_ns()-frame.oldest_rx<=max_queue_age &&
           stamp_is_fresh(frame.oldest_stamp,now) && stamp_is_fresh(frame.newest_stamp,now);
  }

  void send_branch(Branch &branch) {
    const auto context=get_node_base_interface()->get_context();
    while(auto frame=branch.queue.take()) {
      if(quit || !rclcpp::ok(context)) return;
      try {
        if(!output_is_fresh(*frame,get_clock()->now().nanoseconds())) {
          ++branch.expired;
          continue;
        }
        const auto start=steady_ns();
        branch.publisher->publish(std::move(frame->cloud));
        record_max(branch.max_publish_ns,steady_ns()-start);
        if(!stamp_is_fresh(frame->oldest_stamp,get_clock()->now().nanoseconds())) ++branch.late;
        ++branch.sent;
      } catch(const std::exception &e) {
        ++branch.errors;
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Publish failed on %s: %s",
          branch.publisher->get_topic_name(),e.what());
      }
    }
  }

  void run_sender() {
    int64_t previous=0;
    while(auto frame=pending.take()) {
      if(quit || !rclcpp::ok(get_node_base_interface()->get_context())) return;
      try {
        const auto now=get_clock()->now().nanoseconds();
        if(!output_is_fresh(*frame,now)) {
          ++expired;
          continue;
        }
        record_max(max_output_age_ns,now-frame->newest_stamp);
        const auto start=steady_ns();
        pub->publish(std::move(frame->cloud));
        const auto end=steady_ns();
        const auto returned=get_clock()->now().nanoseconds();
        record_max(max_publish_ns,end-start);
        record_max(max_return_age_ns,returned-frame->newest_stamp);
        record_max(max_group_span_ns,frame->newest_stamp-frame->oldest_stamp);
        if(previous) record_max(max_gap_ns,end-previous);
        previous=end;
        if(!stamp_is_fresh(frame->oldest_stamp,returned)) ++late;
        ++published;
      } catch(const std::exception &e) {
        ++failed;
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Cloud publish failed: %s",e.what());
      }
    }
  }

  void run_receiver() {
    const auto context=get_node_base_interface()->get_context();
    try {
      while(!quit && rclcpp::ok(context))
        rx_executor->spin_once(50ms);
    } catch(const std::exception &e) {
      if(!quit && rclcpp::ok(context))
        RCLCPP_ERROR(get_logger(),"LiDAR receive executor failed: %s",e.what());
    }
  }

  void stop_threads() {
    quit=true;
    pending.close();
    perception.queue.close();
    preview.queue.close();
    {
      std::lock_guard<std::mutex> lock(sync_mutex);
      stopping=true;
    }
    sync_cv.notify_one();
    if(receiver.joinable()) receiver.join();
    if(worker.joinable()) worker.join();
    if(sender.joinable()) sender.join();
    if(perception.thread.joinable()) perception.thread.join();
    if(preview.thread.joinable()) preview.thread.join();
  }

  void run_worker() {
    for(;;) {
      std::optional<Matcher::Group> group;
      {
        std::unique_lock<std::mutex> lock(sync_mutex);
        sync_cv.wait(lock,[this]{return stopping || changed;});
        if(stopping) return;
        changed=false;
        group=sync->take_latest(steady_ns());
      }
      if(!group) continue;
      const auto start=steady_ns();
      try {
        if(!group_is_fresh(*group)) {
          ++expired;
          continue;
        }
        build_group(*group);
      } catch(const std::exception &e) {
        ++failed;
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Dropped group: %s",e.what());
      }
      record_max(max_work_ns,steady_ns()-start);
    }
  }

  void report() {
    decltype(input_stats) stats{};
    int64_t end;
    {
      std::lock_guard<std::mutex> guard(stats_mutex);
      end=steady_ns();
      stats=std::exchange(input_stats,decltype(input_stats){});
    }
    const auto interval=static_cast<double>(end-report_start)/1e9;
    report_start=end;
    const auto ready=built.exchange(0);
    const auto replaced=pending.take_replaced();
    const auto returned_late=late.exchange(0);
    const auto count=published.exchange(0);
    const auto old=expired.exchange(0);
    const auto errors=failed.exchange(0);
    const auto work_ms=static_cast<double>(max_work_ns.exchange(0))/1e6;
    const auto publish_ms=static_cast<double>(max_publish_ns.exchange(0))/1e6;
    const auto group_span_ms=static_cast<double>(max_group_span_ns.exchange(0))/1e6;
    const auto output_age_ms=static_cast<double>(max_output_age_ns.exchange(0))/1e6;
    Matcher::Drops drops;
    {
      std::lock_guard<std::mutex> lock(sync_mutex);
      drops=sync->take_drops();
    }
    uint64_t bad=0,disordered=0;
    std::ostringstream rx,rejected,ages,rates;
    rates << std::fixed << std::setprecision(2);
    for(size_t i=0;i<stats.size();++i) {
      const auto &s=stats[i];
      if(i) {rx << ','; rejected << ','; ages << ','; rates << ',';}
      rx << s.received;
      rates << s.received/interval;
      rejected << s.bad_stamp;
      if(s.received) ages << static_cast<double>(s.youngest_age)/1e6
                         << ".." << static_cast<double>(s.oldest_age)/1e6;
      else ages << "n/a";
      bad+=s.bad_stamp;
      disordered+=s.out_of_order;
    }
    std::optional<double> span_ms;
    if(std::all_of(stats.begin(),stats.end(),[](const auto &s){return s.last_stamp.has_value();})) {
      const auto [lo,hi]=std::minmax_element(stats.begin(),stats.end(),
        [](const auto &a,const auto &b){return *a.last_stamp<*b.last_stamp;});
      span_ms=static_cast<double>(*hi->last_stamp-*lo->last_stamp)/1e6;
    }
    std::ostringstream summary;
    const double output_hz=count/interval;
    summary << std::fixed << std::setprecision(2)
            << "LiDAR rates: input_hz=[" << rates.str() << "] output_hz=" << output_hz
            << " built_hz=" << ready/interval << " published=" << count << " received=[" << rx.str()
            << "] invalid_or_stale_stamp=[" << rejected.str() << "] header_age_ms=["
            << ages.str() << "] out_of_order_or_duplicate="
            << disordered << " expired_groups=" << old << " failed_groups=" << errors
            << " queue_overflow=" << drops.overflow << " expired_inputs=" << drops.expired
            << " superseded_inputs=" << drops.superseded
            << " replaced_outputs=" << replaced << " late_returns=" << returned_late
            << " max_build_ms=" << work_ms << " max_publish_ms=" << publish_ms
            << " max_return_age_ms=" << max_return_age_ns.exchange(0)/1e6
            << " max_return_gap_ms=" << max_gap_ns.exchange(0)/1e6
            << " max_group_span_ms=" << group_span_ms
            << " max_output_age_ms=" << output_age_ms << " latest_input_span_ms=";
    if(span_ms) summary << *span_ms;
    else summary << "n/a";
    bool branch_warning=false;
    auto append_branch=[&](Branch &branch,const char *label,bool required) {
      if(!branch.publisher) return;
      const auto n=branch.sent.exchange(0);
      const auto lost=branch.queue.take_replaced()+branch.expired.exchange(0)+branch.errors.exchange(0);
      const auto over=branch.late.exchange(0);
      const auto ipc=branch.publisher->get_intra_process_subscription_count();
      const auto subscribers=branch.publisher->get_subscription_count();
      summary << " " << label << "_hz=" << n/interval << " " << label << "_drops=" << lost
              << " " << label << "_late=" << over << " " << label << "_max_ms="
              << branch.max_publish_ns.exchange(0)/1e6 << " " << label << "_readers="
              << subscribers << " " << label << "_ipc=" << ipc;
      if(required && (!ipc || lost || over || n/interval<0.95*expected_rate_hz)) branch_warning=true;
    };
    append_branch(perception,"perception_feed",true);
    append_branch(preview,"preview",false);
    summary << " output_readers=" << pub->get_subscription_count()
            << " output_ipc=" << pub->get_intra_process_subscription_count();
    if(branch_warning || count==0 || bad || old || errors || replaced || returned_late || work_ms>100.0 || publish_ms>100.0 ||
       (expected_rate_hz>0.0 && output_hz<0.95*expected_rate_hz))
      RCLCPP_WARN(get_logger(),"%s",summary.str().c_str());
    else if(log_rates)
      RCLCPP_INFO(get_logger(),"%s",summary.str().c_str());
    else
      RCLCPP_DEBUG(get_logger(),"%s",summary.str().c_str());
    // Graph queries stay off the receive and processing threads.
    try {
      std::set<std::string> names;
      for(const auto &info : get_subscriptions_info_by_topic(pub->get_topic_name())) {
        if(info.qos_profile().get_rmw_qos_profile().reliability!=RMW_QOS_POLICY_RELIABILITY_RELIABLE)
          continue;
        const auto ns=info.node_namespace();
        const auto name=ns+(ns=="/" ? "" : "/")+info.node_name();
        names.insert(name);
        if(!incompatible.count(name))
          RCLCPP_WARN(get_logger(),"Reliable reader %s cannot receive Best Effort %s",
            name.c_str(),pub->get_topic_name());
      }
      incompatible=std::move(names);
    } catch(const std::exception &e) {
      RCLCPP_DEBUG(get_logger(),"Graph query failed: %s",e.what());
    }
  }

public:
  explicit Merger(const rclcpp::NodeOptions &options=rclcpp::NodeOptions())
  : Node("mid360_cloud_merger",options),buffer(get_clock()),
    listener(buffer,this,true,tf2_ros::DynamicListenerQoS(),tf2_ros::StaticListenerQoS(),
      tf_subscription_options(),tf_subscription_options()) {
    Topics defaults;
    for(int i=1;i<=5;++i)
      defaults.push_back("/sensing/lidar/l"+std::to_string(i)+"/pointcloud_before_sync");
    auto topics=declare_parameter<Topics>("input_topics",defaults);
    if(topics.size()!=5 || std::set<std::string>(topics.begin(),topics.end()).size()!=5)
      throw std::invalid_argument("Expected five distinct input topics");
    if(declare_parameter<std::string>("output_frame","base_link")!="base_link")
      throw std::invalid_argument("Crop boxes require base_link");
    const auto output_format=declare_parameter<std::string>("output_format","xyzi");
    if(output_format=="xyzirc") format=OutputFormat::XYZIRC;
    else if(output_format!="xyzi") throw std::invalid_argument("output_format must be xyzi or xyzirc");
    const auto tolerance=duration_ns(declare_parameter<double>("sync_tolerance_sec",0.075),
      "sync_tolerance_sec",true);
    max_queue_age=duration_ns(declare_parameter<double>("max_queue_age_sec",0.25),
      "max_queue_age_sec",false);
    max_stamp_age=duration_ns(declare_parameter<double>("max_stamp_age_sec",0.0),
      "max_stamp_age_sec",true);
    expected_rate_hz=declare_parameter<double>("expected_rate_hz",0.0);
    log_rates=declare_parameter<bool>("log_rates",false);
    if(!std::isfinite(expected_rate_hz) || expected_rate_hz<0)
      throw std::invalid_argument("Invalid expected_rate_hz");
    const auto depth=declare_parameter<int64_t>("queue_size",3);
    const auto dds_depth=declare_parameter<int64_t>("input_qos_depth",2);
    if(depth<1 || dds_depth<1)
      throw std::invalid_argument("queue_size and input_qos_depth must be positive");
    sync.emplace(static_cast<size_t>(depth),tolerance,max_queue_age);
    for(auto key:{"crop_box_filter_self_param_path","crop_box_filter_mirror_param_path"}) {
      auto path=declare_parameter<std::string>(key,"");
      if(!path.empty()) boxes.push_back(load_box(path));
    }
    auto output=declare_parameter<std::string>("output_topic","/sensing/lidar/concatenated/pointcloud");
    auto input_qos=rclcpp::SensorDataQoS();
    input_qos.keep_last(static_cast<size_t>(dds_depth));
    auto output_qos=rclcpp::SensorDataQoS();
    output_qos.keep_last(1);
    pub=create_publisher<Cloud>(output,output_qos);
    const auto feed=declare_parameter<std::string>("perception_topic","");
    const auto display=declare_parameter<std::string>("preview_topic","");
    const auto limit=declare_parameter<int64_t>("preview_max_points",16000);
    if(limit<1 || limit>UINT32_MAX) throw std::invalid_argument("Invalid preview_max_points");
    preview_limit=static_cast<uint32_t>(limit);
    std::set<std::string> destinations{pub->get_topic_name()};
    auto add_branch=[&](Branch &branch,const std::string &topic) {
      if(topic.empty()) return;
      branch.publisher=create_publisher<Cloud>(topic,output_qos);
      if(!destinations.insert(branch.publisher->get_topic_name()).second)
        throw std::invalid_argument("Output topics must be distinct");
    };
    add_branch(perception,feed);
    add_branch(preview,display);
    // Exclude the cloud callbacks from the container's executor. In a shared
    // Autoware process its perception callbacks can run longer than one scan.
    rx_group=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group=rx_group;
    for(size_t i=0;i<Matcher::stream_count;++i) {
      inputs.push_back(create_subscription<Cloud>(topics[i],input_qos,
        [this,i](Ptr msg){receive(i,std::move(msg));},sub_options));
    }
    rclcpp::ExecutorOptions exec_options;
    exec_options.context=get_node_base_interface()->get_context();
    rx_executor=std::make_unique<rclcpp::executors::SingleThreadedExecutor>(exec_options);
    rx_executor->add_callback_group(rx_group,get_node_base_interface());
    report_start=steady_ns();
    status_timer=create_wall_timer(5s,[this]{report();});
    RCLCPP_INFO(get_logger(),
      "Waiting for five lidar streams and fixed TFs, publishing %s on %s (sync window %.1f ms, IPC=%s)",
      output_format.c_str(),output.c_str(),static_cast<double>(tolerance)/1e6,
      options.use_intra_process_comms()?"on":"off");
    const auto uri=std::getenv("CYCLONEDDS_URI");
    RCLCPP_INFO(get_logger(),"LiDAR V5: RMW=%s, CYCLONEDDS_URI=%s, perception=%s, preview=%s",
      rmw_get_implementation_identifier(),uri && *uri?"set":"unset",
      feed.empty()?"public":feed.c_str(),display.empty()?"off":display.c_str());
    try {
      if(perception.publisher) perception.thread=std::thread([this]{send_branch(perception);});
      if(preview.publisher) preview.thread=std::thread([this]{send_branch(preview);});
      sender=std::thread([this]{run_sender();});
      worker=std::thread([this]{run_worker();});
      receiver=std::thread([this]{run_receiver();});
    } catch(...) {
      stop_threads();
      throw;
    }
  }

  ~Merger() override {
    stop_threads();
  }
};
}

#ifdef FUSION_COMPONENT
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mid360::Merger)
#else
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try {
    auto node=std::make_shared<mid360::Merger>();
    rclcpp::spin(node);
  } catch(const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("mid360_cloud_merger"),"%s",e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
#endif
