#include "pattern.hpp"
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/RayShape.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/common/UpdateInfo.hh>
#include <gazebo_ros/node.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <algorithm>
#include <array>
#include <cstring>
#include <functional>
#include <limits>

namespace four_ws {
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;
using Vec = ignition::math::Vector3d;
using Pose = ignition::math::Pose3d;

struct Head {
  std::string frame;
  Pose mount;
  rclcpp::Publisher<Cloud>::SharedPtr publisher;
};

Cloud make_cloud(const std::string & frame, const gazebo::common::Time & time, std::size_t capacity) {
  Cloud c;
  c.header.frame_id=frame;
  c.header.stamp.sec=time.sec;
  c.header.stamp.nanosec=time.nsec;
  c.height=1;
  c.point_step=16;
  c.is_dense=true;
  const std::uint16_t endian_probe=1;
  c.is_bigendian=(*reinterpret_cast<const std::uint8_t *>(&endian_probe) == 0);
  auto field = [&](const char * name, std::uint32_t offset, std::uint8_t type) {
    Field f; f.name=name; f.offset=offset; f.datatype=type; f.count=1; c.fields.push_back(f);
  };
  field("x",0,Field::FLOAT32); field("y",4,Field::FLOAT32); field("z",8,Field::FLOAT32);
  field("intensity",12,Field::UINT8); field("return_type",13,Field::UINT8); field("channel",14,Field::UINT16);
  c.data.reserve(capacity*c.point_step);
  return c;
}
void append(Cloud & c, const Vec & p) {
  const float xyz[]{static_cast<float>(p.X()),static_cast<float>(p.Y()),static_cast<float>(p.Z())};
  const auto offset=c.data.size();
  c.data.resize(offset+c.point_step, 0);
  std::memcpy(c.data.data()+offset, xyz, sizeof(xyz));
  c.data[offset+12]=100;  // Synthetic constant reflectivity. Return type and channel are unspecified (0).
  ++c.width;
  c.row_step += c.point_step;
}

class Mid360 final : public gazebo::ModelPlugin {
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override {
    node_=gazebo_ros::Node::Get(sdf);
    base_=model->GetLink("base_link");
    const auto physics=model->GetWorld()->Physics();
    if (!base_ || physics->GetType()!="ode") {
      RCLCPP_ERROR(node_->get_logger(),"MID-360 raycasting requires base_link and ODE"); return;
    }
    ray_=boost::dynamic_pointer_cast<gazebo::physics::RayShape>(
      physics->CreateShape("ray",gazebo::physics::CollisionPtr()));
    if (!ray_) { RCLCPP_ERROR(node_->get_logger(),"ODE ray creation failed"); return; }
    own_prefix_=model->GetScopedName()+"::";
    count_=sdf->Get<unsigned int>("points_per_frame");
    rate_=sdf->Get<double>("frame_rate");
    near_=sdf->Get<double>("min_range"); far_=sdf->Get<double>("max_range");
    if (count_==0 || count_>20000 || !(rate_>0 && rate_<=100) || !(near_>=0 && far_>near_)) {
      RCLCPP_ERROR(node_->get_logger(),"Invalid lidar sampling parameters"); return;
    }
    if (sdf->HasElement("pattern_csv")) {
      try { pattern_=read_pattern(sdf->Get<std::string>("pattern_csv")); }
      catch (const std::exception & e) { RCLCPP_ERROR(node_->get_logger(),"%s",e.what()); return; }
    }
    for (auto e=sdf->GetElement("head"); e; e=e->GetNextElement("head")) {
      heads_.push_back({e->Get<std::string>("frame"),e->Get<Pose>("pose"),
        node_->create_publisher<Cloud>(e->Get<std::string>("topic"),rclcpp::SensorDataQoS())});
    }
    if (heads_.size()!=5) { RCLCPP_ERROR(node_->get_logger(),"Expected five lidar mounts"); return; }
    for (auto e=sdf->GetElement("crop"); e; e=e->GetNextElement("crop")) {
      crops_.push_back({e->Get<Vec>("lower"),e->Get<Vec>("upper")});
    }
    // Autoware has both reliable and best-effort subscribers to the merged cloud.
    merged_=node_->create_publisher<Cloud>(
      "/sensing/lidar/concatenated/pointcloud", rclcpp::QoS(1).reliable());
    connection_=gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&Mid360::scan,this,std::placeholders::_1));
  }
  void Reset() override { next_=0.; sample_=0; previous_=-1.; }

private:
  void scan(const gazebo::common::UpdateInfo & info) {
    const double now=info.simTime.Double();
    if (now<previous_) Reset();
    previous_=now;
    if (now+1e-9<next_) return;
    next_ = (next_==0. || now-next_>=1./rate_) ? now+1./rate_ : next_+1./rate_;
    const Pose base_world=base_->WorldPose();
    Cloud all=make_cloud("base_link",info.simTime,count_*heads_.size());
    for (std::size_t h=0; h<heads_.size(); ++h) {
      const auto & head=heads_[h];
      const Pose sensor_world=base_world*head.mount;
      Cloud raw=make_cloud(head.frame,info.simTime,count_);
      for (unsigned i=0; i<count_; ++i) {
        const auto n=sample_+i;
        const auto d=pattern_.empty() ? synthetic(n, count_*rate_, h)
          : pattern_[(n+h*pattern_.size()/heads_.size()) % pattern_.size()];
        const Vec local(d.x,d.y,d.z);
        const Vec world_dir=sensor_world.Rot().RotateVector(local);
        ray_->SetPoints(sensor_world.Pos()+world_dir*near_,sensor_world.Pos()+world_dir*far_);
        double distance=std::numeric_limits<double>::infinity();
        std::string entity;
        ray_->GetIntersection(distance,entity);
        if (entity.empty() || !std::isfinite(distance) || distance<0. || distance>far_-near_) continue;
        const Vec hit=local*(near_+distance);
        append(raw,hit);
        if (entity.compare(0,own_prefix_.size(),own_prefix_)==0) continue;
        const Vec body=head.mount.Pos()+head.mount.Rot().RotateVector(hit);
        const bool inside=std::any_of(crops_.begin(), crops_.end(), [&](const auto & box) {
          return body.X()>=box[0].X() && body.X()<=box[1].X() &&
            body.Y()>=box[0].Y() && body.Y()<=box[1].Y() && body.Z()>=box[0].Z() && body.Z()<=box[1].Z();
        });
        if (!inside) append(all,body);
      }
      head.publisher->publish(raw);
    }
    sample_+=count_;
    merged_->publish(all);
  }
  gazebo_ros::Node::SharedPtr node_;
  gazebo::physics::LinkPtr base_;
  gazebo::physics::RayShapePtr ray_;
  std::string own_prefix_;
  std::vector<Head> heads_;
  std::vector<std::array<Vec,2>> crops_;
  std::vector<Direction> pattern_;
  rclcpp::Publisher<Cloud>::SharedPtr merged_;
  unsigned count_{};
  double rate_{}, near_{}, far_{}, next_{}, previous_{-1.};
  std::uint64_t sample_{};
  gazebo::event::ConnectionPtr connection_;
};
GZ_REGISTER_MODEL_PLUGIN(Mid360)
}  // namespace four_ws
