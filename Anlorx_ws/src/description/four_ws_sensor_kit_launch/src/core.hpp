#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace mid360 {
using Point = std::array<float,4>;
struct Box {
  std::array<double,3> lo{}, hi{};
  bool contains(const Point &p) const {
    for (int i=0;i<3;++i)
      if (p[i]<lo[i] || p[i]>hi[i]) return false;
    return true;
  }
};

struct Pose {
  double r[3][3]={{1,0,0},{0,1,0},{0,0,1}};
  double t[3]={};
  Pose() = default;
  template<class Transform> explicit Pose(const Transform &tf) {
    auto q=tf.rotation;
    double x=q.x,y=q.y,z=q.z,w=q.w;
    double n=std::sqrt(x*x+y*y+z*z+w*w);
    if (!std::isfinite(n)||n<1e-12) throw std::runtime_error("Invalid TF quaternion");
    x/=n; y/=n; z/=n; w/=n;
    r[0][0]=1-2*(y*y+z*z); r[0][1]=2*(x*y-z*w); r[0][2]=2*(x*z+y*w);
    r[1][0]=2*(x*y+z*w); r[1][1]=1-2*(x*x+z*z); r[1][2]=2*(y*z-x*w);
    r[2][0]=2*(x*z-y*w); r[2][1]=2*(y*z+x*w); r[2][2]=1-2*(x*x+y*y);
    t[0]=tf.translation.x; t[1]=tf.translation.y; t[2]=tf.translation.z;
    for (auto v:t) if (!std::isfinite(v)) throw std::runtime_error("Invalid TF translation");
  }
  Point apply(const Point &p) const {
    Point out=p;
    for(int i=0;i<3;++i)
      out[i]=float(r[i][0]*p[0]+r[i][1]*p[1]+r[i][2]*p[2]+t[i]);
    return out;
  }
};

inline bool big_host() {
  uint16_t one=1;
  return *reinterpret_cast<unsigned char*>(&one)==0;
}
template<class T> float read(const uint8_t *p,bool swap) {
  uint8_t bytes[sizeof(T)];
  std::memcpy(bytes,p,sizeof(T));
  if(swap) std::reverse(bytes,bytes+sizeof(T));
  T value;
  std::memcpy(&value,bytes,sizeof(T));
  return static_cast<float>(value);
}
struct Field {
  uint32_t offset=0;
  float (*get)(const uint8_t*,bool)=nullptr;
  float value(const uint8_t *point,bool swap) const {
    return get ? get(point+offset,swap) : 0.0F;
  }
};

enum class OutputFormat { XYZI, XYZIRC };
inline constexpr uint32_t point_bytes=16;

template<class Cloud>
void set_output_layout(Cloud &cloud,OutputFormat format) {
  using F=typename decltype(cloud.fields)::value_type;
  cloud.height=1;
  cloud.is_dense=true;
  cloud.is_bigendian=false;
  cloud.point_step=point_bytes;
  cloud.row_step=static_cast<uint32_t>(cloud.data.size());
  cloud.width=cloud.row_step/cloud.point_step;
  cloud.fields.clear();
  auto add=[&](const char *name,uint32_t offset,uint8_t type) {
    auto &f=cloud.fields.emplace_back();
    f.name=name;
    f.offset=offset;
    f.datatype=type;
    f.count=1;
  };
  add("x",0,F::FLOAT32);
  add("y",4,F::FLOAT32);
  add("z",8,F::FLOAT32);
  if(format==OutputFormat::XYZIRC) {
    add("intensity",12,F::UINT8);
    add("return_type",13,F::UINT8);
    add("channel",14,F::UINT16);
  } else {
    add("intensity",12,F::FLOAT32);
  }
}

template<class T> T to_unsigned(float value) {
  if(!std::isfinite(value)) return 0;
  return static_cast<T>(std::round(std::clamp(value,0.0F,float(std::numeric_limits<T>::max()))));
}

// Accept organized clouds, arbitrary offsets, padding and both byte orders.
template<class Cloud>
void append(const Cloud &c,const Pose &pose,const std::vector<Box> &boxes,
            std::vector<uint8_t> &out,OutputFormat format) {
  if(!c.width || !c.height) return;
  const uint64_t row=uint64_t(c.width)*c.point_step;
  if(row>c.row_step || (c.height-1ULL)*c.row_step+row>c.data.size())
    throw std::runtime_error("Invalid row_step or truncated data");
  const unsigned sizes[]={0,1,1,2,2,4,4,4,8};
  decltype(Field::get) readers[]={nullptr,read<int8_t>,read<uint8_t>,read<int16_t>,
    read<uint16_t>,read<int32_t>,read<uint32_t>,read<float>,read<double>};
  auto find_field=[&](const char *name) -> Field {
    for(const auto &f:c.fields) {
      if(f.name!=name) continue;
      auto d=f.datatype;
      if(!d || d>8 || f.count!=1 || uint64_t(f.offset)+sizes[d]>c.point_step)
        throw std::runtime_error("Invalid PointField layout");
      return {f.offset,readers[d]};
    }
    return {};
  };
  const Field fields[]={find_field("x"),find_field("y"),find_field("z"),find_field("intensity")};
  for(int i=0;i<3;++i)
    if(!fields[i].get) throw std::runtime_error("Missing XYZ field");
  Field channel,return_type;
  if(format==OutputFormat::XYZIRC) {
    channel=find_field("channel");
    if(!channel.get) channel=find_field("ring");  // RoboSense
    if(!channel.get) channel=find_field("line");  // Livox
    // Livox tag is not an Autoware return_type. Missing fields default to zero.
    return_type=find_field("return_type");
  }
  const bool output_swap=big_host();
  const bool swap=c.is_bigendian!=output_swap;
  const auto offset=out.size();
  const auto points=uint64_t(c.width)*c.height;
  if(offset>UINT32_MAX || points>(UINT32_MAX-offset)/point_bytes)
    throw std::runtime_error("Output row too large");
  // Grow once per input and trim the space for points rejected by the filters.
  out.resize(offset+static_cast<size_t>(points)*point_bytes);
  auto dst=out.data()+offset;
  const int float_bytes=format==OutputFormat::XYZIRC ? 12 : 16;
  for(uint32_t y=0;y<c.height;++y) {
    auto base=c.data.data()+size_t(y)*c.row_step;
    for(uint32_t x=0;x<c.width;++x) {
      auto ptr=base+size_t(x)*c.point_step;
      Point p{};
      for(int i=0;i<4;++i) p[i]=fields[i].value(ptr,swap);
      if(!std::isfinite(p[3])) p[3]=0;
      p=pose.apply(p);
      if(!std::isfinite(p[0])||!std::isfinite(p[1])||!std::isfinite(p[2])) continue;
      if(std::any_of(boxes.begin(),boxes.end(),[&](const Box &b){return b.contains(p);})) continue;
      std::memcpy(dst,p.data(),float_bytes);
      if(output_swap) for(int i=0;i<float_bytes;i+=4)
        std::reverse(dst+i,dst+i+4);
      if(format==OutputFormat::XYZIRC) {
        dst[12]=to_unsigned<uint8_t>(p[3]);
        dst[13]=to_unsigned<uint8_t>(return_type.value(ptr,swap));
        const auto id=to_unsigned<uint16_t>(channel.value(ptr,swap));
        dst[14]=static_cast<uint8_t>(id);
        dst[15]=static_cast<uint8_t>(id>>8);
      }
      dst+=point_bytes;
    }
  }
  out.resize(static_cast<size_t>(dst-out.data()));
}

template<class Ptr> class Sync {
public:
  static constexpr size_t stream_count=5;
  struct Group {
    std::array<Ptr,stream_count> messages;
    int64_t oldest_rx;
    int64_t oldest_stamp;
    size_t newest_index;
  };
  struct Drops {
    uint64_t overflow=0,expired=0,superseded=0;
  };

  Sync(size_t depth,int64_t tolerance_ns,int64_t max_age_ns)
  : limit_(depth),tolerance_(tolerance_ns),max_age_(max_age_ns) {}

  // stamp is acquisition time. rx is from a monotonic clock local to this process.
  bool push(size_t i,int64_t stamp,int64_t rx,Ptr msg) {
    auto &q=queues_[i];
    prune(q,rx);
    auto &last=last_[i];
    if(last && stamp<=last->stamp) {
      if(stamp==last->stamp || rx-last->rx<=max_age_) return false;
      // The stream restarted or its clock was reset during a gap.
      q.clear();
    }
    last=Seen{stamp,rx};
    if(q.size()==limit_) {
      q.pop_front();
      ++drops_.overflow;
    }
    q.push_back({stamp,rx,std::move(msg)});
    return true;
  }

  std::optional<Group> take_latest(int64_t now) {
    std::array<size_t,stream_count> pos{};
    for(size_t i=0;i<stream_count;++i) {
      auto &q=queues_[i];
      prune(q,now);
      if(q.empty()) return std::nullopt;
      pos[i]=q.size()-1;
    }
    // Search backwards from the newest frames. If the span is too large, the
    // newest candidate cannot match any frame from the stream with the oldest one.
    for(;;) {
      int64_t lo=INT64_MAX,hi=INT64_MIN;
      size_t newest=0;
      for(size_t i=0;i<stream_count;++i) {
        const auto stamp=queues_[i][pos[i]].stamp;
        lo=std::min(lo,stamp);
        if(i==0 || stamp>hi) {
          hi=stamp;
          newest=i;
        }
      }
      if(uint64_t(hi)-uint64_t(lo)<=uint64_t(tolerance_)) {
        Group group{{},now,lo,newest};
        for(size_t i=0;i<stream_count;++i) {
          auto &q=queues_[i];
          group.oldest_rx=std::min(group.oldest_rx,q[pos[i]].rx);
          group.messages[i]=std::move(q[pos[i]].msg);
          q.erase(q.begin(),q.begin()+static_cast<std::ptrdiff_t>(pos[i]+1));
          drops_.superseded+=pos[i];
        }
        return group;
      }
      if(pos[newest]==0) return std::nullopt;
      --pos[newest];
    }
  }

  Drops take_drops() {return std::exchange(drops_,Drops{});}

private:
  struct Seen {int64_t stamp,rx;};
  struct Entry {int64_t stamp,rx; Ptr msg;};
  std::array<std::deque<Entry>,stream_count> queues_;
  std::array<std::optional<Seen>,stream_count> last_{};
  size_t limit_;
  int64_t tolerance_,max_age_;
  Drops drops_;

  void prune(std::deque<Entry> &q,int64_t now) {
    while(!q.empty() && now-q.front().rx>max_age_) {
      q.pop_front();
      ++drops_.expired;
    }
  }
};
}
