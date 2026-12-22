// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <queue>
#include <random>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace anlorx
{
constexpr double pi = 3.14159265358979323846;
constexpr double inf = std::numeric_limits<double>::infinity();
inline double wrap(double x) { return std::atan2(std::sin(x), std::cos(x)); }
inline double clamp(double x, double bound) { return std::clamp(x, -bound, bound); }

struct Pose {
  double x{}, y{}, yaw{};
};
struct Body {
  double front{1.342}, rear{1.339}, left{0.597}, right{0.743};
  double length{1.2165}, steer{0.7}, margin{0.05};
  double radius() const { return std::hypot(std::max(front,rear), std::max(left,right)) + margin; }
};
inline double distance(Pose a, Pose b) { return std::hypot(a.x-b.x, a.y-b.y); }
inline Pose offset(Pose p, double x, double y, double yaw = 0.) {
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  return {p.x+c*x-s*y, p.y+s*x+c*y, wrap(p.yaw+yaw)};
}
inline Pose relative(Pose origin, Pose p) {
  return offset({0.,0.,-origin.yaw},p.x-origin.x,p.y-origin.y,p.yaw);
}
inline Pose advance(Pose p, double ds, double k) {
  const double a = k*ds;
  return std::abs(k)<1.e-8 ? offset(p,ds,0.) : offset(p,std::sin(a)/k,(1.-std::cos(a))/k,a);
}
struct Contact {
  Pose pocket;
  const std::vector<uint32_t> & cells;
  double chassis_right, half_width, depth;
};
struct Grid {
  int width{}, height{};
  double res{};
  Pose origin{};
  std::vector<int8_t> data;
  int lethal{65};
  // Per-row sparse obstacle indices. Unknown cells and outside the map are impassable.
  std::vector<std::vector<int>> occupied;
  void prepare() {
    if (width<=0 || height<=0 || !(res>=0.01 && res<=2.) ||
        !std::isfinite(origin.x+origin.y+origin.yaw) ||
        data.size()!=static_cast<size_t>(width)*height) throw std::invalid_argument("grid shape");
    occupied.assign(height,{});
    for (int j=0; j<height; ++j) for (int i=0; i<width; ++i) {
      const int z=data[static_cast<size_t>(j)*width+i];
      if (z<0 || z>=lethal) occupied[j].push_back(i);
    }
  }
  // Exact oriented rectangle against candidate cell centres, inflated by a half diagonal.
  double clearance(Pose pose, const Body & b, double range=0.,
                   const Contact * contact=nullptr) const {
    const Pose q=relative(origin,pose);
    if (!std::isfinite(q.x+q.y+q.yaw)) return -inf;
    const double c=std::cos(q.yaw),s=std::sin(q.yaw);
    const double hx=(b.front+b.rear)/2.+b.margin, hy=(b.left+b.right)/2.+b.margin;
    const auto p=offset(q,(b.front-b.rear)/2.,(b.left-b.right)/2.);
    const double bx=std::abs(c)*hx+std::abs(s)*hy, by=std::abs(s)*hx+std::abs(c)*hy;
    double best=std::min({range,p.x-bx,p.y-by,width*res-p.x-bx,height*res-p.y-by});
    if (best<0.) return best;
    const double pad=res*0.707107, r=range+pad;
    const int x0=std::max(0,int((p.x-bx-r)/res));
    const int x1=std::min(width-1,int((p.x+bx+r)/res));
    const int y0=std::max(0,int((p.y-by-r)/res));
    const int y1=std::min(height-1,int((p.y+by+r)/res));
    for(int j=y0;j<=y1;++j) {
      const auto & row=occupied[j];
      for(auto it=std::lower_bound(row.begin(),row.end(),x0);it!=row.end() && *it<=x1;++it) {
        const double dx=(*it+0.5)*res-p.x,dy=(j+0.5)*res-p.y;
        // Only permit sensor-confirmed pallet cells in the fork extension.
        // The chassis, unknown cells, static map and other obstacles remain protected.
        if(contact && s*dx-c*dy-(b.left-b.right)/2.>contact->chassis_right+b.margin+pad) {
          const size_t cell=static_cast<size_t>(j)*width+*it;
          if(data[cell]>=lethal && std::binary_search(contact->cells.begin(),contact->cells.end(),cell)) {
            const auto qcell=relative(contact->pocket,offset(origin,p.x+dx,p.y+dy));
            if(qcell.x>=-pad && qcell.x<=contact->depth &&
               std::abs(qcell.y)<=contact->half_width) continue;
          }
        }
        const double ax=std::abs(c*dx+s*dy)-hx, ay=std::abs(c*dy-s*dx)-hy;
        const double d=std::hypot(std::max(0.,ax),std::max(0.,ay))-pad;
        if (d<=0.) return -1.;
        best=std::min(best,d);
      }
    }
    return best;
  }
  double cost(Pose p) const {
    const auto q=relative(origin,p);
    if (!(q.x>=0 && q.x<width*res && q.y>=0 && q.y<height*res)) return inf;
    const int v=data[static_cast<size_t>(q.y/res)*width+int(q.x/res)];
    return v<0 || v>=lethal ? inf : v/100.;
  }
};
struct Scene {
  const Grid & world;
  const Grid * local;
  Body body;
  const Contact * contact{};
  double gap(Pose p, double r=0.) const {
    const double d=world.clearance(p,body,r);
    return d<0. || !local ? d : std::min(d,local->clearance(p,body,r,contact));
  }
  bool sweep(Pose p, double ds, double k) const {
    const int n=std::max(1,int(std::ceil(std::abs(ds)*(1+body.radius()*std::abs(k))/0.06)));
    for(int i=1;i<=n;++i) if(gap(advance(p,ds*i/n,k))<0.) return false;
    return true;
  }
  double turnRoom(Pose p, double angle) const {
    if(gap(p)<0.) return 0.;
    const int n=std::max(1,int(std::ceil(body.radius()*std::abs(angle)/0.04)));
    for(int i=1;i<=n;++i) if(gap(offset(p,0.,0.,angle*i/n))<0.) return std::abs(angle)*(i-1)/n;
    return std::abs(angle);
  }
};
struct Sample { Pose pose; int dir{1}; double curvature{}; };
using Path=std::vector<Sample>;
inline void appendArc(Path & path, double ds, double k) {
  const auto p=path.back().pose;
  const int n=std::max(1,int(std::ceil(std::abs(ds)/0.10)));
  for(int i=1;i<=n;++i) path.push_back({advance(p,ds*i/n,k),ds>=0.?1:-1,k});
}

// Continuous bicycle expansion with discrete SE(2) closed set and a tangent arc connection.
class HybridAStar {
  struct Vertex { Pose p; double g; int prev, dir; double k; int depth; };
  struct Queue { double f; int id; bool operator<(const Queue & b) const {return f>b.f;} };
public:
  Path solve(const Scene & map, Pose start, Pose goal, bool exact_yaw, int budget=35000,
             int required_dir=0, int start_dir=0) const {
    if(map.gap(start)<0. || map.gap(goal)<0.) return {};
    const double max_k=std::tan(map.body.steer)/map.body.length, step=0.36;
    const auto key=[&](Pose p,int dir) {
      const auto q=relative(map.world.origin,p);
      const int h=int(std::llround(wrap(q.yaw)*72./(2*pi))+72)%72;
      return ((int64_t(std::llround(q.x/0.16))*10000000+
               std::llround(q.y/0.16))*72+h)*2+(dir>0);
    };
    const auto heuristic=[&](Pose p) {
      return std::max(distance(p,goal),exact_yaw?std::abs(wrap(goal.yaw-p.yaw))/max_k:0.);
    };
    std::vector<Vertex> nodes{{start,0.,-1,0,0.,0}};
    std::priority_queue<Queue> queue;
    std::unordered_map<int64_t,double> best;
    queue.push({0.,0});
    while(!queue.empty() && budget-->0) {
      const int id=queue.top().id;
      queue.pop();
      const auto node=nodes[id];
      if(id && best[key(node.p,node.dir)]<node.g) continue;
      const auto d=relative(node.p,goal);
      const double r=distance(node.p,goal);
      const double k=r>0.012?2*d.y/(r*r):0.;
      const double arc=std::abs(k)>1.e-7?std::atan2(d.x*k,1.-k*d.y)/k:d.x;
      const auto end=advance(node.p,arc,k);
      const double error=wrap(goal.yaw-end.yaw);
      if ((r<=0.012 || (std::abs(k)<=max_k && std::abs(arc)<5. && distance(end,goal)<0.005)) &&
          (id==0 || std::abs(arc)<=0.001 || arc*node.dir>0.) &&
          (id!=0 || !start_dir || start_dir*arc>=0.) &&
          (!required_dir || required_dir*arc>=0.) &&
          (!exact_yaw || std::abs(error)<0.045) &&
          map.sweep(node.p,arc,k) &&
          (std::abs(error)<=0.034 || map.turnRoom(end,error)+1.e-8>=std::abs(error))) {
        std::vector<int> chain;
        for(int j=id;j>0;j=nodes[j].prev) chain.push_back(j);
        Path out{{start}};
        for(auto j=chain.rbegin();j!=chain.rend();++j)
          appendArc(out,step*nodes[*j].dir,nodes[*j].k);
        if(std::abs(arc)>0.001) appendArc(out,arc,k);
        if(out.size()>1) out.front().dir=out[1].dir;
        return out;
      }
      for(int dir:{1,-1}) for(double scale:{0.,-0.5,0.5,-1.,1.}) {
        // Keep the first metre after a seam in the incoming direction.
        if(node.depth<3 && start_dir && dir!=start_dir) continue;
        const double curv=max_k*scale;
        const auto next=advance(node.p,dir*step,curv);
        const double cost=map.world.cost(next);
        if(!std::isfinite(cost)) continue;
        const double g=node.g+step*((dir>0?1.:1.45)+0.1*std::abs(scale)+cost*3.)+
          ((node.dir && dir!=node.dir)?2.0:0.)+0.07*std::abs(curv-node.k);
        const auto code=key(next,dir);
        const auto found=best.find(code);
        if((found!=best.end() && found->second<=g) || !map.sweep(node.p,dir*step,curv)) continue;
        best[code]=g;
        queue.push({g+1.35*heuristic(next),int(nodes.size())});
        nodes.push_back({next,g,id,dir,curv,node.depth+1});
      }
    }
    return {};
  }
};

inline Path connect(const Scene & scene, Pose start, const std::vector<Pose> & via,
                    Pose target, bool exact=false) {
  HybridAStar planner;
  Path path{{start}};
  for(size_t i=0;i<=via.size();++i) {
    const bool joint=i<via.size();
    const auto goal=joint?via[i]:target;
    if(joint && distance(path.back().pose,goal)<0.25) continue;
    const int start_dir=path.size()>1?path.back().dir:0;
    auto part=planner.solve(scene,path.back().pose,goal,joint||exact,35000,joint?1:0,start_dir);
    if(part.empty()) return {};
    // A join has a single pose and no stop sample. Reject reversals at a road boundary.
    if(path.size()>1 && part.size()>1 && part[1].dir!=path.back().dir) return {};
    path.insert(path.end(),part.begin()+1,part.end());
  }
  if(path.size()>1) path[0].dir=path[1].dir;
  return path;
}

struct Motion {
  double vx{},vy{},omega{},steer{};
  int mode{}; // AnlorxControl modes
};
inline double brakeLimit(double gap,double decel,double latency=0.18) {
  const auto a=decel*latency;
  return std::max(0.,std::sqrt(a*a+2.*decel*std::max(0.,gap))-a);
}
inline double turnRate(const Scene & map, Pose p, double goal, double actual, double dt,
                       double tolerance=0.034) {
  const double e=wrap(goal-p.yaw);
  if(std::abs(e)<=tolerance || actual*e<0.) return 0.;
  const double room=map.turnRoom(p,e);
  const bool clear=room+1.e-8>=std::abs(e);
  if(!clear && std::abs(actual)<0.01) return 0.;
  const double safe=brakeLimit(clear?room:room-0.025,0.45);
  const double ramp=std::abs(actual)+(clear?0.45:-0.45)*dt;
  return std::copysign(std::min({0.30,1.2*std::abs(e),safe,std::max(0.,ramp)}),e);
}

class MPPI {
  struct Input { double speed{},steer{}; };
  static constexpr int horizon=18, count=72;
  static constexpr double dt=0.20;
  std::vector<Input> mean;
  std::mt19937 engine{4281};
public:
  void reset() { mean.clear(); }
  Motion run(const Scene & scene, Pose ego, const Path & path, size_t first, size_t last,
             double speed, double limit, double period) {
    if(first>=last || last>=path.size() || scene.gap(ego)<0.) return {};
    const auto & b=scene.body;
    const int dir=path[first+1].dir;
    const double cap=std::min(limit,0.85);
    const auto target=path[last].pose;
    const double remaining=distance(ego,target);
    const auto start=relative(ego,path[std::min(last,first+7)].pose);
    const double feed=clamp(std::atan2(2*b.length*start.y,start.x*start.x+start.y*start.y),b.steer);
    const auto safeCommand=[&](Input cmd) -> Motion {
      // Check the weighted command itself, including latency and braking distance.
      const double k=std::tan(cmd.steer)/b.length;
      double room=0.;
      while(room<1.8 && scene.sweep(advance(ego,dir*room,k),dir*0.05,k)) room+=0.05;
      const double safe=std::min(brakeLimit(room-0.09,0.6),brakeLimit(remaining,0.55));
      const double v=std::min({cap,safe,speed+period*0.4,std::max(cmd.speed,speed-period*0.6)});
      return {dir*v,0.,0.,cmd.steer,0};
    };
    if(mean.empty()) mean.assign(horizon,{cap,feed});
    std::vector<std::vector<Input>> trials(count,mean);
    std::vector<double> cost(count,inf);
    std::normal_distribution<double> noise;
    for(int j=0;j<count;++j) {
      auto p=ego;
      double u=speed, loss=0., dv=0.,ds=0.,last_delta=mean[0].steer;
      size_t near=first;
      bool ok=true;
      for(int i=0;i<horizon;++i) {
        auto & a=trials[j][i];
        if(j==1) a={cap,feed};
        if(j==2) a={0.,feed};
        if(j>2) {
          dv=0.74*dv+0.15*noise(engine);
          ds=0.78*ds+0.27*noise(engine);
          a.speed=std::clamp(a.speed+dv,0.,cap);
          a.steer=clamp(a.steer+ds,b.steer);
        }
        u+=std::clamp(a.speed-u,-0.6*dt,0.4*dt);
        const double k=std::tan(a.steer)/b.length;
        if(!scene.sweep(p,dir*u*dt,k)) {ok=false;break;}
        p=advance(p,dir*u*dt,k);
        while(near<last && distance(p,path[near+1].pose)<distance(p,path[near].pose)) ++near;
        const auto ref=path[near].pose;
        const double lat=distance(p,ref),yaw=wrap(p.yaw-ref.yaw);
        const double gap=scene.gap(p,0.65);
        const double desired=std::min(cap,brakeLimit(distance(p,target),0.55));
        loss+=2.2*lat*lat+0.65*yaw*yaw+2.0*(u-desired)*(u-desired)+
          8.*(0.65-gap)*(0.65-gap)+0.5*std::pow(a.steer-last_delta,2)+
          0.8*scene.world.cost(p)+0.16*(mean[i].steer*(a.steer-mean[i].steer));
        last_delta=a.steer;
      }
      if(ok) cost[j]=loss+3.*distance(p,target)-0.35*double(near-first);
    }
    const double low=*std::min_element(cost.begin(),cost.end());
    if(!std::isfinite(low)) return safeCommand({0.,feed});
    mean.assign(horizon,{});
    double total=0.;
    for(int j=0;j<count;++j) {
      const double w=std::exp((low-cost[j])/1.6);
      total+=w;
      for(int i=0;i<horizon;++i) {
        mean[i].speed+=w*trials[j][i].speed;
        mean[i].steer+=w*trials[j][i].steer;
      }
    }
    for(auto & a:mean) {a.speed/=total;a.steer/=total;}
    auto cmd=mean.front();
    std::rotate(mean.begin(),mean.begin()+1,mean.end());
    mean.back()=mean[horizon-2];
    if(remaining<0.75) {cmd.steer=feed;cmd.speed=std::min(cap,0.72*remaining);}
    return safeCommand(cmd);
  }
};
}  // namespace anlorx
