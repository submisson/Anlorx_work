// SPDX-License-Identifier: Apache-2.0
#include "anlorx_four_ws_planner/docking.hpp"
#include <cstdio>
#include <cstdlib>
using namespace anlorx;
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "%d: %s\n",__LINE__,#x); std::exit(1); } } while(false)

Grid grid() {
  Grid g;
  g.width=g.height=400;
  g.origin={-10.,-10.,0.};
  g.res=0.05;
  g.data.resize(g.width*g.height);
  g.prepare();
  return g;
}
void obstacle(Grid & g, double x,double y,int v=100) {
  auto q=relative(g.origin,{x,y,0.});
  g.data.at(int(q.y/g.res)*g.width+int(q.x/g.res))=v;
  g.prepare();
}

void docking(bool pick, const Scene & scene) {
  Dock dock;
  dock.configure(pick,{0.,0.,0.},0.2);
  CHECK(std::abs(dock.final.yaw-pi/2)<1.e-6);
  CHECK(dock.stage.x<dock.final.x);
  Fork f{0.14,0.,true,!pick,false,true};
  auto p=offset(dock.stage,0.02,0.,0.02);
  dock.set("LEVEL",0.);
  bool moved=false,lifted=false,retracted=false;
  for(int i=0;i<1800 && dock.phase!="DONE";++i) {
    auto cmd=dock.step(0.05*i,p,0.,0.,f,scene);
    CHECK(dock.phase!="FAULT");
    CHECK(!cmd.enable || cmd.motion.mode==0);
    if(cmd.motion.vy<0.) moved=true;
    if(cmd.motion.vy>0.) retracted=true;
    if(dock.phase=="TRANSFER" && cmd.lift!=0.) lifted=true;
    p=offset(p,0.05*cmd.motion.vx,0.05*cmd.motion.vy,0.05*cmd.motion.omega);
    f.height+=0.05*cmd.lift;
    f.slide+=0.05*cmd.slide;
    f.inserted=distance(p,dock.final)<0.05;
    if(dock.phase=="TRANSFER" && std::abs(f.height-(pick?0.3:0.2))<0.006) f.loaded=pick;
  }
  CHECK(moved && lifted && retracted && dock.phase=="DONE");
  CHECK(distance(p,dock.stage)<0.02 && std::abs(f.slide)<0.005 && f.loaded==pick);
  dock.set("LEVEL",0.);
  f.ready=false;
  CHECK(!dock.step(1.,p,0.,0.,f,scene).enable && dock.phase=="FAULT");
  dock.set("LEVEL",0.);
  f.ready=true;
  f.loaded=!pick;
  f.up=true;
  CHECK(!dock.step(1.,p,0.,0.,f,scene).enable && dock.phase=="FAULT");
  f.up=false;
  dock.set("LEVEL",0.);
  CHECK(!dock.step(dock.cfg.timeout+1.,p,0.,0.,f,scene).enable && dock.phase=="FAULT");
  dock.set("TRANSFER",0.);
  f.inserted=false;
  CHECK(!dock.step(0.1,dock.final,0.,0.,f,scene).enable && dock.phase=="FAULT");
  dock.set("INSERT",0.);
  f.height=pick?dock.z:dock.z+dock.cfg.lift;
  f.slide=-dock.cfg.slide_out;
  CHECK(dock.step(0.1,offset(p,0.2,0.),0.,0.,f,scene).motion.vy==0. && dock.phase=="FAULT");
}

void track(const Scene & scene, const Path & path) {
  MPPI mppi;
  auto p=path.front().pose;
  const auto goal=path.back().pose;
  double speed=0.;
  size_t index=0;
  for(int i=0;i<600 && distance(p,goal)>0.03;++i) {
    while(index+2<path.size() && distance(p,path[index+1].pose)<distance(p,path[index].pose))
      ++index;
    auto cmd=mppi.run(scene,p,path,index,path.size()-1,speed,0.7,0.05);
    CHECK(std::abs(cmd.vx)>0. && cmd.vx*path.front().dir>0.);
    speed=std::abs(cmd.vx);
    p=advance(p,cmd.vx*0.05,std::tan(cmd.steer)/scene.body.length);
    CHECK(scene.gap(p)>=0.);
  }
  std::printf("MPPI error %.4f m\n",distance(p,goal));
  CHECK(distance(p,goal)<=0.03);
}
int main() {
  auto g=grid(),local=g;
  Scene scene{g,&local,{}};
  CHECK(scene.gap({9.,0.,0.})<0.);
  local.origin={10.,-10.,pi/2};
  obstacle(local,0.,0.,-1);
  CHECK(scene.gap({})<0.);
  local=g;
  auto path=connect(scene,{-5.,0.,0.},{{-2.,0.,0.},{1.,0.,0.}},{4.,0.,pi});
  CHECK(path.size()>80);
  for(size_t i=1;i<path.size();++i) {
    const double d=distance(path[i-1].pose,path[i].pose);
    CHECK(path[i].dir==1 && d>0. && d<0.101);
  }
  track(scene,path);
  track(scene,connect(scene,{}, {},{-2.,0.,0.}));
  auto curved=connect(scene,{-3.,0.,0.},{{0.,0.,0.}},{3.,2.,pi});
  CHECK(!curved.empty());
  track(scene,curved);
  // A local-only obstacle on the left edge should cause a rightward detour.
  obstacle(local,0.01,0.54);
  track(scene,path);
  local=g;
  docking(true,scene);
  docking(false,scene);
  {
    Body extended;
    extended.right=1.4;
    std::vector<uint32_t> cells{180*400+200};
    Contact mask{{0.,-0.9,-pi/2},cells,0.743,0.5,0.7};
    Scene fork{g,&local,extended,&mask};
    obstacle(local,0.01,-0.99);
    CHECK(local.clearance({},extended)<0. && fork.gap({})>=0.);
    obstacle(local,0.01,-0.99,-1);
    CHECK(fork.gap({})<0.);
    obstacle(local,0.01,-0.99);
    obstacle(local,0.12,-0.99);
    CHECK(fork.gap({})<0.);
    local=g;
  }
  CHECK(turnRate(scene,{},0.012,0.,0.05,0.005)>0.);
  obstacle(local,0.,1.22);
  const auto rate=turnRate(scene,{},pi/2,0.20,0.05);
  CHECK(rate>0. && rate<0.20);
  double current=rate;
  Pose spin{};
  for(int i=0;i<14;++i) {
    spin.yaw+=0.05*current;
    const double next=turnRate(scene,spin,pi/2,current,0.05);
    CHECK(next<=current && next>=0. && scene.gap(spin)>=0.);
    current=next;
  }
  CHECK(current==0.);
  CHECK(turnRate(scene,{},pi/2,0.,0.05)==0.);
  local=g;
  obstacle(local,1.46,0.);
  CHECK(MPPI{}.run(scene,{},path,50,path.size()-1,0.,0.7,0.05).vx==0.);
  local=g;
  obstacle(g,0.,0.);
  path=connect(scene,{-4.,0.,0.},{},{4.,0.,0.});
  CHECK(!path.empty());
  for(const auto & q:path) CHECK(scene.gap(q.pose)>=0.);
  CHECK(std::all_of(path.begin(),path.end(),[](const Sample & s){return s.dir==1;}));
  track(scene,path);
  CHECK(connect(scene,{-4.,0.,0.},{},{}).empty());
  std::puts("PASS geometry, Hybrid A*, MPPI, rotation, pickup and drop");
}
