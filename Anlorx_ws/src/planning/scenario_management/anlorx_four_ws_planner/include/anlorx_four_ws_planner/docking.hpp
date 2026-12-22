// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "motion.hpp"
#include <string>

namespace anlorx
{
struct ForkConfig {
  double mount_x{}, tip_right{1.10}, insertion{0.35}, approach{0.65};
  double slide_out{0.15}, lift{0.10}, min_z{0.03}, max_z{1.2}, max_slide{0.30};
  double travel_z{0.14}, timeout{35.}, loaded_right{1.45};
  double pallet_half_width{0.50}, pallet_depth{0.70};
  bool valid(double z) const {
    return min_z>=0 && z>=min_z && z+lift<=max_z && travel_z>=min_z &&
      travel_z<=max_z && slide_out>=0 && slide_out<=max_slide && lift>0 &&
      insertion>0 && approach>insertion && tip_right+slide_out-insertion>0.80 &&
      loaded_right>=tip_right && timeout>0 && pallet_half_width>0 && pallet_depth>=insertion &&
      pallet_half_width+std::abs(mount_x)<=1.33 &&
      std::isfinite(mount_x+z+loaded_right+max_slide+timeout+min_z+max_z+pallet_depth);
  }
};
struct Fork {
  double height{}, slide{};
  bool ready{}, loaded{}, inserted{}, clear{}, up{}, down{}, left{}, right{};
};
struct Demand {
  Motion motion{};
  double lift{},slide{};
  bool enable{};
};
class Dock {
public:
  ForkConfig cfg;
  bool pick{};
  Pose pocket{}, stage{}, final{};
  double z{};
  std::string phase{"TRANSIT"};
  std::string error;
  double entered{}, stable{-1.};
  void configure(bool picking,Pose goal,double height) {
    pick=picking;
    z=height;
    phase="TRANSIT";
    stable=-1.;
    error.clear();
    update(goal);
  }
  void update(Pose goal) {
    pocket=goal;
    // Pallet +X points into pockets. Right-facing forks are at vehicle yaw - pi/2.
    const auto aligned=offset(goal,0.,0.,pi/2);
    final=offset(aligned,-cfg.mount_x,cfg.tip_right+cfg.slide_out-cfg.insertion);
    stage=offset(final,0.,cfg.approach);
  }
  void set(const std::string & next,double now) {
    phase=next;
    stable=-1.;
    entered=now;
  }
  Demand fault(const std::string & why) {
    phase="FAULT";
    error=why;
    return {};
  }
  bool dwell(bool value,double now) {
    if(!value) stable=-1.;
    else if(stable<0.) stable=now;
    return value && now-stable>=0.3;
  }
  Demand step(double now,Pose ego,double speed,double yaw_speed,const Fork & f,const Scene & scene) {
    if(phase=="FAULT" || phase=="DONE" || phase=="TRANSIT") return {};
    if(!cfg.valid(z) || !f.ready || !f.clear || now<entered || now-entered>cfg.timeout ||
       !std::isfinite(now+speed+yaw_speed+ego.x+ego.y+ego.yaw) ||
       !std::isfinite(f.height+f.slide) || f.height<cfg.min_z-0.01 || f.height>cfg.max_z+0.01 ||
       std::abs(f.slide)>cfg.max_slide+0.01) return fault("fork interlock or timeout");
    const bool still=speed<0.01 && yaw_speed<0.01;
    const bool retreat=phase=="RETREAT";
    const bool approach=phase=="INSERT";
    const bool transferred=retreat || phase=="RETRACT" || phase=="STOW";
    if((phase=="LEVEL" || phase=="EXTEND" || phase=="STOW") && f.inserted)
      return fault("unexpected contact");
    if(phase!="TRANSFER" && f.loaded!=(transferred?pick:!pick)) return fault("load mismatch");
    const auto d=relative(ego,retreat?stage:final);
    const double level=pick?z:z+cfg.lift;
    if(scene.gap(ego)<0.) return fault("body obstructed");
    if(approach || retreat) {
      if(std::abs(d.x)>0.09 || std::abs(d.yaw)>0.095 ||
         std::abs(f.height-(retreat?(pick?z+cfg.lift:z):level))>0.014 ||
         std::abs(f.slide+cfg.slide_out)>0.012) return fault("dock alignment lost");
      const bool aligned=std::abs(d.x)<0.009 && std::abs(d.yaw)<0.012;
      const bool reached=std::abs(d.y)<0.012 && aligned;
      if(dwell(reached && still && (retreat?!f.inserted:f.inserted),now)) {
        set(retreat?"RETRACT":"TRANSFER",now);
        return {};
      }
      if(reached) return {};
      Motion cmd{clamp(0.7*d.x,0.035),clamp(0.65*d.y,aligned?0.085:0.035),
                 clamp(0.75*d.yaw,0.06),0.,2};
      // This is a monitored global docking path. Never detour while engaged.
      for(int i=1;i<=10;++i) {
        const double t=0.1*i;
        if(scene.gap(offset(ego,t*cmd.vx,t*cmd.vy,t*cmd.omega))<0.) return {};
      }
      return {cmd};
    }
    if(!still) {stable=-1.;return {};}
    if((phase=="LEVEL" || phase=="EXTEND") &&
       (distance(ego,stage)>0.07 || std::abs(wrap(ego.yaw-stage.yaw))>0.07))
      return fault("staging pose changed");
    double height=level,slide=0.;
    std::string next;
    if(phase=="LEVEL") next="EXTEND";
    else if(phase=="EXTEND") {slide=-cfg.slide_out;next="INSERT";}
    else if(phase=="TRANSFER") {
      if(!f.inserted || std::abs(d.x)>0.015 || std::abs(d.y)>0.02 ||
         std::abs(d.yaw)>0.018) return fault("engagement lost");
      height=pick?z+cfg.lift:z;
      slide=-cfg.slide_out;
      next="RETREAT";
    } else if(phase=="RETRACT") {
      if(f.inserted) return fault("fork not clear");
      height=pick?z+cfg.lift:z;
      next="STOW";
    } else if(phase=="STOW") {
      height=cfg.travel_z;
      next="DONE";
    } else return fault("unknown phase");
    const double ez=height-f.height,ey=slide-f.slide;
    const double vz=std::abs(ez)>0.004?clamp(ez*1.5,0.045):0.;
    const double vy=std::abs(ey)>0.004?clamp(ey*1.5,0.05):0.;
    if((vz>0 && f.up)||(vz<0 && f.down)||(vy>0 && f.left)||(vy<0 && f.right))
      return fault("mechanical limit");
    if(dwell(!vz && !vy && (phase!="TRANSFER" || f.loaded==pick),now)) {
      set(next,now);
      return {};
    }
    return {{},vz,vy,true};
  }
};
}  // namespace anlorx
