#!/usr/bin/env python3
"""Live empty or loaded hoist acceptance check. Run only with vehicle stationary."""
import argparse
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Float64, String
from gazebo_msgs.msg import ModelStates


class Probe(Node):
    def __init__(self):
        super().__init__('mall_lift_probe');self.floor=None;self.height=None;self.status='';self.car=None
        self.pub=self.create_publisher(Int32,'/mall/lift/target_floor',10)
        self.create_subscription(Int32,'/mall/lift/current_floor',lambda m:setattr(self,'floor',m.data),10)
        self.create_subscription(Float64,'/mall/lift/height',lambda m:setattr(self,'height',m.data),10)
        self.create_subscription(String,'/mall/lift/status',lambda m:setattr(self,'status',m.data),10)
        self.create_subscription(ModelStates,'/gazebo/model_states',self.models,10)
    def models(self,m):
        if 'four_ws' in m.name:self.car=m.pose[m.name.index('four_ws')].position
    def wait(self,predicate,seconds,what):
        until=time.monotonic()+seconds
        while rclpy.ok() and time.monotonic()<until:
            rclpy.spin_once(self,timeout_sec=.1)
            if predicate():return
        raise RuntimeError(f'Timeout: {what}; last status {self.status!r}, height {self.height}')
    def at(self,f):return self.floor==f and self.status.startswith('IDLE') and self.height is not None and abs(self.height-4.5*(f-1))<.04
    def run(self,loaded,timeout):
        self.wait(lambda:self.pub.get_subscription_count()>0 and self.at(1) and self.car is not None,timeout,'initial floor 1 / vehicle')
        before=(self.car.x,self.car.y,self.car.z)
        if loaded and not (49.9<before[0]<51.1 and abs(before[1])<.35):raise RuntimeError('For --loaded spawn at x=50.53 y=0 on floor 1')
        if not loaded and before[0]>45:raise RuntimeError('For empty check keep vehicle well away from lift')
        for f in (2,3,1):
            msg=Int32();msg.data=f;self.pub.publish(msg)
            self.wait(lambda:self.at(f),timeout,f'floor {f} IDLE and level')
            self.wait(lambda:self.car is not None and abs(self.car.z-before[2]-(4.5*(f-1) if loaded else 0))<.10,timeout,f'car height at floor {f}')
            if math.hypot(self.car.x-before[0],self.car.y-before[1])>.30:raise RuntimeError('Vehicle drifted horizontally by >0.30 m')
            print(f'PASS floor {f}, platform={self.height:.3f}, vehicle z={self.car.z:.3f}',flush=True)
        print('PASS loaded hoist' if loaded else 'PASS empty hoist',flush=True)


def main():
    p=argparse.ArgumentParser();p.add_argument('--loaded',action='store_true');p.add_argument('--timeout',type=float,default=180.);args=p.parse_args()
    rclpy.init();n=Probe()
    try:n.run(args.loaded,args.timeout)
    finally:n.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
