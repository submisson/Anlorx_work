#!/usr/bin/env python3
"""Hold/repeat a key to move; release for deadman stop. POSIX terminal only."""
import argparse
import select
import sys
import termios
import time
import tty
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32


def main():
    p=argparse.ArgumentParser();p.add_argument('--speed',type=float,default=.5);p.add_argument('--yaw-rate',type=float,default=.4);args=p.parse_args()
    if not 0<args.speed<=1.2 or not 0<args.yaw_rate<=.8:p.error('speed in (0,1.2], yaw-rate in (0,.8]')
    if not sys.stdin.isatty():p.error('Run in an interactive terminal')
    rclpy.init();node=rclpy.create_node('mall_teleop');pub=node.create_publisher(Twist,'/cmd_vel',10);lift=node.create_publisher(Int32,'/mall/lift/target_floor',10)
    moves={'w':(1,0,0),'s':(-1,0,0),'a':(0,1,0),'d':(0,-1,0),'q':(0,0,1),'e':(0,0,-1),' ': (0,0,0)}
    print('W/S forward/back | A/D sideways left/right | Q/E spin | SPACE stop | 1/2/3 lift floor | X quit\nHold or repeatedly press keys to move; release to stop. Stop fully before selecting a floor.',flush=True)
    fd=sys.stdin.fileno();old=termios.tcgetattr(fd);cmd=Twist();last=0.
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            ready,_,_=select.select([sys.stdin],[],[],.05)
            if ready:
                key=sys.stdin.read(1).lower()
                if key in ('x','\x03',''):break
                if key in moves:
                    a,b,c=moves[key];cmd=Twist();cmd.linear.x=a*args.speed;cmd.linear.y=b*args.speed;cmd.angular.z=c*args.yaw_rate;last=time.monotonic()
                elif key in '123':
                    cmd=Twist();last=0.;pub.publish(cmd);m=Int32();m.data=int(key);lift.publish(m);print(f'\r\nRequested floor {key} (if stopped and IDLE)',flush=True)
            if time.monotonic()-last>.32:cmd=Twist()
            pub.publish(cmd);rclpy.spin_once(node,timeout_sec=0.)
    except KeyboardInterrupt:pass
    finally:
        termios.tcsetattr(fd,termios.TCSADRAIN,old)
        if rclpy.ok():pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
