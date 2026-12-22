#!/usr/bin/env python3
"""Simulation-only interface for the message generation in the supplied 0.52 launch tree."""
import sys
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from anlorx_four_wheel_control_adapter.adapter import FourWheelAdapter
from autoware_vehicle_msgs.msg import (
    ControlModeReport, GearCommand, GearReport, HazardLightsCommand, HazardLightsReport,
    TurnIndicatorsCommand, TurnIndicatorsReport)
from autoware_vehicle_msgs.srv import ControlModeCommand

from four_ws_gazebo.model import parameters
from kinematics import geometry
from interface_instance import InstanceAlreadyRunning, exclusive_interface

CMD = '/control/command/'
REPORT = '/vehicle/status/'


class Interface(FourWheelAdapter):
    def __init__(self):
        cfg = Path(get_package_share_directory('four_ws_vehicle_description'))/'config/vehicle_info.param.yaml'
        urdf = Path(get_package_share_directory('four_ws_gazebo'))/'urdf/four_ws.urdf'
        super().__init__('gazebo_vehicle_interface',
                         geometry(urdf, parameters(cfg)['/**']['ros__parameters']), simulation=True)
        self.mode = ControlModeReport.MANUAL
        self.gear = GearReport.PARK
        self.turn = TurnIndicatorsReport.DISABLE
        self.hazard = HazardLightsReport.DISABLE
        self.state_pubs = [(self.create_publisher(cls, REPORT+topic, 5), cls, field, attr) for
                           cls,topic,field,attr in (
                               (GearReport,'gear_status','report','gear'),
                               (ControlModeReport,'control_mode','mode','mode'),
                               (TurnIndicatorsReport,'turn_indicators_status','report','turn'),
                               (HazardLightsReport,'hazard_lights_status','report','hazard')) if self.stock]
        if self.stock:
            self.create_service(ControlModeCommand, '/control/control_mode_request', self.on_mode)
            self.create_subscription(GearCommand, CMD+'gear_cmd', self.on_gear, 5)
            self.create_subscription(TurnIndicatorsCommand, CMD+'turn_indicators_cmd',
                                     lambda msg: self.set_lights('turn', msg), 5)
            self.create_subscription(HazardLightsCommand, CMD+'hazard_lights_cmd',
                                     lambda msg: self.set_lights('hazard', msg), 5)
        self.create_timer(0.05, self.reports)

    def on_mode(self, req, response):
        response.success = req.mode in (req.AUTONOMOUS, req.MANUAL, req.NO_COMMAND)
        if response.success and req.mode != req.NO_COMMAND:
            self.mode = req.mode
            if self.mode == ControlModeReport.MANUAL:
                self.stop()
        return response

    def set_lights(self, name, msg):
        if msg.command != msg.NO_COMMAND:
            setattr(self, name, msg.command)

    def on_gear(self, msg):
        if msg.command != GearCommand.NONE and msg.command != self.gear:
            self.stop()
            self.gear = msg.command

    def reports(self):
        now = self.get_clock().now()
        self.check_clock()
        for pub,cls,field,attr in self.state_pubs:
            msg = cls()
            msg.stamp = now.to_msg()
            setattr(msg,field,getattr(self,attr))
            pub.publish(msg)


def main():
    # Acquire before rclpy.init()/Interface(): a rejected duplicate must never
    # register a ROS node, publisher, subscription or service.
    try:
        with exclusive_interface():
            rclpy.init()
            node = None
            try:
                node = Interface()
                rclpy.spin(node)
            except KeyboardInterrupt:
                pass
            finally:
                try:
                    if node is not None:
                        node.destroy_node()
                finally:
                    if rclpy.ok():
                        rclpy.shutdown()
    except InstanceAlreadyRunning as exc:
        print(f'[gazebo_vehicle_interface] ERROR: {exc}', file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
