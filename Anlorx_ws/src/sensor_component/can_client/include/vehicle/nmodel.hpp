#ifndef _NMODEL_H_
#define _NMODEL_H_
#include <iostream>
#include <memory>
#include <ros/ros.h>
#include "vehicle/vehicle_interface.hpp"
#include "vehicle/nmodel_lib/skid_steer_controller.h"
#include "vehicle/nmodel_lib/canbase.hpp"
#include <autoware_msgs/Gear.h>
#include <autoware_msgs/VehicleCmd.h>
#include <autoware_msgs/VehicleStatus.h>
#include <autoware_msgs/Lane.h>
#include <autoware_can_msgs/CANInfo.h>
#include <autoware_can_msgs/CANPacket.h>
#include <autoware_remove_msgs/VehicleCmd.h>
#include <geometry_msgs/TwistStamped.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Int8.h>
#include <std_msgs/Bool.h>
#include <sensor_msgs/BatteryState.h>
#include <autoware_msgs/Vehicle_Ctrl_Status.h>
#include <autoware_msgs/CtrlPlugfl.h>
#include "autoware_msgs/RcsTaskInfo.h"
#include "ctrlo_plug/Ctrloplug.h"
#include <string>

struct uvs_plugfl
{
    int plug_en;
    bool f_left_;
    bool f_right_;
    bool r_left_;
    bool r_right_;

    float flift_en;
    float rlift_en;
    float lift_;
};

struct lght
{
    bool turn_left_;
    bool turn_right_;
    bool double_flicker;
    bool stop;
    bool run;
};

class NModelVehicle : public VehicleInferface
{
public:
    NModelVehicle();
    ~NModelVehicle();

    void vehicle_cmd(autoware_msgs::VehicleCmd msg);
    void vehicle_static(autoware_can_msgs::CANPacket msg); // 底盘状态反馈
    void run();

private:
    ros::NodeHandle nh_, private_nh_;
    ros::Publisher can_info_pub_, can_box_pub_, real_velocity_pub_, current_velocity_pub_,plugfl_state_pub_,car_inplace_pub_;
    ros::Timer aux_cmd_timer_;
    ros::Subscriber current_velocity_sub_, spd_ratio_sub, sub_final_waypoints_,
        sub_Trajectory_Cost, sub_GoalRemainingDistance, vehicle_raw_sub_,
        can_box_sub_,lqr_state_sub_,task_sub_,plug_ctrlo_sub_;
    std::shared_ptr<SkidSteerController> skid_controll_; // 四轮转向控制器
    autoware_can_msgs::CANInfo can_info_;
    ctrlo_plug::Ctrloplug ctrol_plug_;
    // 8 个关节 command topic publisher
    ros::Publisher steering_pos_pubs_[4];
    ros::Publisher wheel_vel_pubs_[4];
    int speed_ratio;
    int arrival_lqr;
    int plugfl_state = 2;//0卸货完成，1是取货完成，2空闲状态
    bool inplace = false;//车辆到达库位点位置反馈
    std::string task_type;
    int task_cmd;

    struct uvs_plugfl ctrol_plugfl_;
    struct lght ctrol_light_;
    
private:
    void ctrl_cmd_Vehicle(std::vector<double> pos_commands, std::vector<double> vel_commands);
    void ctrl_plugfl();
    void plugfl_init();
    void Ctorl_light(autoware_msgs::VehicleCmd msg);
    void publishCommands();
    void callbackSpeedRatio(const std_msgs::BoolConstPtr& msg);
    bool is_angle(std::vector<double> pos_commands, std::vector<double> vel_commands);
    void lqr_callback(const std_msgs::Int8ConstPtr& msg);
    void task_callback(const autoware_msgs::RcsTaskInfoConstPtr& msg);
    void plugfl_down(int time_count);
    void plugfl_up(int time_count);
    void plug_callback(const ctrlo_plug::CtrloplugConstPtr& msg);
    void aux_cmd_timer_callback(const ros::TimerEvent&);
    void publishCanPacket(uint32_t id, const uint8_t data[8], uint8_t len = 8);

};

#endif // NMODEL_H