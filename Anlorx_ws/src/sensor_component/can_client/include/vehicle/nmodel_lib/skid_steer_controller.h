#ifndef SKID_STEER_CONTROLLER_H
#define SKID_STEER_CONTROLLER_H

#include <geometry_msgs/Twist.h>
#include <std_msgs/Float64MultiArray.h>
#include <autoware_msgs/VehicleCmd.h>
#include <geometry_msgs/TwistStamped.h>
#include <autoware_can_msgs/CANInfo.h>

#include <math.h>
#include <vector>
#include <mutex>
#include <string>
#include <algorithm>
#include <iostream>

class SkidSteerController
{
public:
    SkidSteerController();

public:
    // Robot parameters
    double wheel_separation_;
    double wheel_base_;
    double wheel_radius_;
    double wheel_steering_y_offset_;
    double steering_track_;
    int flag = 0, flag1 = 0;

    // Control variables
    std::vector<double> pos_commands_; // rad (left_front, right_front, left_rear, right_rear)
    std::vector<double> vel_commands_; // km/h wheel linear speed (left_front, right_front, left_rear, right_rear)
    geometry_msgs::TwistStamped vel_msg_; // linear.x: km/h, angular.z: rad
    autoware_can_msgs::CANInfo can_info_back_;
    int mode_selection_;
    double X_icr_; // m; signed ICR lateral distance, + left-command, - right-command, inf for straight/in-phase

    // ---- Backward-compatible switching flags (legacy users: nmodel.cpp debug) ----
    // We no longer force speed=0 during mode switching; instead we do smooth transitions.
    // Keep these fields so other compilation units don't break.
    bool is_mode_switching_; // mapped to in_transition_
    int original_mode_;

    // Mode selection
    int target_mode_;

    // Thread safety
    std::mutex data_mutex_;

public:
    // control center
    void controlmodel(autoware_msgs::VehicleCmd msg, autoware_can_msgs::CANInfo can_info);
    void setEmergencyStop(bool active);

    // Mode determination
    void determineTargetMode(const std::string &frame_id, double angular_z);

    // Legacy mode switching APIs (kept for compatibility; internally uses smooth transition)
    bool checkZeroState(float current_speed, float current_angle);
    void startModeSwitch(int new_mode);
    bool updateModeSwitch(float current_speed, float current_angle);
    void processModeSelection(const std::string &frame_id, double angular_z);

    // Control modes (write pos_commands_ / vel_commands_kmh_)
    void oppositePhaseControl();
    void inPhaseControl();
    void pivotTurnControl();

    // Legacy: keep symbol, but does not hard-brake.
    void zeroStateControl();

    // Helper functions
    double hypot(double x, double y);
    double sign(double x);

    // Unit convention: rpm_to_speed outputs wheel linear speed km/h; speed_to_rpm inputs wheel linear speed km/h.
    float rpm_to_speed(float rpm);
    float speed_to_rpm(float wheel_kmh);

    float radians_to_degrees(float radians);
    float degrees_to_radians(float degrees);

private:
    // ====== internal state: wheel linear speed (km/h) ======
    std::vector<double> vel_commands_kmh_; // km/h wheel linear speed

    // ====== output smoothing ======
    std::vector<double> pos_filtered_;     // rad
    std::vector<double> vel_filtered_kmh_; // km/h wheel linear speed

    double dt_;        // controller period
    double steer_tau_; // steering LPF time constant
    double speed_tau_; // speed LPF time constant
    double acc_limit_; // km/h/s
    double dec_limit_; // km/h/s

    void applySmoothing(const std::vector<double> &pos_des_rad,
                        const std::vector<double> &vel_des_kmh);
    void hardStopControl();

    // ====== mode transition (no forced zero) ======
    int current_mode_;
    bool in_transition_;
    double transition_t_;
    double transition_duration_;

    // ====== pivot speed smoothing state ======
    double pivot_speed_cmd_kmh_;      // km/h
    double pivot_speed_feedback_kmh_; // km/h
    int pivot_stop_count_;
    bool emergency_stop_active_;

    // ====== in-phase angle alignment flag ======
    int angle_flag_;
    int angle_count_;

    // ====== opposite-phase heading-error PID ======
    double opposite_pid_kp_;
    double opposite_pid_ki_;
    double opposite_pid_kd_;
    double opposite_pid_integral_;
    double opposite_pid_prev_error_;
    double opposite_pid_prev_derivative_;
    bool opposite_pid_first_;
    double opposite_pid_integral_limit_;
    double opposite_pid_output_limit_rad_;
    double opposite_pid_input_limit_rad_;
    double opposite_pid_deadband_rad_;
    double opposite_pid_derivative_alpha_;


    // ====== optimized opposite-phase 4WS PID state ======
    // angular.z is vehicle/path heading error, rad. PID output is a signed
    // inner-wheel steering angle command, then four wheel angles/speeds are
    // derived from one common ICR to prevent the modules fighting each other.
    double opposite_error_lpf_rad_;
    double opposite_pid_output_filtered_rad_; // signed inner wheel steering angle, rad
    double opposite_curvature_cmd_;           // signed curvature, 1/m, kept for debug/compatibility
    bool opposite_curvature_first_;

    // ====== NEW: speed-hold strategy for PIVOT enter/exit ======
    bool speed_hold_active_;
    double speed_hold_t_;
    double speed_hold_duration_;
    double last_nonzero_vx_kmh_; // km/h
    double speed_hold_vx0_kmh_;   // km/h

    // thresholds
    double hold_trigger_vx_drop_kmh_; // km/h; treat smaller than this as "dropped to zero"
    double hold_min_last_vx_kmh_;     // km/h; only hold if last vx magnitude exceeds this

    // pivot hold shaping
    double pivot_hold_gain_; // how much of held km/h speed to inject as minimum pivot wheel speed

    void updateSpeedHold(bool transition_involves_pivot, double upstream_vx_kmh);
    double effectiveVx(double upstream_vx_kmh) const;
};

#endif