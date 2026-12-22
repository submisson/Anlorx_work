#ifndef NMODEL_H
#define NMODEL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifndef EINVAL
#    define EINVAL 22
#endif

/* Frame ids. */
#define NMODEL_UVS_VCU_COMBINESIGCMD_FRAME_ID (0x71au)
#define NMODEL_VCU_UVS_STATEFEEDBACK_FRAME_ID (0x71bu)
#define NMODEL_VCU_UVS_CMD1_FRAME_ID (0x72au)
#define NMODEL_UVS_VCU_STATEFEEDBACK_FRAME_ID (0x72bu)
#define NMODEL_UVS_VCU_THROTTLE_CMD_FRAME_ID (0x73au)
#define NMODEL_VCU_DRIVE_STS_FRAME_ID (0x73bu)
#define NMODEL_UVS_VCU_STEERING_CMD_FRAME_ID (0x74au)
#define NMODEL_VCU_STEER_STS_FRAME_ID (0x74bu)
#define NMODEL_VCU_REMOTE_STS_FRAME_ID (0x75bu)

/* Frame lengths in bytes. */
#define NMODEL_UVS_VCU_COMBINESIGCMD_LENGTH (8u)
#define NMODEL_VCU_UVS_STATEFEEDBACK_LENGTH (8u)
#define NMODEL_VCU_UVS_CMD1_LENGTH (8u)
#define NMODEL_UVS_VCU_STATEFEEDBACK_LENGTH (8u)
#define NMODEL_UVS_VCU_THROTTLE_CMD_LENGTH (8u)
#define NMODEL_VCU_DRIVE_STS_LENGTH (8u)
#define NMODEL_UVS_VCU_STEERING_CMD_LENGTH (8u)
#define NMODEL_VCU_STEER_STS_LENGTH (8u)
#define NMODEL_VCU_REMOTE_STS_LENGTH (8u)

/* Extended or standard frame types. */
#define NMODEL_UVS_VCU_COMBINESIGCMD_IS_EXTENDED (0)
#define NMODEL_VCU_UVS_STATEFEEDBACK_IS_EXTENDED (0)
#define NMODEL_VCU_UVS_CMD1_IS_EXTENDED (0)
#define NMODEL_UVS_VCU_STATEFEEDBACK_IS_EXTENDED (0)
#define NMODEL_UVS_VCU_THROTTLE_CMD_IS_EXTENDED (0)
#define NMODEL_VCU_DRIVE_STS_IS_EXTENDED (0)
#define NMODEL_UVS_VCU_STEERING_CMD_IS_EXTENDED (0)
#define NMODEL_VCU_STEER_STS_IS_EXTENDED (0)
#define NMODEL_VCU_REMOTE_STS_IS_EXTENDED (0)

/* Frame cycle times in milliseconds. */
#define NMODEL_UVS_VCU_COMBINESIGCMD_CYCLE_TIME_MS (20u)
#define NMODEL_VCU_UVS_STATEFEEDBACK_CYCLE_TIME_MS (20u)
#define NMODEL_VCU_UVS_CMD1_CYCLE_TIME_MS (20u)
#define NMODEL_UVS_VCU_STATEFEEDBACK_CYCLE_TIME_MS (20u)
#define NMODEL_UVS_VCU_THROTTLE_CMD_CYCLE_TIME_MS (20u)
#define NMODEL_VCU_DRIVE_STS_CYCLE_TIME_MS (20u)
#define NMODEL_UVS_VCU_STEERING_CMD_CYCLE_TIME_MS (20u)
#define NMODEL_VCU_STEER_STS_CYCLE_TIME_MS (20u)
#define NMODEL_VCU_REMOTE_STS_CYCLE_TIME_MS (100u)

/* Signal choices. */


/* Frame Names. */
#define NMODEL_UVS_VCU_COMBINESIGCMD_NAME "UVS_VCU_CombineSigCmd"
#define NMODEL_VCU_UVS_STATEFEEDBACK_NAME "VCU_UVS_StateFeedback"
#define NMODEL_VCU_UVS_CMD1_NAME "VCU_UVS_Cmd1"
#define NMODEL_UVS_VCU_STATEFEEDBACK_NAME "UVS_VCU_StateFeedback"
#define NMODEL_UVS_VCU_THROTTLE_CMD_NAME "UVS_VCU_Throttle_Cmd"
#define NMODEL_VCU_DRIVE_STS_NAME "VCU_Drive_Sts"
#define NMODEL_UVS_VCU_STEERING_CMD_NAME "UVS_VCU_Steering_Cmd"
#define NMODEL_VCU_STEER_STS_NAME "VCU_Steer_Sts"
#define NMODEL_VCU_REMOTE_STS_NAME "VCU_Remote_Sts"

/* Signal Names. */
#define NMODEL_UVS_VCU_COMBINESIGCMD_RESERVE_NAME "Reserve"
#define NMODEL_UVS_VCU_COMBINESIGCMD_UVS_TLEFT_NAME "UVS_TLEFT"
#define NMODEL_UVS_VCU_COMBINESIGCMD_UVS_TRIGHT_NAME "UVS_TRIGHT"
#define NMODEL_UVS_VCU_COMBINESIGCMD_UVS_WL_NAME "UVS_WL"
#define NMODEL_UVS_VCU_COMBINESIGCMD_UVS_TAILLIGHT_NAME "UVS_Taillight"
#define NMODEL_UVS_VCU_COMBINESIGCMD_UVS_LOBM_NAME "UVS_LOBM"
#define NMODEL_UVS_VCU_COMBINESIGCMD_LIFT_FZERO_NAME "LIFT_FZero"
#define NMODEL_UVS_VCU_COMBINESIGCMD_LIFT_RZERO_NAME "LIFT_RZero"
#define NMODEL_UVS_VCU_COMBINESIGCMD_UVS_PLUGFL_CMD_NAME "UVS_PLUGFL_CMD"
#define NMODEL_UVS_VCU_COMBINESIGCMD_UVS_PLUGRL_CMD_NAME "UVS_PLUGRL_CMD"
#define NMODEL_UVS_VCU_COMBINESIGCMD_UVS_PLUGFR_CMD_NAME "UVS_PLUGFR_CMD"
#define NMODEL_UVS_VCU_COMBINESIGCMD_UVS_PLUGRR_CMD_NAME "UVS_PLUGRR_CMD"
#define NMODEL_UVS_VCU_COMBINESIGCMD_UVS_FLIFT_CMD_NAME "UVS_FLIFT_CMD"
#define NMODEL_UVS_VCU_COMBINESIGCMD_UVS_RLIFT_CMD_NAME "UVS_RLIFT_CMD"
#define NMODEL_UVS_VCU_COMBINESIGCMD_COMBINESIG_ROLLINGCOUNTER_NAME "CombineSig_RollingCounter"
#define NMODEL_VCU_UVS_STATEFEEDBACK_ESTOP_BUTTONSTS_NAME "Estop_ButtonSts"
#define NMODEL_VCU_UVS_STATEFEEDBACK_TOGGLE_SWITCHSTS_NAME "Toggle_SwitchSts"
#define NMODEL_VCU_UVS_STATEFEEDBACK_PHOTOELECTRIC_SENSORSTS_NAME "Photoelectric_SensorSts"
#define NMODEL_VCU_UVS_STATEFEEDBACK_LIFTUP_SWITCHSTS_NAME "LiftUP_SwitchSts"
#define NMODEL_VCU_UVS_STATEFEEDBACK_LIFTDOWN_SWITCHSTS_NAME "LiftDown_SwitchSts"
#define NMODEL_VCU_UVS_STATEFEEDBACK_EDGE_RELEASESTS_NAME "Edge_ReleaseSts"
#define NMODEL_VCU_UVS_STATEFEEDBACK_LIMIT_SENSORSTS_NAME "Limit_SensorSts"
#define NMODEL_VCU_UVS_STATEFEEDBACK_TOPLEFT_SENSORSTS_NAME "TopLeft_SensorSts"
#define NMODEL_VCU_UVS_STATEFEEDBACK_BOTTOMLEFT_SENSORSTS_NAME "BottomLeft_SensorSts"
#define NMODEL_VCU_UVS_STATEFEEDBACK_TOPRIGHT_SENSORSTS_NAME "TopRight_SensorSts"
#define NMODEL_VCU_UVS_STATEFEEDBACK_BOTTOMRIGHT_SENSORSTS_NAME "BottomRight_SensorSts"
#define NMODEL_VCU_UVS_STATEFEEDBACK_MODE_SWITCHSTS_NAME "Mode_SwitchSts"
#define NMODEL_VCU_UVS_STATEFEEDBACK_VCU_TLEFT_NAME "VCU_TLEFT"
#define NMODEL_VCU_UVS_STATEFEEDBACK_VCU_TRIGHT_NAME "VCU_TRIGHT"
#define NMODEL_VCU_UVS_STATEFEEDBACK_VCU_WL_NAME "VCU_WL"
#define NMODEL_VCU_UVS_STATEFEEDBACK_VCU_GREEN_NAME "VCU_Green"
#define NMODEL_VCU_UVS_STATEFEEDBACK_VCU_YELLOW_NAME "VCU_Yellow"
#define NMODEL_VCU_UVS_STATEFEEDBACK_VCU_RED_NAME "VCU_Red"
#define NMODEL_VCU_UVS_STATEFEEDBACK_VCU_TAILLIGHT_NAME "VCU_Taillight"
#define NMODEL_VCU_UVS_STATEFEEDBACK_VCU_RUNNING_NAME "VCU_Running"
#define NMODEL_VCU_UVS_STATEFEEDBACK_FL_MCUFAULT_NAME "FL_MCUFault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_RL_MCUFAULT_NAME "RL_MCUFault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_FR_MCUFAULT_NAME "FR_MCUFault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_RR_MCUFAULT_NAME "RR_MCUFault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_FL_EPSFAULT_NAME "FL_EPSFault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_RL_EPSFAULT_NAME "RL_EPSFault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_FR_EPSFAULT_NAME "FR_EPSFault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_RR_EPSFAULT_NAME "RR_EPSFault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_F_LIFTFAULT_NAME "F_LiftFault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_R_LIFTFAULT_NAME "R_LiftFault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_PLUG_FLFAULT_NAME "Plug_FLFault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_PLUG_RLFAULT_NAME "Plug_RLFault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_PLUG_FRFAULT_NAME "Plug_FRFault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_PLUG_RRFAULT_NAME "Plug_RRFault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_BMS_FAULT_NAME "BMS_Fault"
#define NMODEL_VCU_UVS_STATEFEEDBACK_VCU_CHARGESTATE_NAME "VCU_ChargeState"
#define NMODEL_VCU_UVS_STATEFEEDBACK_VCU_SOC_NAME "VCU_SOC"
#define NMODEL_VCU_UVS_STATEFEEDBACK_STATECMD1_ROLLINGCOUNTER_NAME "StateCmd1_RollingCounter"
#define NMODEL_VCU_UVS_CMD1_VCU_UVS_POWERONCMD_NAME "VCU_UVS_PowerOnCmd"
#define NMODEL_VCU_UVS_CMD1_VCU_UVS_POWEROFFCMD_NAME "VCU_UVS_PowerOffCmd"
#define NMODEL_VCU_UVS_CMD1_CMD1_ROLLINGCOUNTER_NAME "Cmd1_RollingCounter"
#define NMODEL_UVS_VCU_STATEFEEDBACK_UVS_MODE_NAME "UVS_Mode"
#define NMODEL_UVS_VCU_STATEFEEDBACK_UVS_STATE_ROLLINGCOUNTER_NAME "UVS_State_RollingCounter"
#define NMODEL_UVS_VCU_THROTTLE_CMD_UVS_FLMCU_CMD_NAME "UVS_FLMCU_CMD"
#define NMODEL_UVS_VCU_THROTTLE_CMD_UVS_RLMCU_CMD_NAME "UVS_RLMCU_CMD"
#define NMODEL_UVS_VCU_THROTTLE_CMD_UVS_FRMCU_CMD_NAME "UVS_FRMCU_CMD"
#define NMODEL_UVS_VCU_THROTTLE_CMD_UVS_RRMCU_CMD_NAME "UVS_RRMCU_CMD"
#define NMODEL_VCU_DRIVE_STS_UVS_FLMCU_SPEED_NAME "UVS_FLMCU_Speed"
#define NMODEL_VCU_DRIVE_STS_UVS_RLMCU_SPEED_NAME "UVS_RLMCU_Speed"
#define NMODEL_VCU_DRIVE_STS_UVS_FRMCU_SPEED_NAME "UVS_FRMCU_Speed"
#define NMODEL_VCU_DRIVE_STS_UVS_RRMCU_SPEED_NAME "UVS_RRMCU_Speed"
#define NMODEL_UVS_VCU_STEERING_CMD_UVS_FLEPS_CMD_NAME "UVS_FLEPS_CMD"
#define NMODEL_UVS_VCU_STEERING_CMD_UVS_RLEPS_CMD_NAME "UVS_RLEPS_CMD"
#define NMODEL_UVS_VCU_STEERING_CMD_UVS_FREPS_CMD_NAME "UVS_FREPS_CMD"
#define NMODEL_UVS_VCU_STEERING_CMD_UVS_RREPS_CMD_NAME "UVS_RREPS_CMD"
#define NMODEL_VCU_STEER_STS_UVS_FLEPS_ANGLE_NAME "UVS_FLEPS_Angle"
#define NMODEL_VCU_STEER_STS_UVS_RLEPS_ANGLE_NAME "UVS_RLEPS_Angle"
#define NMODEL_VCU_STEER_STS_UVS_FREPS_ANGLE_NAME "UVS_FREPS_Angle"
#define NMODEL_VCU_STEER_STS_UVS_RREPS_ANGLE_NAME "UVS_RREPS_Angle"
#define NMODEL_VCU_REMOTE_STS_REMOTE_CHANNELA_NAME "Remote_ChannelA"
#define NMODEL_VCU_REMOTE_STS_REMOTE_CHANNEL2_NAME "Remote_Channel2"
#define NMODEL_VCU_REMOTE_STS_REMOTE_CHANNEL3_NAME "Remote_Channel3"
#define NMODEL_VCU_REMOTE_STS_REMOTE_CHANNEL4_NAME "Remote_Channel4"
#define NMODEL_VCU_REMOTE_STS_REMOTE_CHANNEL5_NAME "Remote_Channel5"
#define NMODEL_VCU_REMOTE_STS_REMOTE_CHANNEL6_NAME "Remote_Channel6"
#define NMODEL_VCU_REMOTE_STS_REMOTE_CHANNEL7_NAME "Remote_Channel7"
#define NMODEL_VCU_REMOTE_STS_REMOTE_CHANNEL8_NAME "Remote_Channel8"

/**
 * Signals in message UVS_VCU_CombineSigCmd.
 *
 * All signal values are as on the CAN bus.
 */
struct nmodel_uvs_vcu_combinesigcmd_t {
    /**
     * Range: 0..15 (0..15 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t reserve;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t uvs_tleft;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t uvs_tright;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t uvs_wl;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t uvs_taillight;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t uvs_lobm;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t lift_fzero;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t lift_rzero;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t uvs_plugfl_cmd;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t uvs_plugrl_cmd;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t uvs_plugfr_cmd;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t uvs_plugrr_cmd;

    /**
     * Range: 0..255 (0..255 cm)
     * Scale: 1
     * Offset: 0
     */
    uint8_t uvs_plug_en;
    
    uint8_t uvs_flift_en;

    /**
     * Range: 0..255 (0..255 cm)
     * Scale: 1
     * Offset: 0
     */
    uint8_t uvs_rlift_en;
    uint8_t uvs_lift_cmd;
    /**
     * Range: 0..15 (0..15 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t combinesig_rollingcounter;
};

/**
 * Signals in message VCU_UVS_StateFeedback.
 *
 * All signal values are as on the CAN bus.
 */
struct nmodel_vcu_uvs_statefeedback_t {
    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t estop_buttonsts;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t toggle_switchsts;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t photoelectric_sensorsts;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t liftup_switchsts;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t liftdown_switchsts;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t edge_releasests;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t limit_sensorsts;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t topleft_sensorsts;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t bottomleft_sensorsts;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t topright_sensorsts;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t bottomright_sensorsts;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t mode_switchsts;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t vcu_tleft;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t vcu_tright;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t vcu_wl;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t vcu_green;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t vcu_yellow;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t vcu_red;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t vcu_taillight;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t vcu_running;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t fl_mcufault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t rl_mcufault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t fr_mcufault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t rr_mcufault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t fl_epsfault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t rl_epsfault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t fr_epsfault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t rr_epsfault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t f_liftfault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t r_liftfault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t plug_flfault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t plug_rlfault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t plug_frfault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t plug_rrfault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t bms_fault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t vcu_chargestate;

    /**
     * Range: 0..255 (0..255 %)
     * Scale: 1
     * Offset: 0
     */
    uint8_t vcu_soc;

    /**
     * Range: 0..15 (0..15 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t statecmd1_rollingcounter;
};

/**
 * Signals in message VCU_UVS_Cmd1.
 *
 * All signal values are as on the CAN bus.
 */
struct nmodel_vcu_uvs_cmd1_t {
    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t vcu_uvs_poweroncmd;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t vcu_uvs_poweroffcmd;

    int16_t vcu_uvs_flift;

    int16_t vcu_uvs_rlift;

    
    uint8_t vcu_uvs_plugfl_st;
    uint8_t vcu_uvs_plugrl_st;
    uint8_t vcu_uvs_plugfr_st;
    uint8_t vcu_uvs_plugrr_st;

    /**
     * Range: 0..15 (0..15 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t cmd1_rollingcounter;
    
};

/**
 * Signals in message UVS_VCU_StateFeedback.
 *
 * All signal values are as on the CAN bus.
 */
struct nmodel_uvs_vcu_statefeedback_t {
    /**
     * Range: 0..15 (0..15 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t uvs_mode;

    /**
     * Range: 0..15 (0..15 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t uvs_state_rollingcounter;
};

/**
 * Signals in message UVS_VCU_Throttle_Cmd.
 *
 * All signal values are as on the CAN bus.
 */
struct nmodel_uvs_vcu_throttle_cmd_t {
    /**
     * Range: -3000..3000 (-3000..3000 r/min)
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_flmcu_cmd;

    /**
     * Range: -3000..3000 (-3000..3000 r/min)
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_rlmcu_cmd;

    /**
     * Range: -3000..3000 (-3000..3000 r/min)
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_frmcu_cmd;

    /**
     * Range: -3000..3000 (-3000..3000 r/min)
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_rrmcu_cmd;
};

/**
 * Signals in message VCU_Drive_Sts.
 *
 * All signal values are as on the CAN bus.
 */
struct nmodel_vcu_drive_sts_t {
    /**
     * Range: -3000..3000 (-3000..3000 r/min)
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_flmcu_speed;

    /**
     * Range: -3000..3000 (-3000..3000 r/min)
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_rlmcu_speed;

    /**
     * Range: -3000..3000 (-3000..3000 r/min)
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_frmcu_speed;

    /**
     * Range: -3000..3000 (-3000..3000 r/min)
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_rrmcu_speed;
};

/**
 * Signals in message UVS_VCU_Steering_Cmd.
 *
 * All signal values are as on the CAN bus.
 */
struct nmodel_uvs_vcu_steering_cmd_t {
    /**
     * Range: -90..90 (-90..90 度(°))
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_fleps_cmd;

    /**
     * Range: -90..90 (-90..90 度(°))
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_rleps_cmd;

    /**
     * Range: -90..90 (-90..90 度(°))
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_freps_cmd;

    /**
     * Range: -90..90 (-90..90 度(°))
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_rreps_cmd;
};

/**
 * Signals in message VCU_Steer_Sts.
 *
 * All signal values are as on the CAN bus.
 */
struct nmodel_vcu_steer_sts_t {
    /**
     * Range: -90..90 (-90..90 度(°))
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_fleps_angle;

    /**
     * Range: -90..90 (-90..90 度(°))
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_rleps_angle;

    /**
     * Range: -90..90 (-90..90 度(°))
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_freps_angle;

    /**
     * Range: -90..90 (-90..90 度(°))
     * Scale: 1
     * Offset: 0
     */
    int16_t uvs_rreps_angle;
};

/**
 * Signals in message VCU_Remote_Sts.
 *
 * All signal values are as on the CAN bus.
 */
struct nmodel_vcu_remote_sts_t {
    /**
     * Range: -100..100 (-100..100 -)
     * Scale: 1
     * Offset: 0
     */
    int8_t remote_channela;

    /**
     * Range: -100..100 (-100..100 -)
     * Scale: 1
     * Offset: 0
     */
    int8_t remote_channel2;

    /**
     * Range: -100..100 (-100..100 -)
     * Scale: 1
     * Offset: 0
     */
    int8_t remote_channel3;

    /**
     * Range: -100..100 (-100..100 -)
     * Scale: 1
     * Offset: 0
     */
    int8_t remote_channel4;

    /**
     * Range: -100..100 (-100..100 -)
     * Scale: 1
     * Offset: 0
     */
    int8_t remote_channel5;

    /**
     * Range: -100..100 (-100..100 -)
     * Scale: 1
     * Offset: 0
     */
    int8_t remote_channel6;

    /**
     * Range: -100..100 (-100..100 -)
     * Scale: 1
     * Offset: 0
     */
    int8_t remote_channel7;

    /**
     * Range: -100..100 (-100..100 -)
     * Scale: 1
     * Offset: 0
     */
    int8_t remote_channel8;
};

/**
 * Pack message UVS_VCU_CombineSigCmd.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int nmodel_uvs_vcu_combinesigcmd_pack(
    uint8_t *dst_p,
    const struct nmodel_uvs_vcu_combinesigcmd_t *src_p,
    size_t size);

/**
 * Unpack message UVS_VCU_CombineSigCmd.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int nmodel_uvs_vcu_combinesigcmd_unpack(
    struct nmodel_uvs_vcu_combinesigcmd_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from UVS_VCU_CombineSigCmd.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int nmodel_uvs_vcu_combinesigcmd_init(struct nmodel_uvs_vcu_combinesigcmd_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_reserve_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_reserve_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_reserve_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_uvs_tleft_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_uvs_tleft_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_uvs_tleft_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_uvs_tright_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_uvs_tright_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_uvs_tright_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_uvs_wl_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_uvs_wl_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_uvs_wl_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_uvs_taillight_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_uvs_taillight_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_uvs_taillight_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_uvs_lobm_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_uvs_lobm_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_uvs_lobm_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_lift_fzero_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_lift_fzero_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_lift_fzero_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_lift_rzero_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_lift_rzero_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_lift_rzero_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_uvs_plugfl_cmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_uvs_plugfl_cmd_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_uvs_plugfl_cmd_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_uvs_plugrl_cmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_uvs_plugrl_cmd_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_uvs_plugrl_cmd_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_uvs_plugfr_cmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_uvs_plugfr_cmd_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_uvs_plugfr_cmd_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_uvs_plugrr_cmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_uvs_plugrr_cmd_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_uvs_plugrr_cmd_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_uvs_flift_cmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_uvs_flift_cmd_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_uvs_flift_cmd_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_uvs_rlift_cmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_uvs_rlift_cmd_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_uvs_rlift_cmd_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_combinesigcmd_combinesig_rollingcounter_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_combinesigcmd_combinesig_rollingcounter_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_combinesigcmd_combinesig_rollingcounter_is_in_range(uint8_t value);

/**
 * Pack message VCU_UVS_StateFeedback.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int nmodel_vcu_uvs_statefeedback_pack(
    uint8_t *dst_p,
    const struct nmodel_vcu_uvs_statefeedback_t *src_p,
    size_t size);

/**
 * Unpack message VCU_UVS_StateFeedback.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int nmodel_vcu_uvs_statefeedback_unpack(
    struct nmodel_vcu_uvs_statefeedback_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from VCU_UVS_StateFeedback.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int nmodel_vcu_uvs_statefeedback_init(struct nmodel_vcu_uvs_statefeedback_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_estop_buttonsts_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_estop_buttonsts_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_estop_buttonsts_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_toggle_switchsts_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_toggle_switchsts_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_toggle_switchsts_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_photoelectric_sensorsts_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_photoelectric_sensorsts_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_photoelectric_sensorsts_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_liftup_switchsts_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_liftup_switchsts_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_liftup_switchsts_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_liftdown_switchsts_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_liftdown_switchsts_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_liftdown_switchsts_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_edge_releasests_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_edge_releasests_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_edge_releasests_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_limit_sensorsts_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_limit_sensorsts_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_limit_sensorsts_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_topleft_sensorsts_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_topleft_sensorsts_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_topleft_sensorsts_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_bottomleft_sensorsts_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_bottomleft_sensorsts_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_bottomleft_sensorsts_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_topright_sensorsts_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_topright_sensorsts_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_topright_sensorsts_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_bottomright_sensorsts_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_bottomright_sensorsts_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_bottomright_sensorsts_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_mode_switchsts_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_mode_switchsts_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_mode_switchsts_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_vcu_tleft_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_vcu_tleft_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_vcu_tleft_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_vcu_tright_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_vcu_tright_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_vcu_tright_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_vcu_wl_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_vcu_wl_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_vcu_wl_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_vcu_green_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_vcu_green_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_vcu_green_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_vcu_yellow_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_vcu_yellow_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_vcu_yellow_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_vcu_red_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_vcu_red_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_vcu_red_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_vcu_taillight_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_vcu_taillight_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_vcu_taillight_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_vcu_running_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_vcu_running_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_vcu_running_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_fl_mcufault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_fl_mcufault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_fl_mcufault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_rl_mcufault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_rl_mcufault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_rl_mcufault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_fr_mcufault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_fr_mcufault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_fr_mcufault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_rr_mcufault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_rr_mcufault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_rr_mcufault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_fl_epsfault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_fl_epsfault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_fl_epsfault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_rl_epsfault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_rl_epsfault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_rl_epsfault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_fr_epsfault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_fr_epsfault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_fr_epsfault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_rr_epsfault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_rr_epsfault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_rr_epsfault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_f_liftfault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_f_liftfault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_f_liftfault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_r_liftfault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_r_liftfault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_r_liftfault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_plug_flfault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_plug_flfault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_plug_flfault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_plug_rlfault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_plug_rlfault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_plug_rlfault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_plug_frfault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_plug_frfault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_plug_frfault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_plug_rrfault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_plug_rrfault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_plug_rrfault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_bms_fault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_bms_fault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_bms_fault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_vcu_chargestate_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_vcu_chargestate_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_vcu_chargestate_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_vcu_soc_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_vcu_soc_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_vcu_soc_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_statefeedback_statecmd1_rollingcounter_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_statefeedback_statecmd1_rollingcounter_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_statefeedback_statecmd1_rollingcounter_is_in_range(uint8_t value);

/**
 * Pack message VCU_UVS_Cmd1.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int nmodel_vcu_uvs_cmd1_pack(
    uint8_t *dst_p,
    const struct nmodel_vcu_uvs_cmd1_t *src_p,
    size_t size);

/**
 * Unpack message VCU_UVS_Cmd1.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int nmodel_vcu_uvs_cmd1_unpack(
    struct nmodel_vcu_uvs_cmd1_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from VCU_UVS_Cmd1.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int nmodel_vcu_uvs_cmd1_init(struct nmodel_vcu_uvs_cmd1_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_cmd1_vcu_uvs_poweroncmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_cmd1_vcu_uvs_poweroncmd_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_cmd1_vcu_uvs_poweroncmd_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_cmd1_vcu_uvs_poweroffcmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_cmd1_vcu_uvs_poweroffcmd_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_cmd1_vcu_uvs_poweroffcmd_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_vcu_uvs_cmd1_cmd1_rollingcounter_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_uvs_cmd1_cmd1_rollingcounter_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_uvs_cmd1_cmd1_rollingcounter_is_in_range(uint8_t value);

/**
 * Pack message UVS_VCU_StateFeedback.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int nmodel_uvs_vcu_statefeedback_pack(
    uint8_t *dst_p,
    const struct nmodel_uvs_vcu_statefeedback_t *src_p,
    size_t size);

/**
 * Unpack message UVS_VCU_StateFeedback.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int nmodel_uvs_vcu_statefeedback_unpack(
    struct nmodel_uvs_vcu_statefeedback_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from UVS_VCU_StateFeedback.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int nmodel_uvs_vcu_statefeedback_init(struct nmodel_uvs_vcu_statefeedback_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_statefeedback_uvs_mode_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_statefeedback_uvs_mode_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_statefeedback_uvs_mode_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t nmodel_uvs_vcu_statefeedback_uvs_state_rollingcounter_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_statefeedback_uvs_state_rollingcounter_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_statefeedback_uvs_state_rollingcounter_is_in_range(uint8_t value);

/**
 * Pack message UVS_VCU_Throttle_Cmd.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int nmodel_uvs_vcu_throttle_cmd_pack(
    uint8_t *dst_p,
    const struct nmodel_uvs_vcu_throttle_cmd_t *src_p,
    size_t size);

/**
 * Unpack message UVS_VCU_Throttle_Cmd.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int nmodel_uvs_vcu_throttle_cmd_unpack(
    struct nmodel_uvs_vcu_throttle_cmd_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from UVS_VCU_Throttle_Cmd.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int nmodel_uvs_vcu_throttle_cmd_init(struct nmodel_uvs_vcu_throttle_cmd_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_uvs_vcu_throttle_cmd_uvs_flmcu_cmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_throttle_cmd_uvs_flmcu_cmd_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_throttle_cmd_uvs_flmcu_cmd_is_in_range(int16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_uvs_vcu_throttle_cmd_uvs_rlmcu_cmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_throttle_cmd_uvs_rlmcu_cmd_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_throttle_cmd_uvs_rlmcu_cmd_is_in_range(int16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_uvs_vcu_throttle_cmd_uvs_frmcu_cmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_throttle_cmd_uvs_frmcu_cmd_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_throttle_cmd_uvs_frmcu_cmd_is_in_range(int16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_uvs_vcu_throttle_cmd_uvs_rrmcu_cmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_throttle_cmd_uvs_rrmcu_cmd_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_throttle_cmd_uvs_rrmcu_cmd_is_in_range(int16_t value);

/**
 * Pack message VCU_Drive_Sts.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int nmodel_vcu_drive_sts_pack(
    uint8_t *dst_p,
    const struct nmodel_vcu_drive_sts_t *src_p,
    size_t size);

/**
 * Unpack message VCU_Drive_Sts.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int nmodel_vcu_drive_sts_unpack(
    struct nmodel_vcu_drive_sts_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from VCU_Drive_Sts.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int nmodel_vcu_drive_sts_init(struct nmodel_vcu_drive_sts_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_vcu_drive_sts_uvs_flmcu_speed_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_drive_sts_uvs_flmcu_speed_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_drive_sts_uvs_flmcu_speed_is_in_range(int16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_vcu_drive_sts_uvs_rlmcu_speed_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_drive_sts_uvs_rlmcu_speed_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_drive_sts_uvs_rlmcu_speed_is_in_range(int16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_vcu_drive_sts_uvs_frmcu_speed_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_drive_sts_uvs_frmcu_speed_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_drive_sts_uvs_frmcu_speed_is_in_range(int16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_vcu_drive_sts_uvs_rrmcu_speed_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_drive_sts_uvs_rrmcu_speed_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_drive_sts_uvs_rrmcu_speed_is_in_range(int16_t value);

/**
 * Pack message UVS_VCU_Steering_Cmd.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int nmodel_uvs_vcu_steering_cmd_pack(
    uint8_t *dst_p,
    const struct nmodel_uvs_vcu_steering_cmd_t *src_p,
    size_t size);

/**
 * Unpack message UVS_VCU_Steering_Cmd.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int nmodel_uvs_vcu_steering_cmd_unpack(
    struct nmodel_uvs_vcu_steering_cmd_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from UVS_VCU_Steering_Cmd.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int nmodel_uvs_vcu_steering_cmd_init(struct nmodel_uvs_vcu_steering_cmd_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_uvs_vcu_steering_cmd_uvs_fleps_cmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_steering_cmd_uvs_fleps_cmd_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_steering_cmd_uvs_fleps_cmd_is_in_range(int16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_uvs_vcu_steering_cmd_uvs_rleps_cmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_steering_cmd_uvs_rleps_cmd_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_steering_cmd_uvs_rleps_cmd_is_in_range(int16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_uvs_vcu_steering_cmd_uvs_freps_cmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_steering_cmd_uvs_freps_cmd_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_steering_cmd_uvs_freps_cmd_is_in_range(int16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_uvs_vcu_steering_cmd_uvs_rreps_cmd_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_uvs_vcu_steering_cmd_uvs_rreps_cmd_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_uvs_vcu_steering_cmd_uvs_rreps_cmd_is_in_range(int16_t value);

/**
 * Pack message VCU_Steer_Sts.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int nmodel_vcu_steer_sts_pack(
    uint8_t *dst_p,
    const struct nmodel_vcu_steer_sts_t *src_p,
    size_t size);

/**
 * Unpack message VCU_Steer_Sts.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int nmodel_vcu_steer_sts_unpack(
    struct nmodel_vcu_steer_sts_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from VCU_Steer_Sts.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int nmodel_vcu_steer_sts_init(struct nmodel_vcu_steer_sts_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_vcu_steer_sts_uvs_fleps_angle_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_steer_sts_uvs_fleps_angle_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_steer_sts_uvs_fleps_angle_is_in_range(int16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_vcu_steer_sts_uvs_rleps_angle_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_steer_sts_uvs_rleps_angle_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_steer_sts_uvs_rleps_angle_is_in_range(int16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_vcu_steer_sts_uvs_freps_angle_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_steer_sts_uvs_freps_angle_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_steer_sts_uvs_freps_angle_is_in_range(int16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int16_t nmodel_vcu_steer_sts_uvs_rreps_angle_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_steer_sts_uvs_rreps_angle_decode(int16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_steer_sts_uvs_rreps_angle_is_in_range(int16_t value);

/**
 * Pack message VCU_Remote_Sts.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int nmodel_vcu_remote_sts_pack(
    uint8_t *dst_p,
    const struct nmodel_vcu_remote_sts_t *src_p,
    size_t size);

/**
 * Unpack message VCU_Remote_Sts.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int nmodel_vcu_remote_sts_unpack(
    struct nmodel_vcu_remote_sts_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from VCU_Remote_Sts.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int nmodel_vcu_remote_sts_init(struct nmodel_vcu_remote_sts_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int8_t nmodel_vcu_remote_sts_remote_channela_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_remote_sts_remote_channela_decode(int8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_remote_sts_remote_channela_is_in_range(int8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int8_t nmodel_vcu_remote_sts_remote_channel2_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_remote_sts_remote_channel2_decode(int8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_remote_sts_remote_channel2_is_in_range(int8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int8_t nmodel_vcu_remote_sts_remote_channel3_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_remote_sts_remote_channel3_decode(int8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_remote_sts_remote_channel3_is_in_range(int8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int8_t nmodel_vcu_remote_sts_remote_channel4_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_remote_sts_remote_channel4_decode(int8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_remote_sts_remote_channel4_is_in_range(int8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int8_t nmodel_vcu_remote_sts_remote_channel5_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_remote_sts_remote_channel5_decode(int8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_remote_sts_remote_channel5_is_in_range(int8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int8_t nmodel_vcu_remote_sts_remote_channel6_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_remote_sts_remote_channel6_decode(int8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_remote_sts_remote_channel6_is_in_range(int8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int8_t nmodel_vcu_remote_sts_remote_channel7_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_remote_sts_remote_channel7_decode(int8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_remote_sts_remote_channel7_is_in_range(int8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
int8_t nmodel_vcu_remote_sts_remote_channel8_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double nmodel_vcu_remote_sts_remote_channel8_decode(int8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool nmodel_vcu_remote_sts_remote_channel8_is_in_range(int8_t value);


#ifdef __cplusplus
}
#endif

#endif