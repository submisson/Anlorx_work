#ifndef ant_H
#define ant_H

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
#define ant_IDS_DCU_0X14_A_FRAME_ID (0x14au)
#define ant_IDS_DCU_0X13_A_FRAME_ID (0x13au)
#define ant_IDS_DCU_0X12_A_FRAME_ID (0x12au)
#define ant_DCU_IDS_0X24_B_FRAME_ID (0x24bu)
#define ant_DCU_IDS_0X20_B_FRAME_ID (0x20bu)
#define ant_DCU_IDS_0X22_B_FRAME_ID (0x22bu)
#define ant_DCU_IDS_0X21_B_FRAME_ID (0x21bu)
#define ant_DCU_IDS_0X23_B_FRAME_ID (0x23bu)
#define ant_IDS_DCU_0X11_A_FRAME_ID (0x11au)
#define ant_IDS_DCU_0X10_A_FRAME_ID (0x10au)

/* Frame lengths in bytes. */
#define ant_IDS_DCU_0X14_A_LENGTH (8u)
#define ant_IDS_DCU_0X13_A_LENGTH (8u)
#define ant_IDS_DCU_0X12_A_LENGTH (8u)
#define ant_DCU_IDS_0X24_B_LENGTH (8u)
#define ant_DCU_IDS_0X20_B_LENGTH (8u)
#define ant_DCU_IDS_0X22_B_LENGTH (8u)
#define ant_DCU_IDS_0X21_B_LENGTH (8u)
#define ant_DCU_IDS_0X23_B_LENGTH (8u)
#define ant_IDS_DCU_0X11_A_LENGTH (8u)
#define ant_IDS_DCU_0X10_A_LENGTH (8u)

/* Extended or standard frame types. */
#define ant_IDS_DCU_0X14_A_IS_EXTENDED (0)
#define ant_IDS_DCU_0X13_A_IS_EXTENDED (0)
#define ant_IDS_DCU_0X12_A_IS_EXTENDED (0)
#define ant_DCU_IDS_0X24_B_IS_EXTENDED (0)
#define ant_DCU_IDS_0X20_B_IS_EXTENDED (0)
#define ant_DCU_IDS_0X22_B_IS_EXTENDED (0)
#define ant_DCU_IDS_0X21_B_IS_EXTENDED (0)
#define ant_DCU_IDS_0X23_B_IS_EXTENDED (0)
#define ant_IDS_DCU_0X11_A_IS_EXTENDED (0)
#define ant_IDS_DCU_0X10_A_IS_EXTENDED (0)

/* Frame cycle times in milliseconds. */
#define ant_IDS_DCU_0X14_A_CYCLE_TIME_MS (10u)
#define ant_IDS_DCU_0X13_A_CYCLE_TIME_MS (10u)
#define ant_IDS_DCU_0X12_A_CYCLE_TIME_MS (10u)
#define ant_DCU_IDS_0X24_B_CYCLE_TIME_MS (10u)
#define ant_DCU_IDS_0X20_B_CYCLE_TIME_MS (10u)
#define ant_DCU_IDS_0X22_B_CYCLE_TIME_MS (10u)
#define ant_DCU_IDS_0X21_B_CYCLE_TIME_MS (10u)
#define ant_DCU_IDS_0X23_B_CYCLE_TIME_MS (10u)
#define ant_IDS_DCU_0X11_A_CYCLE_TIME_MS (10u)
#define ant_IDS_DCU_0X10_A_CYCLE_TIME_MS (10u)

/* Signal choices. */


/* Frame Names. */
#define ant_IDS_DCU_0X14_A_NAME "IDS_DCU_0x14A"
#define ant_IDS_DCU_0X13_A_NAME "IDS_DCU_0x13A"
#define ant_IDS_DCU_0X12_A_NAME "IDS_DCU_0x12A"
#define ant_DCU_IDS_0X24_B_NAME "DCU_IDS_0x24B"
#define ant_DCU_IDS_0X20_B_NAME "DCU_IDS_0x20B"
#define ant_DCU_IDS_0X22_B_NAME "DCU_IDS_0x22B"
#define ant_DCU_IDS_0X21_B_NAME "DCU_IDS_0x21B"
#define ant_DCU_IDS_0X23_B_NAME "DCU_IDS_0x23B"
#define ant_IDS_DCU_0X11_A_NAME "IDS_DCU_0x11A"
#define ant_IDS_DCU_0X10_A_NAME "IDS_DCU_0x10A"

/* Signal Names. */
#define ant_IDS_DCU_0X14_A_IDS_DCU_0X14_A_HORN_CTRL_NAME "IDS_DCU_0x14A_HornCtrl"
#define ant_IDS_DCU_0X14_A_IDS_DCU_0X14_A_WARN_LIGHT_CTRL_NAME "IDS_DCU_0x14A_WarnLightCtrl"
#define ant_IDS_DCU_0X14_A_IDS_DCU_0X14_A_BRK_LIGHT_CTRL_NAME "IDS_DCU_0x14A_BrkLightCtrl"
#define ant_IDS_DCU_0X14_A_IDS_DCU_0X14_A_BEAM_LIGHT_CTRL_NAME "IDS_DCU_0x14A_BeamLightCtrl"
#define ant_IDS_DCU_0X14_A_IDS_DCU_0X14_A_TURN_LIGHT_CTRL_NAME "IDS_DCU_0x14A_TurnLightCtrl"
#define ant_IDS_DCU_0X14_A_IDS_DCU_0X14_A_LIGHT_CTRL_CNT_NAME "IDS_DCU_0x14A_LightCtrlCnt"
#define ant_IDS_DCU_0X14_A_IDS_DCU_0X14_A_LIGHT_CTRL_CKS_NAME "IDS_DCU_0x14A_LightCtrlCks"
#define ant_IDS_DCU_0X13_A_IDS_DCU_0X13_A_BRK_TKO_DIS_NAME "IDS_DCU_0x13A_BrkTkoDis"
#define ant_IDS_DCU_0X13_A_IDS_DCU_0X13_A_BRK_CTRL_ENA_NAME "IDS_DCU_0x13A_BrkCtrlEna"
#define ant_IDS_DCU_0X13_A_IDS_DCU_0X13_A_BRK_PED_TAR_NAME "IDS_DCU_0x13A_BrkPedTar"
#define ant_IDS_DCU_0X13_A_IDS_DCU_0X13_A_BRK_PED_INV_NAME "IDS_DCU_0x13A_BrkPedInv"
#define ant_IDS_DCU_0X13_A_IDS_DCU_0X13_A_BRK_PRE_TAR_NAME "IDS_DCU_0x13A_BrkPreTar"
#define ant_IDS_DCU_0X13_A_IDS_DCU_0X13_A_BRK_CTRL_CNT_NAME "IDS_DCU_0x13A_BrkCtrlCnt"
#define ant_IDS_DCU_0X13_A_IDS_DCU_0X13_A_BRK_CTRL_CKS_NAME "IDS_DCU_0x13A_BrkCtrlCks"

#define ant_IDS_DCU_0X12_A_IDS_DCU_0X12_A_ACC_CTRL_ENA_NAME "IDS_DCU_0x12A_AccCtrlEna"
#define ant_IDS_DCU_0X12_A_IDS_DCU_0X12_A_ACC_TKO_DIS_NAME "IDS_DCU_0x12A_AccTkoDis"
#define ant_IDS_DCU_0X12_A_IDS_DCU_0X12_A_ACC_CMD_MOD_SIG_NAME "IDS_DCU_0x12A_AccCmdModSig"
#define ant_IDS_DCU_0X12_A_IDS_DCU_0X12_A_R_MOTO_GEAR_TAR_NAME "IDS_DCU_0x12A_RMotoGearTar"
#define ant_IDS_DCU_0X12_A_IDS_DCU_0X12_A_L_MOTO_GEAR_TAR_NAME "IDS_DCU_0x12A_LMotoGearTar"
#define ant_IDS_DCU_0X12_A_IDS_DCU_0X12_A_R_MOTO_SPD_TAR_NAME "IDS_DCU_0x12A_RMotoSpdTar"
#define ant_IDS_DCU_0X12_A_IDS_DCU_0X12_A_L_MOTO_SPD_TAR_NAME "IDS_DCU_0x12A_LMotoSpdTar"
#define ant_IDS_DCU_0X12_A_IDS_DCU_0X12_A_ACC_CTRL_CNT_NAME "IDS_DCU_0x12A_AccCtrlCnt"
#define ant_IDS_DCU_0X12_A_IDS_DCU_0X12_A_ACC_CTRL_CKS_NAME "IDS_DCU_0x12A_AccCtrlCks"

#define ant_DCU_IDS_0X24_B_DCU_IDS_0X24_B_HORN_STAT_NAME "DCU_IDS_0x24B_HornStat"
#define ant_DCU_IDS_0X24_B_DCU_IDS_0X24_B_WARN_LIGHT_STAT_NAME "DCU_IDS_0x24B_WarnLightStat"
#define ant_DCU_IDS_0X24_B_DCU_IDS_0X24_B_BEAM_LIGHT_STAT_NAME "DCU_IDS_0x24B_BeamLightStat"
#define ant_DCU_IDS_0X24_B_DCU_IDS_0X24_B_TURN_LIGHT_STAT_NAME "DCU_IDS_0x24B_TurnLightStat"
#define ant_DCU_IDS_0X24_B_DCU_IDS_0X24_B_LIGHT_STAT_CNT_NAME "DCU_IDS_0x24B_LightStatCnt"
#define ant_DCU_IDS_0X24_B_DCU_IDS_0X24_B_LIGHT_STAT_CKS_NAME "DCU_IDS_0x24B_LightStatCks"
#define ant_DCU_IDS_0X20_B_DCU_IDS_0X20_B_EPB_STAT_NAME "DCU_IDS_0x20B_EPBStat"
#define ant_DCU_IDS_0X20_B_DCU_IDS_0X20_B_GEAR_STAT_NAME "DCU_IDS_0x20B_GearStat"
#define ant_DCU_IDS_0X20_B_DCU_IDS_0X20_B_VEH_MODE_STAT_NAME "DCU_IDS_0x20B_VehModeStat"
#define ant_DCU_IDS_0X20_B_DCU_IDS_0X20_B_VEH_FAULT_NAME "DCU_IDS_0x20B_VehFault"
#define ant_DCU_IDS_0X20_B_DCU_IDS_0X20_B_BATT_UDC_NAME "DCU_IDS_0x20B_BattUdc"
#define ant_DCU_IDS_0X20_B_DCU_IDS_0X20_B_BATT_SOC_NAME "DCU_IDS_0x20B_BattSOC"
#define ant_DCU_IDS_0X20_B_DCU_IDS_0X20_B_VEH_STAT_CNT_NAME "DCU_IDS_0x20B_VehStatCnt"
#define ant_DCU_IDS_0X20_B_DCU_IDS_0X20_B_VEH_STAT_CKS_NAME "DCU_IDS_0x20B_VehStatCks"

#define ant_DCU_IDS_0X22_B_DCU_IDS_0X22_B_ACC_MODE_STAT_NAME "DCU_IDS_0x22B_AccModeStat"
#define ant_DCU_IDS_0X22_B_DCU_IDS_0X22_B_ACC_FAULT_NAME "DCU_IDS_0x22B_AccFault"
#define ant_DCU_IDS_0X22_B_DCU_IDS_0X22_B_R_MOTO_GEAR_ACT_NAME "DCU_IDS_0x22B_RMotoGearAct"
#define ant_DCU_IDS_0X22_B_DCU_IDS_0X22_B_L_MOTO_GEAR_ACT_NAME "DCU_IDS_0x22B_LMotoGearAct"
#define ant_DCU_IDS_0X22_B_DCU_IDS_0X22_B_R_MOTO_SPD_ACT_NAME "DCU_IDS_0x22B_RMotoSpdAct"
#define ant_DCU_IDS_0X22_B_DCU_IDS_0X22_B_L_MOTO_SPD_ACT_NAME "DCU_IDS_0x22B_LMotoSpdAct"
#define ant_DCU_IDS_0X22_B_DCU_IDS_0X22_B_ACC_STAT_CNT_NAME "DCU_IDS_0x22B_AccStatCnt"
#define ant_DCU_IDS_0X22_B_DCU_IDS_0X22_B_ACC_STAT_CKS_NAME "DCU_IDS_0x22B_AccStatCks"



#define ant_DCU_IDS_0X21_B_DCU_IDS_0X21_B_STR_ANG_ACT_NAME "DCU_IDS_0x21B_StrAngAct"
#define ant_DCU_IDS_0X21_B_DCU_IDS_0X21_B_STR_ANG_RATE_ACT_NAME "DCU_IDS_0x21B_StrAngRateAct"
#define ant_DCU_IDS_0X21_B_DCU_IDS_0X21_B_STR_FAULT_NAME "DCU_IDS_0x21B_StrFault"
#define ant_DCU_IDS_0X21_B_DCU_IDS_0X21_B_STR_STAT_NAME "DCU_IDS_0x21B_StrStat"
#define ant_DCU_IDS_0X21_B_DCU_IDS_0X21_B_STR_STAT_CNT_NAME "DCU_IDS_0x21B_StrStatCnt"
#define ant_DCU_IDS_0X21_B_DCU_IDS_0X21_B_STR_STAT_CKS_NAME "DCU_IDS_0x21B_StrStatCks"
#define ant_DCU_IDS_0X23_B_DCU_IDS_0X23_B_BRK_STAT_NAME "DCU_IDS_0x23B_BrkStat"
#define ant_DCU_IDS_0X23_B_DCU_IDS_0X23_B_BRK_PED_ACT_NAME "DCU_IDS_0x23B_BrkPedAct"
#define ant_DCU_IDS_0X23_B_DCU_IDS_0X23_B_BRK_PRE_ACT_NAME "DCU_IDS_0x23B_BrkPreAct"
#define ant_DCU_IDS_0X23_B_DCU_IDS_0X23_B_BRK_FAULT_NAME "DCU_IDS_0x23B_BrkFault"
#define ant_DCU_IDS_0X23_B_DCU_IDS_0X23_B_BRK_LIGHT_STAT_NAME "DCU_IDS_0x23B_BrkLightStat"
#define ant_DCU_IDS_0X23_B_DCU_IDS_0X23_B_BRK_STAT_CNT_NAME "DCU_IDS_0x23B_BrkStatCnt"
#define ant_DCU_IDS_0X23_B_DCU_IDS_0X23_B_BRK_STAT_CKS_NAME "DCU_IDS_0x23B_BrkStatCks"
#define ant_IDS_DCU_0X11_A_IDS_DCU_0X11_A_STR_TKO_DIS_NAME "IDS_DCU_0x11A_StrTkoDis"
#define ant_IDS_DCU_0X11_A_IDS_DCU_0X11_A_STR_CTRL_ENA_NAME "IDS_DCU_0x11A_StrCtrlEna"can_client
#define ant_IDS_DCU_0X11_A_IDS_DCU_0X11_A_STR_ANG_TAR_NAME "IDS_DCU_0x11A_StrAngTar"
#define ant_IDS_DCU_0X11_A_IDS_DCU_0X11_A_STR_ANG_LIMIT_NAME "IDS_DCU_0x11A_StrAngLimit"
#define ant_IDS_DCU_0X11_A_IDS_DCU_0X11_A_STR_ANG_RATE_TAR_NAME "IDS_DCU_0x11A_StrAngRateTar"
#define ant_IDS_DCU_0X11_A_IDS_DCU_0X11_A_STR_CTRL_CNT_NAME "IDS_DCU_0x11A_StrCtrlCnt"
#define ant_IDS_DCU_0X11_A_IDS_DCU_0X11_A_STR_CTRL_CKS_NAME "IDS_DCU_0x11A_StrCtrlCks"
#define ant_IDS_DCU_0X10_A_IDS_DCU_0X10_A_EPB_CTRL_NAME "IDS_DCU_0x10A_EPBCtrl"
#define ant_IDS_DCU_0X10_A_IDS_DCU_0X10_A_GEAR_CTRL_NAME "IDS_DCU_0x10A_GearCtrl"
#define ant_IDS_DCU_0X10_A_IDS_DCU_0X10_A_VEH_MODE_CTRL_NAME "IDS_DCU_0x10A_VehModeCtrl"
#define ant_IDS_DCU_0X10_A_IDS_DCU_0X10_A_VEH_CTRL_CNT_NAME "IDS_DCU_0x10A_VehCtrlCnt"
#define ant_IDS_DCU_0X10_A_IDS_DCU_0X10_A_VEH_CTRL_CKS_NAME "IDS_DCU_0x10A_VehCtrlCks"

/**
 * Signals in message IDS_DCU_0x14A.
 *
 * All signal values are as on the CAN bus.
 */
struct ant_ids_dcu_0x14_a_t {
    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x14_a_horn_ctrl;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x14_a_warn_light_ctrl;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x14_a_brk_light_ctrl;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x14_a_beam_light_ctrl;

    /**
     * Range: 0..3 (0..3 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x14_a_turn_light_ctrl;

    /**
     * Range: 0..15 (0..15 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x14_a_light_ctrl_cnt;

    /**
     * Range: 0..255 (0..255 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x14_a_light_ctrl_cks;
};

/**
 * Signals in message IDS_DCU_0x13A.
 *
 * All signal values are as on the CAN bus.
 */
struct ant_ids_dcu_0x13_a_t {
    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x13_a_brk_tko_dis;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x13_a_brk_ctrl_ena;

    /**
     * Range: 0..100 (0..100 -)
     * Scale: 1
     * Offset: 0
     */
    uint16_t ids_dcu_0x13_a_brk_ped_tar;

    /**
     * Range: 0..100 (0..100 -)
     * Scale: 1
     * Offset: 0
     */
    uint16_t ids_dcu_0x13_a_brk_ped_inv;

    /**
     * Range: 0..120 (0..120 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x13_a_brk_pre_tar;

    /**
     * Range: 0..15 (0..15 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x13_a_brk_ctrl_cnt;

    /**
     * Range: 0..255 (0..255 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x13_a_brk_ctrl_cks;
};

/**
 * Signals in message IDS_DCU_0x12A.
 *
 * All signal values are as on the CAN bus.
 */
struct ant_ids_dcu_0x12_a_t {
    uint8_t ids_dcu_0x12_a_acc_ctrl_ena;     // 驱动控制使能
    uint8_t ids_dcu_0x12_a_acc_tko_dis;      // 加速踏板接管功能禁止信号
    uint8_t ids_dcu_0x12_a_acc_cmd_mod_sig;  // 驱动接收控制指令模式标志位
    uint8_t ids_dcu_0x12_a_r_moto_gear_tar;  // 右侧电机挡位控制
    uint8_t ids_dcu_0x12_a_l_moto_gear_tar;  // 左侧电机挡位控制
    uint16_t ids_dcu_0x12_a_r_moto_spd_tar;  // 右侧目标电机转速
    uint16_t ids_dcu_0x12_a_l_moto_spd_tar;  // 左侧目标电机转速
    uint8_t ids_dcu_0x12_a_acc_ctrl_cnt;     // 报文计数器
    uint8_t ids_dcu_0x12_a_acc_ctrl_cks;     // 报文校验和
};


/**
 * Signals in message DCU_IDS_0x24B.
 *
 * All signal values are as on the CAN bus.
 */
struct ant_dcu_ids_0x24_b_t {
    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x24_b_horn_stat;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x24_b_warn_light_stat;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x24_b_beam_light_stat;

    /**
     * Range: 0..2 (0..2 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x24_b_turn_light_stat;

    /**
     * Range: 0..15 (0..15 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x24_b_light_stat_cnt;

    /**
     * Range: 0..255 (0..255 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x24_b_light_stat_cks;
};

/**
 * Signals in message DCU_IDS_0x20B.
 *
 * All signal values are as on the CAN bus.
 */
struct ant_dcu_ids_0x20_b_t {
    /**
     * Range: 0..2 (0..2 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x20_b_epb_stat;

    /**
     * Range: 0..4 (0..4 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x20_b_gear_stat;

    /**
     * Range: 0..3 (0..3 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x20_b_veh_mode_stat;

    /**
     * Range: 0..255 (0..255 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x20_b_veh_fault;

    /**
     * Range: 0..255 (0..255 V)
     * Scale: 1
     * Offset: 0
     */
    uint16_t dcu_ids_0x20_b_batt_udc;

    /**
     * Range: 0..100 (0..100 %)
     * Scale: 1
     * Offset: 0
     */
    uint16_t dcu_ids_0x20_b_batt_soc;

    /**
     * Range: 0..15 (0..15 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x20_b_veh_stat_cnt;

    /**
     * Range: 0..255 (0..255 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x20_b_veh_stat_cks;
};

/**
 * Signals in message DCU_IDS_0x22B.
 *
 * All signal values are as on the CAN bus.



/**
 * Signals in message DCU_IDS_0x21B.
 *
 * All signal values are as on the CAN bus.
 */
struct ant_dcu_ids_0x21_b_t {
    /**
     * Range: 0..65535 (0..65535 -)
     * Scale: 1
     * Offset: 0
     */
    uint16_t dcu_ids_0x21_b_str_ang_act;

    /**
     * Range: 0..4095 (0..4095 -)
     * Scale: 1
     * Offset: 0
     */
    uint16_t dcu_ids_0x21_b_str_ang_rate_act;

    /**
     * Range: 0..15 (0..15 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x21_b_str_fault;

    /**
     * Range: 0..3 (0..3 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x21_b_str_stat;

    /**
     * Range: 0..15 (0..15 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x21_b_str_stat_cnt;

    /**
     * Range: 0..255 (0..255 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x21_b_str_stat_cks;
};

/**
 * Signals in message DCU_IDS_0x23B.
 *
 * All signal values are as on the CAN bus.
 */
struct ant_dcu_ids_0x23_b_t {
    /**
     * Range: 0..3 (0..3 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x23_b_brk_stat;

    /**
     * Range: 0..255 (0..255 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x23_b_brk_ped_act;

    /**
     * Range: 0..255 (0..255 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x23_b_brk_pre_act;

    /**
     * Range: 0..5 (0..5 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x23_b_brk_fault;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x23_b_brk_light_stat;

    /**
     * Range: 0..15 (0..15 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x23_b_brk_stat_cnt;

    /**
     * Range: 0..255 (0..255 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t dcu_ids_0x23_b_brk_stat_cks;
};

/**
 * Signals in message IDS_DCU_0x11A.
 *
 * All signal values are as on the CAN bus.
 */
struct ant_ids_dcu_0x11_a_t {
    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x11_a_str_tko_dis;

    /**
     * Range: 0..1 (0..1 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x11_a_str_ctrl_ena;

    /**
     * Range: 0..65535 (0..65535 -)
     * Scale: 1
     * Offset: 0
     */
    uint16_t ids_dcu_0x11_a_str_ang_tar;

    /**
     * Range: 0..4095 (0..4095 -)
     * Scale: 1
     * Offset: 0
     */
    uint16_t ids_dcu_0x11_a_str_ang_limit;

    /**
     * Range: 0..4095 (0..4095 -)
     * Scale: 1
     * Offset: 0
     */
    uint16_t ids_dcu_0x11_a_str_ang_rate_tar;

    /**
     * Range: 0..15 (0..15 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x11_a_str_ctrl_cnt;

    /**
     * Range: 0..255 (0..255 -)
     * Scale: 1
     * Offset: 0
     */
    uint8_t ids_dcu_0x11_a_str_ctrl_cks;
};

/**
 * Signals in message IDS_DCU_0x10A.
 *
 * All signal values are as on the CAN bus.
 */
struct ant_ids_dcu_0x10_a_t {
    uint8_t ids_dcu_0x10_a_veh_mode_ctrl;
    uint8_t ids_dcu_0x10_a_gear_ctrl;
    uint8_t ids_dcu_0x10_a_epb_ctrl;
    uint8_t ids_dcu_0x10_a_gear_ctrl_ena;    // 新增：档位控制使能
    uint8_t ids_dcu_0x10_a_epb_ctrl_ena;     // 新增：驻车控制使能
    uint8_t ids_dcu_0x10_a_take_over_mode;   // 新增：接管模式控制
    uint8_t ids_dcu_0x10_a_turn_light_epb_mode; // 新增：转向灯、EPB控制模式
    uint8_t ids_dcu_0x10_a_veh_ctrl_cnt;
    uint8_t ids_dcu_0x10_a_veh_ctrl_cks;
};


/**
 * Pack message IDS_DCU_0x14A.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int ant_ids_dcu_0x14_a_pack(
    uint8_t *dst_p,
    const struct ant_ids_dcu_0x14_a_t *src_p,
    size_t size);

/**
 * Unpack message IDS_DCU_0x14A.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int ant_ids_dcu_0x14_a_unpack(
    struct ant_ids_dcu_0x14_a_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from IDS_DCU_0x14A.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int ant_ids_dcu_0x14_a_init(struct ant_ids_dcu_0x14_a_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x14_a_ids_dcu_0x14_a_horn_ctrl_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x14_a_ids_dcu_0x14_a_horn_ctrl_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x14_a_ids_dcu_0x14_a_horn_ctrl_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x14_a_ids_dcu_0x14_a_warn_light_ctrl_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x14_a_ids_dcu_0x14_a_warn_light_ctrl_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x14_a_ids_dcu_0x14_a_warn_light_ctrl_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x14_a_ids_dcu_0x14_a_brk_light_ctrl_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x14_a_ids_dcu_0x14_a_brk_light_ctrl_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x14_a_ids_dcu_0x14_a_brk_light_ctrl_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x14_a_ids_dcu_0x14_a_beam_light_ctrl_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x14_a_ids_dcu_0x14_a_beam_light_ctrl_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x14_a_ids_dcu_0x14_a_beam_light_ctrl_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x14_a_ids_dcu_0x14_a_turn_light_ctrl_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x14_a_ids_dcu_0x14_a_turn_light_ctrl_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x14_a_ids_dcu_0x14_a_turn_light_ctrl_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x14_a_ids_dcu_0x14_a_light_ctrl_cnt_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x14_a_ids_dcu_0x14_a_light_ctrl_cnt_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x14_a_ids_dcu_0x14_a_light_ctrl_cnt_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x14_a_ids_dcu_0x14_a_light_ctrl_cks_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x14_a_ids_dcu_0x14_a_light_ctrl_cks_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x14_a_ids_dcu_0x14_a_light_ctrl_cks_is_in_range(uint8_t value);

/**
 * Pack message IDS_DCU_0x13A.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int ant_ids_dcu_0x13_a_pack(
    uint8_t *dst_p,
    const struct ant_ids_dcu_0x13_a_t *src_p,
    size_t size);

/**
 * Unpack message IDS_DCU_0x13A.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int ant_ids_dcu_0x13_a_unpack(
    struct ant_ids_dcu_0x13_a_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from IDS_DCU_0x13A.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int ant_ids_dcu_0x13_a_init(struct ant_ids_dcu_0x13_a_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_tko_dis_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_tko_dis_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_tko_dis_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ctrl_ena_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ctrl_ena_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ctrl_ena_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint16_t ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ped_tar_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ped_tar_decode(uint16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ped_tar_is_in_range(uint16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint16_t ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ped_inv_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ped_inv_decode(uint16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ped_inv_is_in_range(uint16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_pre_tar_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_pre_tar_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_pre_tar_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ctrl_cnt_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ctrl_cnt_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ctrl_cnt_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ctrl_cks_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ctrl_cks_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x13_a_ids_dcu_0x13_a_brk_ctrl_cks_is_in_range(uint8_t value);

/**
 * Pack message IDS_DCU_0x12A.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int ant_ids_dcu_0x12_a_pack(
    uint8_t *dst_p,
    const struct ant_ids_dcu_0x12_a_t *src_p,
    size_t size);

/**
 * Unpack message IDS_DCU_0x12A.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int ant_ids_dcu_0x12_a_unpack(
    struct ant_ids_dcu_0x12_a_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from IDS_DCU_0x12A.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int ant_ids_dcu_0x12_a_init(struct ant_ids_dcu_0x12_a_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_tko_dis_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_tko_dis_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_tko_dis_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ctrl_ena_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ctrl_ena_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ctrl_ena_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint16_t ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ped_tar_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ped_tar_decode(uint16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ped_tar_is_in_range(uint16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint16_t ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ped_inv_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ped_inv_decode(uint16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ped_inv_is_in_range(uint16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint16_t ant_ids_dcu_0x12_a_ids_dcu_0x12_a_moto_spd_tar_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x12_a_ids_dcu_0x12_a_moto_spd_tar_decode(uint16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x12_a_ids_dcu_0x12_a_moto_spd_tar_is_in_range(uint16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ctrl_cnt_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ctrl_cnt_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ctrl_cnt_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ctrl_cks_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ctrl_cks_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_ids_dcu_0x12_a_ids_dcu_0x12_a_acc_ctrl_cks_is_in_range(uint8_t value);

/**
 * Pack message DCU_IDS_0x24B.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int ant_dcu_ids_0x24_b_pack(
    uint8_t *dst_p,
    const struct ant_dcu_ids_0x24_b_t *src_p,
    size_t size);

/**
 * Unpack message DCU_IDS_0x24B.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int ant_dcu_ids_0x24_b_unpack(
    struct ant_dcu_ids_0x24_b_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from DCU_IDS_0x24B.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int ant_dcu_ids_0x24_b_init(struct ant_dcu_ids_0x24_b_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x24_b_dcu_ids_0x24_b_horn_stat_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x24_b_dcu_ids_0x24_b_horn_stat_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x24_b_dcu_ids_0x24_b_horn_stat_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x24_b_dcu_ids_0x24_b_warn_light_stat_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x24_b_dcu_ids_0x24_b_warn_light_stat_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x24_b_dcu_ids_0x24_b_warn_light_stat_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x24_b_dcu_ids_0x24_b_beam_light_stat_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x24_b_dcu_ids_0x24_b_beam_light_stat_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x24_b_dcu_ids_0x24_b_beam_light_stat_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x24_b_dcu_ids_0x24_b_turn_light_stat_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x24_b_dcu_ids_0x24_b_turn_light_stat_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x24_b_dcu_ids_0x24_b_turn_light_stat_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x24_b_dcu_ids_0x24_b_light_stat_cnt_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x24_b_dcu_ids_0x24_b_light_stat_cnt_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x24_b_dcu_ids_0x24_b_light_stat_cnt_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x24_b_dcu_ids_0x24_b_light_stat_cks_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x24_b_dcu_ids_0x24_b_light_stat_cks_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x24_b_dcu_ids_0x24_b_light_stat_cks_is_in_range(uint8_t value);

/**
 * Pack message DCU_IDS_0x20B.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int ant_dcu_ids_0x20_b_pack(
    uint8_t *dst_p,
    const struct ant_dcu_ids_0x20_b_t *src_p,
    size_t size);

/**
 * Unpack message DCU_IDS_0x20B.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int ant_dcu_ids_0x20_b_unpack(
    struct ant_dcu_ids_0x20_b_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from DCU_IDS_0x20B.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int ant_dcu_ids_0x20_b_init(struct ant_dcu_ids_0x20_b_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x20_b_dcu_ids_0x20_b_epb_stat_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x20_b_dcu_ids_0x20_b_epb_stat_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x20_b_dcu_ids_0x20_b_epb_stat_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x20_b_dcu_ids_0x20_b_gear_stat_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x20_b_dcu_ids_0x20_b_gear_stat_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x20_b_dcu_ids_0x20_b_gear_stat_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x20_b_dcu_ids_0x20_b_veh_mode_stat_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x20_b_dcu_ids_0x20_b_veh_mode_stat_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x20_b_dcu_ids_0x20_b_veh_mode_stat_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x20_b_dcu_ids_0x20_b_veh_fault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x20_b_dcu_ids_0x20_b_veh_fault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x20_b_dcu_ids_0x20_b_veh_fault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint16_t ant_dcu_ids_0x20_b_dcu_ids_0x20_b_batt_udc_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x20_b_dcu_ids_0x20_b_batt_udc_decode(uint16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x20_b_dcu_ids_0x20_b_batt_udc_is_in_range(uint16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint16_t ant_dcu_ids_0x20_b_dcu_ids_0x20_b_batt_soc_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x20_b_dcu_ids_0x20_b_batt_soc_decode(uint16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x20_b_dcu_ids_0x20_b_batt_soc_is_in_range(uint16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x20_b_dcu_ids_0x20_b_veh_stat_cnt_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x20_b_dcu_ids_0x20_b_veh_stat_cnt_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x20_b_dcu_ids_0x20_b_veh_stat_cnt_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x20_b_dcu_ids_0x20_b_veh_stat_cks_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x20_b_dcu_ids_0x20_b_veh_stat_cks_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x20_b_dcu_ids_0x20_b_veh_stat_cks_is_in_range(uint8_t value);

/**
 * Pack message DCU_IDS_0x22B.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */

 struct ant_dcu_ids_0x22_b_t {
    uint8_t dcu_ids_0x22_b_acc_mode_stat;    // 驱动工作模式
    uint8_t dcu_ids_0x22_b_acc_fault;        // 驱动故障信息
    uint8_t dcu_ids_0x22_b_r_moto_gear_act;  // 右侧电机挡位状态
    uint8_t dcu_ids_0x22_b_l_moto_gear_act;  // 左侧电机挡位状态
    uint16_t dcu_ids_0x22_b_r_moto_spd_act;  // 右侧实际电机转速
    uint16_t dcu_ids_0x22_b_l_moto_spd_act;  // 左侧实际电机转速
    uint8_t dcu_ids_0x22_b_acc_stat_cnt;     // 报文计数器
    uint8_t dcu_ids_0x22_b_acc_stat_cks;     // 报文校验和
};

int ant_dcu_ids_0x22_b_pack(
    uint8_t *dst_p,
    const struct ant_dcu_ids_0x22_b_t *src_p,
    size_t size);

/**
 * Unpack message DCU_IDS_0x22B.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int ant_dcu_ids_0x22_b_unpack(
    struct ant_dcu_ids_0x22_b_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from DCU_IDS_0x22B.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int ant_dcu_ids_0x22_b_init(struct ant_dcu_ids_0x22_b_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x22_b_dcu_ids_0x22_b_acc_fault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x22_b_dcu_ids_0x22_b_acc_fault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x22_b_dcu_ids_0x22_b_acc_fault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x22_b_dcu_ids_0x22_b_acc_stat_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x22_b_dcu_ids_0x22_b_acc_stat_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x22_b_dcu_ids_0x22_b_acc_stat_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x22_b_dcu_ids_0x22_b_veh_ped_act_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x22_b_dcu_ids_0x22_b_veh_ped_act_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x22_b_dcu_ids_0x22_b_veh_ped_act_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint16_t ant_dcu_ids_0x22_b_dcu_ids_0x22_b_veh_spd_act_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x22_b_dcu_ids_0x22_b_veh_spd_act_decode(uint16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x22_b_dcu_ids_0x22_b_veh_spd_act_is_in_range(uint16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint16_t ant_dcu_ids_0x22_b_dcu_ids_0x22_b_moto_spd_act_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x22_b_dcu_ids_0x22_b_moto_spd_act_decode(uint16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x22_b_dcu_ids_0x22_b_moto_spd_act_is_in_range(uint16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x22_b_dcu_ids_0x22_b_acc_stat_cnt_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x22_b_dcu_ids_0x22_b_acc_stat_cnt_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x22_b_dcu_ids_0x22_b_acc_stat_cnt_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x22_b_dcu_ids_0x22_b_acc_stat_cks_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x22_b_dcu_ids_0x22_b_acc_stat_cks_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x22_b_dcu_ids_0x22_b_acc_stat_cks_is_in_range(uint8_t value);

/**
 * Pack message DCU_IDS_0x21B.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int ant_dcu_ids_0x21_b_pack(
    uint8_t *dst_p,
    const struct ant_dcu_ids_0x21_b_t *src_p,
    size_t size);

/**
 * Unpack message DCU_IDS_0x21B.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int ant_dcu_ids_0x21_b_unpack(
    struct ant_dcu_ids_0x21_b_t *dst_p,
    const uint8_t *src_p,
    size_t size);

/**
 * Init message fields to default values from DCU_IDS_0x21B.
 *
 * @param[in] msg_p Message to init.
 *
 * @return zero(0) on success or (-1) in case of nullptr argument.
 */
int ant_dcu_ids_0x21_b_init(struct ant_dcu_ids_0x21_b_t *msg_p);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint16_t ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_ang_act_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_ang_act_decode(uint16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_ang_act_is_in_range(uint16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint16_t ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_ang_rate_act_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_ang_rate_act_decode(uint16_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_ang_rate_act_is_in_range(uint16_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_fault_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_fault_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_fault_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_stat_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_stat_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_stat_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_stat_cnt_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_stat_cnt_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_stat_cnt_is_in_range(uint8_t value);

/**
 * Encode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to encode.
 *
 * @return Encoded signal.
 */
uint8_t ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_stat_cks_encode(double value);

/**
 * Decode given signal by applying scaling and offset.
 *
 * @param[in] value Signal to decode.
 *
 * @return Decoded signal.
 */
double ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_stat_cks_decode(uint8_t value);

/**
 * Check that given signal is in allowed range.
 *
 * @param[in] value Signal to check.
 *
 * @return true if in range, false otherwise.
 */
bool ant_dcu_ids_0x21_b_dcu_ids_0x21_b_str_stat_cks_is_in_range(uint8_t value);

/**
 * Pack message DCU_IDS_0x23B.
 *
 * @param[out] dst_p Buffer to pack the message into.
 * @param[in] src_p Data to pack.
 * @param[in] size Size of dst_p.
 *
 * @return Size of packed data, or negative error code.
 */
int ant_dcu_ids_0x23_b_pack(
    uint8_t *dst_p,
    const struct ant_dcu_ids_0x23_b_t *src_p,
    size_t size);

/**
 * Unpack message DCU_IDS_0x23B.
 *
 * @param[out] dst_p Object to unpack the message into.
 * @param[in] src_p Message to unpack.
 * @param[in] size Size of src_p.
 *
 * @return zero(0) or negative error code.
 */
int ant_dcu_ids_0x23_b_unpack(
    struct ant_dcu_ids_0x23_b_t *dst_p,
    const uint8_t *src_p,
    size_t size);


int ant_dcu_ids_0x23_b_init(struct ant_dcu_ids_0x23_b_t *msg_p);


uint8_t ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_stat_encode(double value);


double ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_stat_decode(uint8_t value);


bool ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_stat_is_in_range(uint8_t value);


uint8_t ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_ped_act_encode(double value);


double ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_ped_act_decode(uint8_t value);


bool ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_ped_act_is_in_range(uint8_t value);


uint8_t ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_pre_act_encode(double value);


double ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_pre_act_decode(uint8_t value);


bool ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_pre_act_is_in_range(uint8_t value);


uint8_t ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_fault_encode(double value);


double ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_fault_decode(uint8_t value);


bool ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_fault_is_in_range(uint8_t value);


uint8_t ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_light_stat_encode(double value);


double ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_light_stat_decode(uint8_t value);


bool ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_light_stat_is_in_range(uint8_t value);


uint8_t ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_stat_cnt_encode(double value);


double ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_stat_cnt_decode(uint8_t value);


bool ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_stat_cnt_is_in_range(uint8_t value);


uint8_t ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_stat_cks_encode(double value);


double ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_stat_cks_decode(uint8_t value);


bool ant_dcu_ids_0x23_b_dcu_ids_0x23_b_brk_stat_cks_is_in_range(uint8_t value);


int ant_ids_dcu_0x11_a_pack(
    uint8_t *dst_p,
    const struct ant_ids_dcu_0x11_a_t *src_p,
    size_t size);


int ant_ids_dcu_0x11_a_unpack(
    struct ant_ids_dcu_0x11_a_t *dst_p,
    const uint8_t *src_p,
    size_t size);


int ant_ids_dcu_0x11_a_init(struct ant_ids_dcu_0x11_a_t *msg_p);


uint8_t ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_tko_dis_encode(double value);


double ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_tko_dis_decode(uint8_t value);


bool ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_tko_dis_is_in_range(uint8_t value);


uint8_t ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ctrl_ena_encode(double value);


double ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ctrl_ena_decode(uint8_t value);


bool ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ctrl_ena_is_in_range(uint8_t value);


uint16_t ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ang_tar_encode(double value);


double ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ang_tar_decode(uint16_t value);


bool ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ang_tar_is_in_range(uint16_t value);


uint16_t ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ang_limit_encode(double value);


double ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ang_limit_decode(uint16_t value);


bool ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ang_limit_is_in_range(uint16_t value);


uint16_t ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ang_rate_tar_encode(double value);


double ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ang_rate_tar_decode(uint16_t value);


bool ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ang_rate_tar_is_in_range(uint16_t value);


uint8_t ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ctrl_cnt_encode(double value);


double ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ctrl_cnt_decode(uint8_t value);


bool ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ctrl_cnt_is_in_range(uint8_t value);


uint8_t ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ctrl_cks_encode(double value);


double ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ctrl_cks_decode(uint8_t value);


bool ant_ids_dcu_0x11_a_ids_dcu_0x11_a_str_ctrl_cks_is_in_range(uint8_t value);


int ant_ids_dcu_0x10_a_pack(
    uint8_t *dst_p,
    const struct ant_ids_dcu_0x10_a_t *src_p,
    size_t size);


int ant_ids_dcu_0x10_a_unpack(
    struct ant_ids_dcu_0x10_a_t *dst_p,
    const uint8_t *src_p,
    size_t size);


int ant_ids_dcu_0x10_a_init(struct ant_ids_dcu_0x10_a_t *msg_p);


uint8_t ant_ids_dcu_0x10_a_ids_dcu_0x10_a_epb_ctrl_encode(double value);


double ant_ids_dcu_0x10_a_ids_dcu_0x10_a_epb_ctrl_decode(uint8_t value);


bool ant_ids_dcu_0x10_a_ids_dcu_0x10_a_epb_ctrl_is_in_range(uint8_t value);


uint8_t ant_ids_dcu_0x10_a_ids_dcu_0x10_a_gear_ctrl_encode(double value);


 
double ant_ids_dcu_0x10_a_ids_dcu_0x10_a_gear_ctrl_decode(uint8_t value);


bool ant_ids_dcu_0x10_a_ids_dcu_0x10_a_gear_ctrl_is_in_range(uint8_t value);


uint8_t ant_ids_dcu_0x10_a_ids_dcu_0x10_a_veh_mode_ctrl_encode(double value);


double ant_ids_dcu_0x10_a_ids_dcu_0x10_a_veh_mode_ctrl_decode(uint8_t value);


bool ant_ids_dcu_0x10_a_ids_dcu_0x10_a_veh_mode_ctrl_is_in_range(uint8_t value);


uint8_t ant_ids_dcu_0x10_a_ids_dcu_0x10_a_veh_ctrl_cnt_encode(double value);


double ant_ids_dcu_0x10_a_ids_dcu_0x10_a_veh_ctrl_cnt_decode(uint8_t value);


bool ant_ids_dcu_0x10_a_ids_dcu_0x10_a_veh_ctrl_cnt_is_in_range(uint8_t value);


uint8_t ant_ids_dcu_0x10_a_ids_dcu_0x10_a_veh_ctrl_cks_encode(double value);


double ant_ids_dcu_0x10_a_ids_dcu_0x10_a_veh_ctrl_cks_decode(uint8_t value);


bool ant_ids_dcu_0x10_a_ids_dcu_0x10_a_veh_ctrl_cks_is_in_range(uint8_t value);


#ifdef __cplusplus
}
#endif

#endif