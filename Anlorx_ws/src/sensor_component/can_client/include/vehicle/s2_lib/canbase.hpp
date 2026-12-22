
// this file were genereted by coderdbc.com web service
// any questions - mailto:coderdbc@gmail.com

#pragma once


#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

// This file must define:
// base monitor struct
// function signature for CRC calculation
// function signature for getting system tick value (100 us step)




// def @ctrl_cmd CAN Message (415552208)
#define ctrl_cmd_IDE (1U)
#define ctrl_cmd_DLC (8U)
#define ctrl_cmd_CANID (0x160U)
// signal: @ctrl_cmd_velocity
#define ctrl_cmd_ctrl_cmd_velocity_CovFactor (0.001)
// conversion value to CAN signal
#define ctrl_cmd_ctrl_cmd_velocity_toS(x) ((uint16_t)((x) / 0.001))
// conversion value from CAN signal
#define ctrl_cmd_ctrl_cmd_velocity_fromS(x) ((x) * 0.001)

// signal: @ctrl_cmd_steering
#define ctrl_cmd_ctrl_cmd_steering_CovFactor (0.01)
// conversion value to CAN signal
#define ctrl_cmd_ctrl_cmd_steering_toS(x) ((int16_t)((x) / 0.01))
// conversion value from CAN signal
#define ctrl_cmd_ctrl_cmd_steering_fromS(x) ((x) * 0.01)

typedef struct
{
  uint8_t ctrl_cmd_mode;

  uint8_t ctrl_cmd_gear;                    //      Bits=04.  [ 0     , 0      ]  Unit:''     

  uint8_t ctrl_cmd_acc;               //      Bits=16.  [ 0     , 0      ]  Unit:''      Factor= 0.001 

  int16_t ctrl_cmd_steering;                //  [-] Bits=16.  [ 0     , 0      ]  Unit:''      Factor= 0.01  

  uint8_t ctrl_cmd_Brake;                   //      Bits=01.  [ 0     , 0      ]  Unit:''     

  uint8_t ctrl_cmd_pk;               //      Bits=04.  [ 0     , 0      ]  Unit:''     

  // uint8_t ctrl_cmd_check_bcc;               //      Bits=08.  [ 0     , 0      ]  Unit:''     
} ctrl_cmd_t_s2;

// def @ctrl_fb CAN Message (415552239)
#define ctrl_fb_IDE (1U)
#define ctrl_fb_DLC (8U)
#define ctrl_fb_CANID (0x200U)
// signal: @ctrl_fb_velocity
#define ctrl_fb_ctrl_fb_velocity_CovFactor (0.001)
// conversion value to CAN signal
#define ctrl_fb_ctrl_fb_velocity_toS(x) ((uint16_t)((x) / 0.001))
// conversion value from CAN signal
#define ctrl_fb_ctrl_fb_velocity_fromS(x) ((x) * 0.001)

// signal: @ctrl_fb_steering
#define ctrl_fb_ctrl_fb_steering_CovFactor (0.01)
// conversion value to CAN signal
#define ctrl_fb_ctrl_fb_steering_toS(x) ((int16_t)((x) / 0.01))
// conversion value from CAN signal
#define ctrl_fb_ctrl_fb_steering_fromS(x) ((x) * 0.01)

typedef struct
{

  uint8_t ctrl_fb_gear;                     //      Bits=04.  [ 0     , 0      ]  Unit:''     

  uint8_t ctrl_fb_acc;                //      Bits=16.  [ 0     , 0      ]  Unit:''      Factor= 0.001 

  int16_t ctrl_fb_steering;                 //  [-] Bits=16.  [ 0     , 0      ]  Unit:''      Factor= 0.01  

  uint8_t ctrl_fb_Brake;                    //      Bits=02.  [ 0     , 0      ]  Unit:''     

  uint8_t ctrl_fb_mode;                     //      Bits=02.  [ 0     , 0      ]  Unit:''     

  uint8_t ctrl_fb_pk;                //      Bits=04.  [ 0     , 0      ]  Unit:''     

  // uint8_t ctrl_fb_check_bcc;                //      Bits=08.  [ 0     , 0      ]  Unit:''     
} ctrl_fb_t_s2;

// def @io_cmd CAN Message (415553488)
#define io_cmd_IDE (1U)
#define io_cmd_DLC (8U)
#define io_cmd_CANID (0x161U)
typedef struct
{
  uint8_t io_cmd_left_lamp;                 //      Bits=02.  [ 0     , 0      ]  Unit:''     

  uint8_t io_cmd_right_lamp;              //      Bits=01.  [ 0     , 0      ]  Unit:''     

  uint8_t io_cmd_headlamp;            //      Bits=01.  [ 0     , 0      ]  Unit:''     

  uint8_t io_cmd_speaker;                   //      Bits=01.  [ 0     , 0      ]  Unit:''     
  
} io_cmd_t_s2;

// // def @lr_wheel_fb CAN Message (415553519)
// #define lr_wheel_fb_IDE (1U)
// #define lr_wheel_fb_DLC (8U)
// #define lr_wheel_fb_CANID (0x18C4D7EFU)
// // signal: @lr_wheel_fb_velocity
// #define lr_wheel_fb_lr_wheel_fb_velocity_CovFactor (0.001)
// // conversion value to CAN signal
// #define lr_wheel_fb_lr_wheel_fb_velocity_toS(x) ((int16_t)((x) / 0.001))
// // conversion value from CAN signal
// #define lr_wheel_fb_lr_wheel_fb_velocity_fromS(x) ((x) * 0.001)

// typedef struct
// {

//   int16_t lr_wheel_fb_velocity;             //  [-] Bits=16.  [ 0     , 0      ]  Unit:''      Factor= 0.001 

//   int32_t lr_wheel_fb_pulse;                //  [-] Bits=32.  [ 0     , 0      ]  Unit:''     

//   uint8_t lr_wheel_fb_alive_cnt;            //      Bits=04.  [ 0     , 0      ]  Unit:''     

//   uint8_t lr_wheel_fb_check_bcc;            //      Bits=08.  [ 0     , 0      ]  Unit:''     
// } lr_wheel_fb_t;

// // def @rr_wheel_fb CAN Message (415553775)
// #define rr_wheel_fb_IDE (1U)
// #define rr_wheel_fb_DLC (8U)
// #define rr_wheel_fb_CANID (0x18C4D8EFU)
// // signal: @rr_wheel_fb_velocity
// #define rr_wheel_fb_rr_wheel_fb_velocity_CovFactor (0.001)
// // conversion value to CAN signal
// #define rr_wheel_fb_rr_wheel_fb_velocity_toS(x) ((int16_t)((x) / 0.001))
// // conversion value from CAN signal
// #define rr_wheel_fb_rr_wheel_fb_velocity_fromS(x) ((x) * 0.001)

// typedef struct
// {

//   int16_t rr_wheel_fb_velocity;             //  [-] Bits=16.  [ 0     , 0      ]  Unit:''      Factor= 0.001 

//   int32_t rr_wheel_fb_pulse;                //  [-] Bits=32.  [ 0     , 0      ]  Unit:''     

//   uint8_t rr_wheel_fb_alive_cnt;            //      Bits=04.  [ 0     , 0      ]  Unit:''     

//   uint8_t rr_wheel_fb_check_bcc;            //      Bits=08.  [ 0     , 0      ]  Unit:''     
// } rr_wheel_fb_t;

// def @io_fb CAN Message (415554287)
#define io_fb_IDE (1U)
#define io_fb_DLC (8U)
#define io_fb_CANID (0x201U)
typedef struct
{

  uint8_t io_fb_left_lamp;                     //      Bits=01.  [ 0     , 0      ]  Unit:''  

  uint8_t io_fb_right_lamp;                     //      Bits=01.  [ 0     , 0      ]  Unit:''     

  uint8_t io_fb_headlamp;        //      Bits=01.  [ 0     , 0      ]  Unit:''     

  uint8_t io_fb_braking_lamp;               //      Bits=01.  [ 0     , 0      ]  Unit:''    

  uint8_t io_fb_turn_lamp;                  //      Bits=02.  [ 0     , 0      ]  Unit:''  

  uint8_t io_fb_speaker;                    //      Bits=01.  [ 0     , 0      ]  Unit:''     
   
  double io_fb_speed;             //      Bits=01.  [ 0     , 0      ]  Unit:''     

  uint8_t io_fb_battery;                   //      Bits=01.  [ 0     , 0      ]  Unit:'' 
      
  uint8_t io_fb_startButton;                   //      Bits=01.  [ 0     , 0      ]  Unit:'' 

  uint8_t io_fb_stopButton;                   //      Bits=01.  [ 0     , 0      ]  Unit:'' 

  uint16_t io_fb_voltage;                   //      Bits=01.  [ 0     , 0      ]  Unit:'' 
   
   
} io_fb_t_s2;


uint32_t Unpack_ctrl_cmd_chassis_fr_can_s2(ctrl_cmd_t_s2* _m, const uint8_t* _d, uint8_t dlc_);
uint32_t Pack_ctrl_cmd_chassis_fr_can_s2(const ctrl_cmd_t_s2* _m, uint8_t* _d, uint8_t* _len, uint8_t* _ide);
uint32_t Unpack_ctrl_fb_chassis_fr_can_s2(ctrl_fb_t_s2* _m, const uint8_t* _d, uint8_t dlc_);
uint32_t Pack_ctrl_fb_chassis_fr_can_s2(const ctrl_fb_t_s2* _m, uint8_t* _d, uint8_t* _len, uint8_t* _ide);
uint32_t Unpack_io_cmd_chassis_fr_can_s2(io_cmd_t_s2* _m, const uint8_t* _d, uint8_t dlc_);
uint32_t Pack_io_cmd_chassis_fr_can_s2(const io_cmd_t_s2* _m, uint8_t* _d, uint8_t* _len, uint8_t* _ide);
// uint32_t Unpack_lr_wheel_fb_chassis_fr_can_s2(lr_wheel_fb_t* _m, const uint8_t* _d, uint8_t dlc_);
// uint32_t Pack_lr_wheel_fb_chassis_fr_can_s2(const lr_wheel_fb_t* _m, uint8_t* _d, uint8_t* _len, uint8_t* _ide);
// uint32_t Unpack_rr_wheel_fb_chassis_fr_can_s2(rr_wheel_fb_t* _m, const uint8_t* _d, uint8_t dlc_);
// uint32_t Pack_rr_wheel_fb_chassis_fr_can_s2(const rr_wheel_fb_t* _m, uint8_t* _d, uint8_t* _len, uint8_t* _ide);
uint32_t Unpack_io_fb_chassis_fr_can_s2(io_fb_t_s2* _m, const uint8_t* _d, uint8_t dlc_);
uint32_t Pack_io_fb_chassis_fr_can_s2(const io_fb_t_s2* _m, uint8_t* _d, uint8_t* _len, uint8_t* _ide);
// uint32_t Unpack_Drive_fb_MCUEcoder_chassis_fr_can_s2(Drive_fb_MCUEcoder_t* _m, const uint8_t* _d, uint8_t dlc_);
// uint32_t Pack_Drive_fb_MCUEcoder_chassis_fr_can_s2(const Drive_fb_MCUEcoder_t* _m, uint8_t* _d, uint8_t* _len, uint8_t* _ide);
// uint32_t Unpack_odo_fb_chassis_fr_can_s2(odo_fb_t* _m, const uint8_t* _d, uint8_t dlc_);
// uint32_t Pack_odo_fb_chassis_fr_can_s2(const odo_fb_t* _m, uint8_t* _d, uint8_t* _len, uint8_t* _ide);
// uint32_t Unpack_bms_Infor_chassis_fr_can_s2(bms_Infor_t* _m, const uint8_t* _d, uint8_t dlc_);
// uint32_t Pack_bms_Infor_chassis_fr_can_s2(const bms_Infor_t* _m, uint8_t* _d, uint8_t* _len, uint8_t* _ide);
// uint32_t Unpack_bms_flag_Infor_chassis_fr_can_s2(bms_flag_Infor_t* _m, const uint8_t* _d, uint8_t dlc_);
// uint32_t Pack_bms_flag_Infor_chassis_fr_can_s2(const bms_flag_Infor_t* _m, uint8_t* _d, uint8_t* _len, uint8_t* _ide);

#ifdef __cplusplus
}
#endif

