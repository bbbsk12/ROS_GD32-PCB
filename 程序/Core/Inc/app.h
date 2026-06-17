#ifndef __APP_H
#define __APP_H

#include "main.h"
#include "can.h"
#include "usart.h"
#include "adc.h"
#include <stdint.h>

#define USE_CAN1 1

#define COBID_Send_1  0x601
#define COBID_Recv_1  0x581

#define USE_CAN1 1

void CAN1_Filter_Init(void);
void CAN1_Start(void);
void CAN1_Send_Num(uint32_t id, uint8_t *data);

void HUB_Param_Set(void);
void HUB_TPDO_Config(void);
void HUB_Enable(void);

#define ROS_RX_FRAME_LEN  17
#define ROS_TX_SENSOR_LEN 24
#define ROS_TX_DIST_LEN   19
#define ROS_TX_CHARGE_LEN 8

#define FRAME_HEADER      0x7B
#define FRAME_TAIL        0x7D
#define DIST_HEADER       0xFA
#define DIST_TAIL         0xFC
#define CHARGE_HEADER     0x7C
#define CHARGE_TAIL       0x7F

#define BATTERY_SAMPLE_COUNT 100
#define BATTERY_VOLTAGE_RATIO (1.0f / 11.0f)
#define MIN_BATTERY_VOLTAGE 20.0f

extern uint8_t ros_rx_buf[ROS_RX_FRAME_LEN];
extern volatile uint8_t ros_rx_flag;
extern uint8_t ros_rx_byte;

extern float battery_voltage;
extern volatile uint8_t emergency_stop;
extern volatile uint8_t show_motor_state;

extern float robot_vx, robot_vy, robot_vz;
extern int16_t motor_left_rpm, motor_right_rpm;
extern volatile int32_t encoder_left, encoder_right;

void CAN1_Filter_Init(void);
void CAN1_Start(void);
void CAN1_Send_Num(uint32_t id, uint8_t *data);

void ROS_UART_StartReceive(void);
void ROS_Parse_Frame(void);
void ROS_Watchdog_Check(void);
void ROS_Send_SensorFrame(void);
void ROS_Send_DistanceFrame(void);
void ROS_Send_ChargeFrame(void);
void ROS_Send_All(void);

float Battery_ReadVoltage(void);

void Buzzer_Set(uint8_t on);
void Buzzer_Toggle(void);
void Buzzer_Process(void);

extern uint8_t beep_flag;
extern uint8_t motor_beep;
extern uint8_t estop_beep_flag;

void EmergencyStop_Check(void);
void EmergencyStop_SendCAN(void);

void Motor_Init(void);
void Motor_SetRPM(int16_t left, int16_t right);
void Motor_Stop(void);
void Motor_Disable(void);
void Motor_ReEnable(void);

void App_Init(void);

#endif
