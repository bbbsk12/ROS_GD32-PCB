#include "app.h"
#include "oled.h"
#include "cmsis_os.h"
#include <string.h>
#include <stdio.h>

uint8_t ros_rx_buf[ROS_RX_FRAME_LEN];
volatile uint8_t ros_rx_flag = 0;
uint8_t ros_rx_byte;

float battery_voltage = 0.0f;
volatile uint8_t emergency_stop = 0;
uint8_t beep_flag = 1;
uint8_t motor_beep = 0;
uint8_t estop_beep_flag = 0;

float robot_vx = 0, robot_vy = 0, robot_vz = 0;
int16_t motor_left_rpm = 0, motor_right_rpm = 0;
volatile int32_t encoder_left = 0, encoder_right = 0;
volatile uint8_t show_motor_state = 0;

volatile uint8_t can_rx_flag = 0;
static volatile uint16_t ros_rx_watchdog = 0;

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
    {
        can_rx_flag = 1;

        if (rx_header.StdId == 0x185)
        {
            // C63A S100: Motor A TPDO → left wheel, Motor B TPDO → right wheel (negated)
            encoder_left  =  (int16_t)((rx_data[1] << 8) + rx_data[0]);
            encoder_right = -(int16_t)((rx_data[5] << 8) + rx_data[4]);
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        static uint8_t rx_state = 0;
        static uint8_t rx_index = 0;
        static uint8_t rx_xor = 0;
        uint8_t ch = ros_rx_byte;

        switch (rx_state)
        {
        case 0:
            if (ch == FRAME_HEADER) { rx_state = 1; rx_index = 0; rx_xor = 0; ros_rx_buf[0] = ch; }
            break;
        case 1:
            ros_rx_buf[++rx_index] = ch;
            rx_xor ^= ros_rx_buf[rx_index - 1];
            if (rx_index == ROS_RX_FRAME_LEN - 3) rx_state = 2;
            break;
        case 2:
            if (ch == rx_xor) { ros_rx_buf[ROS_RX_FRAME_LEN - 2] = ch; rx_state = 3; }
            else rx_state = 0;
            break;
        case 3:
            if (ch == FRAME_TAIL) { ros_rx_buf[ROS_RX_FRAME_LEN - 1] = ch; ros_rx_flag = 1; }
            rx_state = 0;
            break;
        }
        HAL_UART_Receive_IT(&huart2, &ros_rx_byte, 1);
    }
}

void CAN1_Filter_Init(void)
{
    CAN_FilterTypeDef filter;
    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0x0000;
    filter.FilterIdLow = 0x0000;
    filter.FilterMaskIdHigh = 0x0000;
    filter.FilterMaskIdLow = 0x0000;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = ENABLE;
    HAL_CAN_ConfigFilter(&hcan, &filter);
}

void CAN1_Start(void)
{
    CAN1_Filter_Init();
    HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_Start(&hcan);
}

void CAN1_Send_Num(uint32_t id, uint8_t *data)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t tx_mailbox;
    tx_header.StdId = id;
    tx_header.ExtId = 0;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 8;
    tx_header.IDE = CAN_ID_STD;
    HAL_CAN_AddTxMessage(&hcan, &tx_header, data, &tx_mailbox);
}

void ROS_UART_StartReceive(void)
{
    HAL_UART_Receive_IT(&huart2, &ros_rx_byte, 1);
}

void ROS_Parse_Frame(void)
{
    if (!ros_rx_flag) return;
    ros_rx_flag = 0;
    ros_rx_watchdog = 0;

    uint8_t mode = ros_rx_buf[1];
    uint8_t sub_param = ros_rx_buf[2];

    int16_t vx_raw = (int16_t)((ros_rx_buf[3] << 8) | ros_rx_buf[4]);
    int16_t vy_raw = (int16_t)((ros_rx_buf[5] << 8) | ros_rx_buf[6]);
    int16_t vz_raw = (int16_t)((ros_rx_buf[7] << 8) | ros_rx_buf[8]);

    if (mode == 0x00)
    {
        robot_vx = vx_raw / 1000.0f;
        robot_vy = vy_raw / 1000.0f;
        robot_vz = vz_raw / 1000.0f;

        float wheel_spacing = 0.2272f;
        float wheel_perimeter = 0.13f * 3.14159265f;
        float vx_left  = robot_vx - robot_vz * wheel_spacing / 2.0f;
        float vx_right = robot_vx + robot_vz * wheel_spacing / 2.0f;
        motor_left_rpm  = (int16_t)(vx_left  * 60.0f / wheel_perimeter);
        motor_right_rpm = (int16_t)(vx_right * 60.0f / wheel_perimeter);

        if (sub_param == 0) ros_rx_watchdog = 0;
    }
}

void ROS_Watchdog_Check(void)
{
    if (ros_rx_watchdog < 20)
        ros_rx_watchdog++;
    if (ros_rx_watchdog >= 20)
    {
        motor_left_rpm = 0;
        motor_right_rpm = 0;
        Motor_Stop();
    }
}

float ROS_Get_Vx(void)
{
    float wheel_perimeter = 0.13f * 3.14159265f;
    return -(float)(encoder_left + encoder_right) / 2.0f / 10.0f / 60.0f * wheel_perimeter;
}

float ROS_Get_Vz(void)
{
    float wheel_perimeter = 0.13f * 3.14159265f;
    float wheel_spacing = 0.2272f;
    return (float)(encoder_left - encoder_right) / 10.0f / 60.0f * wheel_perimeter / wheel_spacing / 1.722f;
}

void ROS_Send_SensorFrame(void)
{
    uint8_t tx_buf[ROS_TX_SENSOR_LEN];
    float vx = ROS_Get_Vx();
    float vz = ROS_Get_Vz();
    int16_t x_speed = (int16_t)(vx * 1000);
    int16_t y_speed = 0;
    int16_t z_speed = (int16_t)(vz * 1000);
    uint16_t bat_mv = (uint16_t)(battery_voltage * 1000);

    tx_buf[0]  = FRAME_HEADER;
    tx_buf[1]  = show_motor_state;
    tx_buf[2]  = (x_speed >> 8) & 0xFF;
    tx_buf[3]  = x_speed & 0xFF;
    tx_buf[4]  = (y_speed >> 8) & 0xFF;
    tx_buf[5]  = y_speed & 0xFF;
    tx_buf[6]  = (z_speed >> 8) & 0xFF;
    tx_buf[7]  = z_speed & 0xFF;
    tx_buf[8]  = 0; tx_buf[9]  = 0;
    tx_buf[10] = 0; tx_buf[11] = 0;
    tx_buf[12] = 0; tx_buf[13] = 0;
    tx_buf[14] = 0; tx_buf[15] = 0;
    tx_buf[16] = 0; tx_buf[17] = 0;
    tx_buf[18] = 0; tx_buf[19] = 0;
    tx_buf[20] = (bat_mv >> 8) & 0xFF;
    tx_buf[21] = bat_mv & 0xFF;

    uint8_t xor_sum = 0;
    for (int i = 0; i < ROS_TX_SENSOR_LEN - 2; i++) xor_sum ^= tx_buf[i];
    tx_buf[22] = xor_sum;
    tx_buf[23] = FRAME_TAIL;

    HAL_UART_Transmit(&huart2, tx_buf, ROS_TX_SENSOR_LEN, 10);
}

void ROS_Send_DistanceFrame(void)
{
    uint8_t tx_buf[ROS_TX_DIST_LEN];

    tx_buf[0] = DIST_HEADER;
    tx_buf[1] = 0; tx_buf[2] = 0;
    tx_buf[3] = 0; tx_buf[4] = 0;
    tx_buf[5] = 0; tx_buf[6] = 0;
    tx_buf[7] = 0; tx_buf[8] = 0;
    tx_buf[9] = 0; tx_buf[10] = 0;
    tx_buf[11] = 0; tx_buf[12] = 0;
    tx_buf[13] = 0; tx_buf[14] = 0;
    tx_buf[15] = 0; tx_buf[16] = 0;

    uint8_t xor_sum = 0;
    for (int i = 0; i < ROS_TX_DIST_LEN - 2; i++) xor_sum ^= tx_buf[i];
    tx_buf[17] = xor_sum;
    tx_buf[18] = DIST_TAIL;

    HAL_UART_Transmit(&huart2, tx_buf, ROS_TX_DIST_LEN, 10);
}

void ROS_Send_ChargeFrame(void)
{
    uint8_t tx_buf[ROS_TX_CHARGE_LEN];

    tx_buf[0] = CHARGE_HEADER;
    tx_buf[1] = 0; tx_buf[2] = 0;
    tx_buf[3] = 0;
    tx_buf[4] = 0;
    tx_buf[5] = 0;

    uint8_t xor_sum = 0;
    for (int i = 0; i < ROS_TX_CHARGE_LEN - 2; i++) xor_sum ^= tx_buf[i];
    tx_buf[6] = xor_sum;
    tx_buf[7] = CHARGE_TAIL;

    HAL_UART_Transmit(&huart2, tx_buf, ROS_TX_CHARGE_LEN, 10);
}

void ROS_Send_All(void)
{
    ROS_Send_SensorFrame();
    ROS_Send_DistanceFrame();
    ROS_Send_ChargeFrame();
}

float Battery_ReadVoltage(void)
{
    uint32_t adc_sum = 0;
    for (int i = 0; i < BATTERY_SAMPLE_COUNT; i++)
    {
        HAL_ADC_Start(&hadc2);
        HAL_ADC_PollForConversion(&hadc2, 10);
        adc_sum += HAL_ADC_GetValue(&hadc2);
    }
    float adc_avg = (float)adc_sum / BATTERY_SAMPLE_COUNT;
    float voltage = adc_avg / 4096.0f * 3.3f;
    return voltage / BATTERY_VOLTAGE_RATIO;
}

void Buzzer_Set(uint8_t on)
{
    HAL_GPIO_WritePin(BUZZER_IO_GPIO_Port, BUZZER_IO_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Buzzer_Toggle(void)
{
    HAL_GPIO_TogglePin(BUZZER_IO_GPIO_Port, BUZZER_IO_Pin);
}

void Buzzer_Process(void)
{
    static uint8_t beep_time = 0;
    static uint8_t estop_time = 0;
    uint8_t wait_time = 10;

    if (beep_flag)
    {
        beep_time++;
        Buzzer_Set(1);
        if (motor_beep == 1) wait_time = 3;
        if (beep_time >= wait_time)
        {
            beep_time = 0;
            Buzzer_Set(0);
            beep_flag = 0;
            motor_beep = 0;
        }
    }

    if (estop_beep_flag)
    {
        estop_time++;
        if (estop_time < 2)
            Buzzer_Set(1);
        else if (estop_time < 4)
            Buzzer_Set(0);
        else if (estop_time < 6)
            Buzzer_Set(1);
        else
        {
            Buzzer_Set(0);
            estop_time = 0;
            estop_beep_flag = 0;
        }
    }
}

void EmergencyStop_Check(void)
{
    if (HAL_GPIO_ReadPin(STOP_IO_GPIO_Port, STOP_IO_Pin) == GPIO_PIN_RESET)
    {
        emergency_stop = 1;
    }
    else
    {
        emergency_stop = 0;
    }
}

void EmergencyStop_SendCAN(void)
{
    uint8_t stop_cmd[8] = {0x2b, 0x40, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00};
    CAN1_Send_Num(COBID_Send_1, stop_cmd);
}

void Motor_SetRPM(int16_t left, int16_t right)
{
    // S100: Motor A = right wheel, Motor B = left wheel (swapped)
    left = -left;
    uint8_t set_rpm[8] = {0x23, 0xFF, 0x60, 0x03, 0, 0, 0, 0};
    if (left >= 0)
    {
        set_rpm[4] = left & 0xFF;
        set_rpm[5] = (left >> 8) & 0xFF;
    }
    else
    {
        set_rpm[4] = (0xFFFF + left + 1) & 0xFF;
        set_rpm[5] = ((0xFFFF + left + 1) >> 8) & 0xFF;
    }
    if (right >= 0)
    {
        set_rpm[6] = right & 0xFF;
        set_rpm[7] = (right >> 8) & 0xFF;
    }
    else
    {
        set_rpm[6] = (0xFFFF + right + 1) & 0xFF;
        set_rpm[7] = ((0xFFFF + right + 1) >> 8) & 0xFF;
    }
    CAN1_Send_Num(COBID_Send_1, set_rpm);
}

void Motor_Stop(void)
{
    Motor_SetRPM(0, 0);
}

void Motor_Disable(void)
{
    uint8_t stop_cmd[8] = {0x2B, 0x40, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00};
    CAN1_Send_Num(COBID_Send_1, stop_cmd);
}

void Motor_ReEnable(void)
{
    HUB_Enable();
}

static void SDO_Write_2(uint16_t addr, uint8_t index, uint16_t data)
{
    uint8_t cmd[8] = {0x2B, addr & 0xFF, (addr >> 8) & 0xFF, index, data & 0xFF, (data >> 8) & 0xFF, 0, 0};
    CAN1_Send_Num(COBID_Send_1, cmd);
    osDelay(1);
}

static void SDO_Write_4(uint16_t addr, uint8_t index, uint32_t data)
{
    uint8_t cmd[8] = {0x23, addr & 0xFF, (addr >> 8) & 0xFF, index, data & 0xFF, (data >> 8) & 0xFF, (data >> 16) & 0xFF, (data >> 24) & 0xFF};
    CAN1_Send_Num(COBID_Send_1, cmd);
    osDelay(1);
}

static void SDO_Write_1(uint16_t addr, uint8_t index, uint8_t data)
{
    uint8_t cmd[8] = {0x2F, addr & 0xFF, (addr >> 8) & 0xFF, index, data, 0, 0, 0};
    CAN1_Send_Num(COBID_Send_1, cmd);
    osDelay(1);
}

static void EEPROM_Save(void)
{
    uint8_t cmd[8] = {0x2B, 0x10, 0x20, 0x00, 0x01, 0x00, 0x00, 0x00};
    CAN1_Send_Num(COBID_Send_1, cmd);
    osDelay(15);
}

static void NMT_Start(void)
{
    uint8_t cmd[8] = {0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CAN1_Send_Num(0x00, cmd);
    osDelay(15);
}

void HUB_Param_Set(void)
{
    uint8_t left_acc[8]  = {0x23, 0x83, 0x60, 0x01, 5, 0, 0, 0};
    uint8_t right_acc[8] = {0x23, 0x83, 0x60, 0x02, 5, 0, 0, 0};
    uint8_t left_dec[8]  = {0x23, 0x84, 0x60, 0x02, 5, 0, 0, 0};
    uint8_t right_dec[8] = {0x23, 0x84, 0x60, 0x01, 5, 0, 0, 0};
    uint8_t stop_dec[8]  = {0x23, 0x85, 0x60, 0x01, 100, 0, 0, 0};
    uint8_t stop_dec2[8] = {0x23, 0x85, 0x60, 0x02, 100, 0, 0, 0};

    // Encoder accuracy 4096
    SDO_Write_2(0x200E, 0x01, 4096); osDelay(1);
    SDO_Write_2(0x200E, 0x02, 4096); osDelay(1);
    // Hall offset 240
    SDO_Write_2(0x2011, 0x01, 240); osDelay(1);
    SDO_Write_2(0x2011, 0x02, 240); osDelay(1);
    // Motor poles 10
    SDO_Write_2(0x200C, 0x01, 10); osDelay(1);
    SDO_Write_2(0x200C, 0x02, 10); osDelay(1);
    // Rated current 150 (0.1A)
    SDO_Write_2(0x2014, 0x01, 150); osDelay(1);
    SDO_Write_2(0x2014, 0x02, 150); osDelay(1);
    // Max current 300
    SDO_Write_2(0x2015, 0x01, 300); osDelay(1);
    SDO_Write_2(0x2015, 0x02, 300); osDelay(1);
    // Max RPM 1000
    SDO_Write_2(0x2008, 0x00, 1000); osDelay(1);
    // Overload factor 200
    SDO_Write_2(0x2012, 0x01, 200); osDelay(1);
    SDO_Write_2(0x2012, 0x02, 200); osDelay(1);
    // Overload time 800
    SDO_Write_2(0x2016, 0x01, 800); osDelay(1);
    SDO_Write_2(0x2016, 0x02, 800); osDelay(1);
    // Encoder error threshold 1638
    SDO_Write_2(0x2017, 0x01, 1638); osDelay(1);
    SDO_Write_2(0x2017, 0x02, 1638); osDelay(1);
    // Temperature protection 800 (80deg)
    SDO_Write_2(0x2013, 0x01, 800); osDelay(1);
    SDO_Write_2(0x2013, 0x02, 800); osDelay(1);
    // Speed Kp 400
    SDO_Write_2(0x201D, 0x01, 400); osDelay(1);
    SDO_Write_2(0x201D, 0x02, 400); osDelay(1);
    // Speed Ki 200
    SDO_Write_2(0x201E, 0x01, 200); osDelay(1);
    SDO_Write_2(0x201E, 0x02, 200); osDelay(1);
    // Speed Kf 1000
    SDO_Write_2(0x201F, 0x01, 1000); osDelay(1);
    SDO_Write_2(0x201F, 0x02, 1000); osDelay(1);
    // Speed smooth 50
    SDO_Write_2(0x2018, 0x01, 50); osDelay(1);
    SDO_Write_2(0x2018, 0x02, 50); osDelay(1);
    // Feedforward smooth 100
    SDO_Write_2(0x201B, 0x01, 100); osDelay(1);
    SDO_Write_2(0x201B, 0x02, 100); osDelay(1);
    // Acc/Dec/Stop time
    CAN1_Send_Num(COBID_Send_1, left_acc); osDelay(1);
    CAN1_Send_Num(COBID_Send_1, right_acc); osDelay(1);
    CAN1_Send_Num(COBID_Send_1, left_dec); osDelay(1);
    CAN1_Send_Num(COBID_Send_1, right_dec); osDelay(1);
    CAN1_Send_Num(COBID_Send_1, stop_dec); osDelay(1);
    CAN1_Send_Num(COBID_Send_1, stop_dec2); osDelay(1);
    // IO stop mode = unlock
    SDO_Write_2(0x2026, 0x03, 1); osDelay(1);
    EEPROM_Save();
}

void HUB_TPDO_Config(void)
{
    // TPDO0 - Encoder velocity (COB-ID 0x185)
    SDO_Write_1(0x1A00, 0x00, 0); osDelay(15);
    SDO_Write_4(0x1A00, 0x01, 0x606C0120); osDelay(15);
    SDO_Write_4(0x1A00, 0x02, 0x606C0220); osDelay(15);
    SDO_Write_4(0x1800, 0x01, 0x185); osDelay(15);
    SDO_Write_1(0x1800, 0x02, 0xFE); osDelay(15);
    SDO_Write_2(0x1800, 0x03, 200); osDelay(15);
    SDO_Write_1(0x1A00, 0x00, 2); osDelay(15);
    EEPROM_Save();
    NMT_Start();

    // TPDO1 - Current + Temperature (COB-ID 0x186)
    SDO_Write_1(0x1A01, 0x00, 0); osDelay(15);
    SDO_Write_4(0x1A01, 0x01, 0x60770110); osDelay(15);
    SDO_Write_4(0x1A01, 0x02, 0x20320110); osDelay(15);
    SDO_Write_4(0x1A01, 0x03, 0x60770210); osDelay(15);
    SDO_Write_4(0x1A01, 0x04, 0x20320210); osDelay(15);
    SDO_Write_4(0x1801, 0x01, 0x186); osDelay(15);
    SDO_Write_1(0x1801, 0x02, 0xFF); osDelay(15);
    SDO_Write_2(0x1801, 0x05, 400); osDelay(15);
    SDO_Write_1(0x1A01, 0x00, 4); osDelay(15);
    EEPROM_Save();
    NMT_Start();

    // TPDO2 - Error + Status (COB-ID 0x187)
    SDO_Write_1(0x1A02, 0x00, 0); osDelay(15);
    SDO_Write_4(0x1A02, 0x01, 0x603F0020); osDelay(15);
    SDO_Write_4(0x1A02, 0x02, 0x60410020); osDelay(15);
    SDO_Write_4(0x1802, 0x01, 0x187); osDelay(15);
    SDO_Write_1(0x1802, 0x02, 0xFF); osDelay(15);
    SDO_Write_2(0x1802, 0x05, 2000); osDelay(15);
    SDO_Write_1(0x1A02, 0x00, 2); osDelay(15);
    EEPROM_Save();
    NMT_Start();
}

void HUB_Enable(void)
{
    uint8_t cmd1[8] = {0x2B, 0x40, 0x60, 0x00, 0x06, 0x00, 0x00, 0x00};
    uint8_t cmd2[8] = {0x2B, 0x40, 0x60, 0x00, 0x07, 0x00, 0x00, 0x00};
    uint8_t cmd3[8] = {0x2B, 0x40, 0x60, 0x00, 0x0F, 0x00, 0x00, 0x00};
    CAN1_Send_Num(COBID_Send_1, cmd1); osDelay(20);
    CAN1_Send_Num(COBID_Send_1, cmd2); osDelay(20);
    CAN1_Send_Num(COBID_Send_1, cmd3); osDelay(20);
}

void Motor_Init(void)
{
    osDelay(500);
    HUB_Param_Set();
    HUB_TPDO_Config();
    // Sync control + Velocity mode
    SDO_Write_2(0x200F, 0x00, 1); osDelay(5);
    SDO_Write_1(0x6060, 0x00, 3); osDelay(5);
    EEPROM_Save();
    Motor_SetRPM(0, 0);
    HUB_Enable();

    // If emergency stop is pressed at boot, disable motor immediately
    if (HAL_GPIO_ReadPin(STOP_IO_GPIO_Port, STOP_IO_Pin) == GPIO_PIN_RESET)
    {
        emergency_stop = 1;
        Motor_Disable();
    }
}

void App_Init(void)
{
    CAN1_Start();
    ROS_UART_StartReceive();
    OLED_Init();
}
