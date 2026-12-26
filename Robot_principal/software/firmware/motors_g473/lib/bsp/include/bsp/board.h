/*
 * Pin map of the odometry/motor board v2 (electronics/Carte_Odometrie_v2),
 * taken from the schematic netlist. One place for every pin: change the
 * board, change this file.
 *
 * LQFP-64 pin | port  | function
 *   2         | PC13  | STATUS LED D5 cathode (active low, via R8 1 k)
 *   8         | PC0   | ADC1_IN6 VBAT_SENSE (R2 100 k / R3 10 k)
 *  12, 13, 14 | PA0-2 | TIM2 CH1/CH2 encoder 1 A/B, CH3 index Z (AM26LV32 U5, J20)
 *  34, 35     | PB12/13 | FDCAN2 RX/TX, private MKS bus (TJA1051 U8, J9/J15)
 *  40, 53     | PC8/PC11 | I2C3 SCL/SDA, MPU6050 (J14)
 *  42, 51     | PA8/PA15 | FDCAN3 RX/TX, robot bus (TJA1051 U7, J5/J6)
 *  43, 44     | PA9/PA10 | USART1 TX/RX, bench console (J4)
 *  45, 46     | PA11/12 | USB DM/DP (DFU bootloader)
 *  54, 55     | PC12/PD2 | MPU6050 XDA/XCL auxiliary bus (unused, inputs)
 *  57         | PB4   | MPU6050 AD0 (driven low: address 0x68)
 *  58         | PB5   | MPU6050 INT (data ready)
 *  59, 60, 62 | PB6/7, PB9 | TIM4 CH1/CH2 encoder 2 A/B, CH4 index Z (U6, J21)
 *  61         | PB8   | BOOT0 (SW2, R5 pull-down)
 *   7         | NRST  | SW1, J2 pin 10
 *  J11        | PC10/PC9 | rear limit switches left/right (ADR-065), NC to
 *             |          | ground, internal pull-up: high when pressed or cut
 *  J11        | PC6/PC7 | I2C4 SCL/SDA, the gripper's three VL53L4CD (ADR-066)
 *  J10, J11   | PC15/PB10/PB14 | their XSHUT, low row first (high: running)
 * J11's I2C4 on PC6/PC7 (AF8) and the other pins free: checked on the
 * schematic of Carte_Odometrie_v2, which pulls PC6/PC7 up to 3.3 V (4.7 k).
 * HYPOTHESIS: the harness itself, to confirm on the wiring.
 */
#ifndef BSP_BOARD_H
#define BSP_BOARD_H

#include "stm32g4xx_hal.h"

#define LED_PORT GPIOC
#define LED_PIN GPIO_PIN_13

#define VBAT_ADC_CHANNEL ADC_CHANNEL_6
#define VBAT_PORT GPIOC
#define VBAT_PIN GPIO_PIN_0

#define ENC1_PORT GPIOA
#define ENC1_PINS (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2)
#define ENC1_AF GPIO_AF1_TIM2
#define ENC2_PORT GPIOB
#define ENC2_PINS (GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_9)
#define ENC2_AF GPIO_AF2_TIM4

#define CAN_MOT_PORT GPIOB
#define CAN_MOT_PINS (GPIO_PIN_12 | GPIO_PIN_13)
#define CAN_MOT_AF GPIO_AF9_FDCAN2

#define CAN_SYS_PORT GPIOA
#define CAN_SYS_PINS (GPIO_PIN_8 | GPIO_PIN_15)
#define CAN_SYS_AF GPIO_AF11_FDCAN3

#define IMU_I2C_PORT GPIOC
#define IMU_SCL_PIN GPIO_PIN_8
#define IMU_SDA_PIN GPIO_PIN_11
#define IMU_I2C_AF GPIO_AF8_I2C3
#define IMU_AD0_PORT GPIOB
#define IMU_AD0_PIN GPIO_PIN_4
#define IMU_INT_PORT GPIOB
#define IMU_INT_PIN GPIO_PIN_5

#define DOCK_SWITCH_PORT GPIOC
#define DOCK_SWITCH_LEFT_PIN GPIO_PIN_10
#define DOCK_SWITCH_RIGHT_PIN GPIO_PIN_9

#define TOF_I2C_PORT GPIOC
#define TOF_SCL_PIN GPIO_PIN_6
#define TOF_SDA_PIN GPIO_PIN_7
#define TOF_I2C_AF GPIO_AF8_I2C4
#define TOF_XSHUT_LOW_PORT GPIOC
#define TOF_XSHUT_LOW_PIN GPIO_PIN_15
#define TOF_XSHUT_MIDDLE_PORT GPIOB
#define TOF_XSHUT_MIDDLE_PIN GPIO_PIN_10
#define TOF_XSHUT_HIGH_PORT GPIOB
#define TOF_XSHUT_HIGH_PIN GPIO_PIN_14

#define UART_PORT GPIOA
#define UART_PINS (GPIO_PIN_9 | GPIO_PIN_10)
#define UART_AF GPIO_AF7_USART1

#endif
