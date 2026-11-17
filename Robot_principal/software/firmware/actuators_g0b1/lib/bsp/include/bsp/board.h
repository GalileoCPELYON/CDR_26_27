/*
 * Pin map of the actuator board (electronics/Carte_Actionneurs, design.py and
 * its netlist). One place for every pin: change the board, change this file.
 *
 * LQFP-64 pin | port      | function
 *  10, 11     | PF0/PF1   | HSE 8 MHz crystal Y1
 *  17, 18     | PA0/PA1   | ADC1_IN0 VBAT_SENSE (100 k / 10 k), ADC1_IN1 V12_SENSE (47 k / 10 k)
 *  19, 20     | PA2/PA3   | USART2 TX (through R15 1 k) / RX, PDN_UART of the TMC2209 (JP2)
 *  23, 24, 27, 28 | PA6, PA7, PB0, PB1 | PUMP1..4 (AO3400A gates, 10 k pull-down)
 *  30, 31     | PB10/PB11 | PUMP5, PUMP6
 *  38, 39, 48, 49, 64, 1 | PC6..PC11 | VALVE1..6
 *  32         | PB12      | TMC_EN, active low, 10 k pull-up: the motor free at reset
 *  33, 34     | PB13/PB14 | DIR, STEP (TIM15_CH1)
 *  58         | PB4       | LIFT_HOME: NC switch to ground, 10 k pull-up, 1 k / 100 nF;
 *             |           | high when the lift is down, or the wire cut
 *  60         | PB6       | USART1_TX half duplex, open drain, AX12_BUS (1 k to 5 V, 100 R)
 *  43, 44     | PA11/PA12 | FDCAN1 RX/TX, robot bus (TJA1051T/3 U5, J4/J5), no remap
 *  25, 26     | PC4/PC5   | USART3 TX/RX, bench console (J2 pins 6, 7)
 *  62, 63     | PB8/PB9   | LED STATUS (D3), LED CAN (D4), active high
 *
 * Circuit i (V1..V6, robot.gripper.rows bottom to top, left then right) is
 * PUMPi and VALVEi, connector J(7 + i).
 */
#ifndef BSP_BOARD_H
#define BSP_BOARD_H

#include "stm32g0xx_hal.h"

#define LED_PORT GPIOB
#define LED_STATUS_PIN GPIO_PIN_8
#define LED_CAN_PIN GPIO_PIN_9

#define VBAT_ADC_CHANNEL ADC_CHANNEL_0
#define V12_ADC_CHANNEL ADC_CHANNEL_1
#define SENSE_PORT GPIOA
#define SENSE_PINS (GPIO_PIN_0 | GPIO_PIN_1)

#define TMC_UART USART2
#define TMC_UART_PORT GPIOA
#define TMC_UART_PINS (GPIO_PIN_2 | GPIO_PIN_3)
#define TMC_UART_AF GPIO_AF1_USART2
#define TMC_UART_BAUD 115200u

#define AX12_UART USART1
#define AX12_UART_PORT GPIOB
#define AX12_UART_PIN GPIO_PIN_6
#define AX12_UART_AF GPIO_AF0_USART1

#define CONSOLE_UART USART3
#define CONSOLE_PORT GPIOC
#define CONSOLE_PINS (GPIO_PIN_4 | GPIO_PIN_5)
#define CONSOLE_AF GPIO_AF0_USART3

#define CAN_PORT GPIOA
#define CAN_PINS (GPIO_PIN_11 | GPIO_PIN_12)
#define CAN_AF GPIO_AF3_FDCAN1

#define STEPPER_PORT GPIOB
#define STEPPER_EN_PIN GPIO_PIN_12
#define STEPPER_DIR_PIN GPIO_PIN_13
#define STEPPER_STEP_PIN GPIO_PIN_14
#define STEPPER_STEP_AF GPIO_AF5_TIM15

#define LIFT_HOME_PORT GPIOB
#define LIFT_HOME_PIN GPIO_PIN_4

/* PUMP1..6 and VALVE1..6. */
#define PUMP_PORTS {GPIOA, GPIOA, GPIOB, GPIOB, GPIOB, GPIOB}
#define PUMP_PINS {GPIO_PIN_6, GPIO_PIN_7, GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_10, GPIO_PIN_11}
#define VALVE_PORT GPIOC
#define VALVE_PINS {GPIO_PIN_6, GPIO_PIN_7, GPIO_PIN_8, GPIO_PIN_9, GPIO_PIN_10, GPIO_PIN_11}

#endif
