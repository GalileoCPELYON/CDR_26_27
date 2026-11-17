#include "bsp/board.h"
#include "bsp/bsp.h"

static GPIO_TypeDef *const pump_ports[] = PUMP_PORTS;
static const uint16_t pump_pins[] = PUMP_PINS;
static const uint16_t valve_pins[] = VALVE_PINS;

static void output(GPIO_TypeDef *port, uint32_t pins)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = pins;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(port, &g);
}

void bsp_gpio_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    /* Every actuator off, the stepper free, before the pins drive. */
    for (unsigned i = 0; i < 6u; i++) {
        HAL_GPIO_WritePin(pump_ports[i], pump_pins[i], GPIO_PIN_RESET);
        HAL_GPIO_WritePin(VALVE_PORT, valve_pins[i], GPIO_PIN_RESET);
        output(pump_ports[i], pump_pins[i]);
        output(VALVE_PORT, valve_pins[i]);
    }
    HAL_GPIO_WritePin(STEPPER_PORT, STEPPER_EN_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(STEPPER_PORT, STEPPER_DIR_PIN, GPIO_PIN_RESET);
    output(STEPPER_PORT, STEPPER_EN_PIN | STEPPER_DIR_PIN);
    HAL_GPIO_WritePin(LED_PORT, LED_STATUS_PIN | LED_CAN_PIN, GPIO_PIN_RESET);
    output(LED_PORT, LED_STATUS_PIN | LED_CAN_PIN);
    GPIO_InitTypeDef g = {0};
    g.Pin = LIFT_HOME_PIN;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_NOPULL; /* R16 10 k on the board */
    HAL_GPIO_Init(LIFT_HOME_PORT, &g);
}

void bsp_led(unsigned led, bool on)
{
    HAL_GPIO_WritePin(LED_PORT, led == 0 ? LED_STATUS_PIN : LED_CAN_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool bsp_bottom_switch(void)
{
    return HAL_GPIO_ReadPin(LIFT_HOME_PORT, LIFT_HOME_PIN) == GPIO_PIN_SET;
}

void bsp_pump(unsigned circuit, bool on)
{
    if (circuit < 6u) {
        HAL_GPIO_WritePin(pump_ports[circuit], pump_pins[circuit], on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

void bsp_valve(unsigned circuit, bool on)
{
    if (circuit < 6u) {
        HAL_GPIO_WritePin(VALVE_PORT, valve_pins[circuit], on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

void bsp_stepper_enable(bool on)
{
    HAL_GPIO_WritePin(STEPPER_PORT, STEPPER_EN_PIN, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}
