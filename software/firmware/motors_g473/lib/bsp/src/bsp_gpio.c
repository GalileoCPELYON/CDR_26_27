#include "bsp/board.h"
#include "bsp/bsp.h"

void bsp_gpio_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};

    /* LED off (active low) before the pin becomes an output. */
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
    g.Pin = LED_PIN;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &g);

    /* PB4 resets as NJTRST with a pull-up, which would put the MPU6050 at
     * 0x69: drive AD0 low before talking to it. */
    HAL_GPIO_WritePin(IMU_AD0_PORT, IMU_AD0_PIN, GPIO_PIN_RESET);
    g.Pin = IMU_AD0_PIN;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(IMU_AD0_PORT, &g);

    /* MPU6050 INT and the unused auxiliary bus: inputs, pulled down. */
    g.Pin = IMU_INT_PIN;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(IMU_INT_PORT, &g);
    g.Pin = GPIO_PIN_12;
    HAL_GPIO_Init(GPIOC, &g);
    g.Pin = GPIO_PIN_2;
    HAL_GPIO_Init(GPIOD, &g);

    /* The ToF sensors held in their shutdown until the self-test brings them
     * up one by one (ADR-066). */
    HAL_GPIO_WritePin(TOF_XSHUT_LOW_PORT, TOF_XSHUT_LOW_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(TOF_XSHUT_MIDDLE_PORT, TOF_XSHUT_MIDDLE_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(TOF_XSHUT_HIGH_PORT, TOF_XSHUT_HIGH_PIN, GPIO_PIN_RESET);
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Pin = TOF_XSHUT_LOW_PIN;
    HAL_GPIO_Init(TOF_XSHUT_LOW_PORT, &g);
    g.Pin = TOF_XSHUT_MIDDLE_PIN;
    HAL_GPIO_Init(TOF_XSHUT_MIDDLE_PORT, &g);
    g.Pin = TOF_XSHUT_HIGH_PIN;
    HAL_GPIO_Init(TOF_XSHUT_HIGH_PORT, &g);

    /* Rear limit switches, NC to ground: pulled up, a press or a cut wire
     * reads high. */
    g.Pin = DOCK_SWITCH_LEFT_PIN | DOCK_SWITCH_RIGHT_PIN;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(DOCK_SWITCH_PORT, &g);
}

void bsp_tof_enable(unsigned row, bool on)
{
    static GPIO_TypeDef *const ports[3] = {TOF_XSHUT_LOW_PORT, TOF_XSHUT_MIDDLE_PORT, TOF_XSHUT_HIGH_PORT};
    static const uint16_t pins[3] = {TOF_XSHUT_LOW_PIN, TOF_XSHUT_MIDDLE_PIN, TOF_XSHUT_HIGH_PIN};
    if (row < 3u) {
        HAL_GPIO_WritePin(ports[row], pins[row], on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

bool bsp_dock_switch(unsigned side)
{
    const uint16_t pin = side == 0 ? DOCK_SWITCH_LEFT_PIN : DOCK_SWITCH_RIGHT_PIN;
    return HAL_GPIO_ReadPin(DOCK_SWITCH_PORT, pin) == GPIO_PIN_SET;
}

void bsp_led(bool on)
{
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}
