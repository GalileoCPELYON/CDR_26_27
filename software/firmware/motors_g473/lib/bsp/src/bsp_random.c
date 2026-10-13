/* Boot identifier from the true random number generator (RNG on HSI48). */
#include "bsp/board.h"
#include "bsp/bsp.h"

#define RNG_TIMEOUT_MS 10u

static bool rng_word(uint32_t *out)
{
    RCC->CRRCR |= RCC_CRRCR_HSI48ON;
    uint32_t start = HAL_GetTick();
    while ((RCC->CRRCR & RCC_CRRCR_HSI48RDY) == 0u) {
        if (HAL_GetTick() - start > RNG_TIMEOUT_MS) {
            return false;
        }
    }
    MODIFY_REG(RCC->CCIPR, RCC_CCIPR_CLK48SEL, 0u); /* 00: HSI48 */
    __HAL_RCC_RNG_CLK_ENABLE();
    RNG->CR |= RNG_CR_RNGEN;
    start = HAL_GetTick();
    bool ok = false;
    while (HAL_GetTick() - start <= RNG_TIMEOUT_MS) {
        const uint32_t sr = RNG->SR;
        if ((sr & (RNG_SR_SECS | RNG_SR_CECS)) != 0u) {
            break; /* seed or clock error: the output is not random */
        }
        if ((sr & RNG_SR_DRDY) != 0u) {
            *out = RNG->DR;
            ok = true;
            break;
        }
    }
    RNG->CR &= ~RNG_CR_RNGEN;
    __HAL_RCC_RNG_CLK_DISABLE();
    RCC->CRRCR &= ~RCC_CRRCR_HSI48ON;
    return ok;
}

uint16_t bsp_boot_id(bool *random)
{
    uint32_t word;
    *random = rng_word(&word);
    if (!*random) {
        /* Without the RNG, the chip's unique ID and the start-up timing:
         * distinct between boards, rarely between two boots of one. */
        const uint32_t *uid = (const uint32_t *)UID_BASE;
        word = uid[0] ^ (uid[1] * 2654435761u) ^ (uid[2] * 40503u) ^ SysTick->VAL ^ (HAL_GetTick() << 16);
    }
    uint16_t id = (uint16_t)(word ^ (word >> 16));
    return id != 0u ? id : 1u;
}
