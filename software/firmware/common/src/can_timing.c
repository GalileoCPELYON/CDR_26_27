#include "common/can_timing.h"

#define TQ_MIN 8u
#define TQ_MAX 25u /* beyond 25 the gain in resolution is not needed */

bool can_timing_compute(uint32_t kernel_hz, uint32_t bitrate, uint16_t sample_point_permille,
                        can_timing_t *out)
{
    if (bitrate == 0 || kernel_hz % bitrate != 0) {
        return false;
    }
    const uint32_t ticks = kernel_hz / bitrate;
    bool found = false;
    uint32_t best_err = 0xFFFFFFFFu;
    for (uint32_t tq = TQ_MAX; tq >= TQ_MIN; tq--) {
        if (ticks % tq != 0) {
            continue;
        }
        const uint32_t presc = ticks / tq;
        if (presc < 1 || presc > 512) {
            continue;
        }
        /* bit = 1 (sync) + seg1 + seg2 */
        uint32_t seg1 = (tq * sample_point_permille + 500u) / 1000u;
        seg1 = seg1 > 1 ? seg1 - 1u : 1u;
        if (seg1 < 2) {
            seg1 = 2;
        }
        uint32_t seg2 = tq - 1u - seg1;
        if (seg2 < 2 || seg2 > 128 || seg1 > 256) {
            continue;
        }
        const uint32_t sp = (1000u * (1u + seg1) + tq / 2u) / tq;
        const uint32_t err = sp > sample_point_permille ? sp - sample_point_permille
                                                        : sample_point_permille - sp;
        if (!found || err < best_err) {
            found = true;
            best_err = err;
            out->prescaler = (uint16_t)presc;
            out->seg1 = (uint16_t)seg1;
            out->seg2 = (uint8_t)seg2;
            out->sjw = (uint8_t)seg2;
            out->tq_per_bit = (uint16_t)tq;
            out->sample_point_permille = (uint16_t)sp;
        }
    }
    return found;
}
