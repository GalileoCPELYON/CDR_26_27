# STM32G4 RCC: oscillators report ready as soon as they are enabled, the
# system clock switch status follows the request. Other registers store.
CR, CFGR, CSR, CRRCR = 0x00, 0x08, 0x94, 0x98
if request.isInit:
    regs = {CR: 0x00000500}
elif request.isWrite:
    regs[request.offset] = request.value
elif request.isRead:
    v = regs.get(request.offset, 0)
    if request.offset == CR:
        v &= ~((1 << 10) | (1 << 17) | (1 << 25))
        if v & (1 << 8):
            v |= 1 << 10          # HSIRDY
        if v & (1 << 16):
            v |= 1 << 17          # HSERDY
        if v & (1 << 24):
            v |= 1 << 25          # PLLRDY
    elif request.offset == CFGR:
        v = (v & ~0xC) | ((v & 0x3) << 2)   # SWS = SW
    elif request.offset == CSR:
        v = (v & ~0x2) | ((v & 0x1) << 1)   # LSIRDY = LSION
    elif request.offset == CRRCR:
        v = (v & ~0x2) | ((v & 0x1) << 1)   # HSI48RDY = HSI48ON
    request.value = v
