# STM32G4 ADC1 + ADC12 common (offset 0x300), single software conversions.
# Channel values in counts, settable from the monitor:
#   adc12 WriteDoubleWord 0x3F0 2708     (channel 6, VBAT_SENSE)
#   adc12 WriteDoubleWord 0x3F4 1505     (VREFINT)
ISR, CR, SQR1, DR = 0x00, 0x08, 0x30, 0x40
VBAT_SET, VREF_SET = 0x3F0, 0x3F4
ADRDY, EOC, EOS = 1 << 0, 1 << 2, 1 << 3
ADEN, ADDIS, ADSTART, ADCAL = 1 << 0, 1 << 1, 1 << 2, 1 << 31
if request.isInit:
    regs = {CR: 1 << 29, VBAT_SET: 2708, VREF_SET: 1505}
elif request.isWrite:
    o, v = request.offset, request.value
    if o == ISR:
        regs[ISR] = regs.get(ISR, 0) & ~v
    elif o == CR:
        if v & ADDIS:
            v &= ~(ADEN | ADDIS)
            regs[ISR] = regs.get(ISR, 0) & ~ADRDY
        if v & ADEN:
            regs[ISR] = regs.get(ISR, 0) | ADRDY
        if v & ADSTART:
            channel = (regs.get(SQR1, 0) >> 6) & 0x1F
            regs[DR] = regs[VBAT_SET] if channel == 6 else (regs[VREF_SET] if channel == 18 else 0)
            regs[ISR] = regs.get(ISR, 0) | EOC | EOS
            v &= ~ADSTART
        v &= ~ADCAL               # calibration completes at once
        regs[CR] = v
    else:
        regs[o] = v
elif request.isRead:
    o = request.offset
    request.value = regs.get(o, 0)
    if o == DR:
        regs[ISR] = regs.get(ISR, 0) & ~EOC
