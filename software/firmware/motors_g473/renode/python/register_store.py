# Plain register file: reads return the last value written (PWR, FLASH).
# PWR_SR2 (0x14) reads 0, so VOSF is already clear after a voltage scaling change.
if request.isInit:
    regs = {}
elif request.isWrite:
    regs[request.offset] = request.value
elif request.isRead:
    request.value = regs.get(request.offset, 0)
