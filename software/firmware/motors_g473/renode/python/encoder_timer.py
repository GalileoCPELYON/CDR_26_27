# General-purpose timer used as a quadrature counter. Renode has no encoder
# mode: the test moves the "wheel" by writing CNT (offset 0x24) from the
# monitor, e.g.  sysbus WriteDoubleWord 0x40000024 8000
# SR (0x10) is rc_w0: a write keeps only the bits written as 1.
SR, CNT = 0x10, 0x24
if request.isInit:
    regs = {}
elif request.isWrite:
    if request.offset == SR:
        regs[SR] = regs.get(SR, 0) & request.value
    else:
        regs[request.offset] = request.value
elif request.isRead:
    request.value = regs.get(request.offset, 0)
