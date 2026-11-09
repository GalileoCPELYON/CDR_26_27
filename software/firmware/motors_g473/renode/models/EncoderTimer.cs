//
// General-purpose timer used as a quadrature counter (TIM2, TIM4). Renode has
// no encoder mode: the counter (CNT, offset 0x24) is written from outside,
// by RobotPlant or from the monitor:
//   sysbus WriteDoubleWord 0x40000024 8000
// Every other register just keeps what the firmware writes; SR (0x10) is
// rc_w0: a write keeps only the bits written as 1.
//
// A C# model rather than a Python peripheral: the firmware reads both
// counters every millisecond, and so does the plant write them.
//
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Timers
{
    public class EncoderTimer : IDoubleWordPeripheral, IKnownSize
    {
        public void Reset()
        {
            regs.Clear();
        }

        public long Size => 0x400;

        public uint ReadDoubleWord(long offset)
        {
            return regs.TryGetValue(offset, out var v) ? v : 0u;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == SR)
            {
                regs[SR] = ReadDoubleWord(SR) & value;
            }
            else
            {
                regs[offset] = value;
            }
        }

        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();

        private const long SR = 0x10;
    }
}
