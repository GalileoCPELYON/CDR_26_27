//
// STM32G4 FDCAN (classic CAN subset) for running the firmware in Renode.
//
// Models what the ST HAL relies on: the CCCR init/clock-stop handshakes, the
// fixed message RAM layout of the G4 (RM0440: 28 standard filters, 8
// extended, 3-element RX FIFO 0/1, TX event FIFO and TX FIFO, 0x350 bytes
// per instance), RX FIFO 0 with its get/put indices and acknowledge, the
// TX FIFO queue, the RF0N interrupt on line 0 and the internal loopback test
// mode. Frames sent in normal mode are logged and, if EmulateMks is set,
// answered by two simulated MKS SERVO42D (addresses 1 and 2).
//
// Monitor helpers:
//   fdcan3 InjectFrame 0x123 "0102AABB"     queue a received frame
//   fdcan2 MksSpeed 1                        current rpm of motor 1
//   fdcan3 LastFrame 0x311                   data of the last frame sent with that id
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.CAN
{
    public class STM32G4_FDCAN : IDoubleWordPeripheral, IKnownSize
    {
        public STM32G4_FDCAN(IMachine machine, ulong messageRam, bool emulateMks = false)
        {
            this.machine = machine;
            this.messageRam = messageRam;
            EmulateMks = emulateMks;
            IRQ0 = new GPIO();
            IRQ1 = new GPIO();
            Reset();
        }

        public void Reset()
        {
            regs.Clear();
            regs[CCCR] = 0x1; // INIT after reset
            rxFill = 0;
            rxGet = 0;
            rxPut = 0;
            txPut = 0;
            TxFrames = 0;
            lastTx.Clear();
            motors.Clear();
            motors[1] = new Motor();
            motors[2] = new Motor();
            IRQ0.Unset();
            IRQ1.Unset();
        }

        public long Size => 0x400;
        public GPIO IRQ0 { get; }
        public GPIO IRQ1 { get; }
        public bool EmulateMks { get; set; }
        public ulong TxFrames { get; private set; }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case CREL:
                return 0x32141218;
            case ENDN:
                return 0x87654321;
            case CCCR:
            {
                var v = Get(CCCR);
                // CSA follows CSR immediately
                return (v & ~CSA) | ((v & CSR) != 0 ? CSA : 0u);
            }
            case RXF0S:
                return (uint)rxFill | ((uint)rxGet << 8) | ((uint)rxPut << 16) | (rxFill == RxElements ? 1u << 24 : 0u);
            case TXFQS:
                return (uint)TxElements | ((uint)txPut << 16);
            default:
                return Get(offset);
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case IR:
                regs[IR] = Get(IR) & ~value; // write 1 to clear
                break;
            case RXF0A:
                if(rxFill > 0 && value == rxGet)
                {
                    rxGet = (rxGet + 1) % RxElements;
                    rxFill--;
                }
                break;
            case TXBAR:
                for(var k = 0; k < TxElements; k++)
                {
                    if((value & (1u << k)) != 0)
                    {
                        Transmit(k);
                    }
                }
                txPut = (txPut + 1) % TxElements;
                regs[TXBTO] = Get(TXBTO) | value;
                break;
            default:
                regs[offset] = value;
                break;
            }
            UpdateInterrupts();
        }

        public void InjectFrame(uint id, string hex)
        {
            var data = Enumerable.Range(0, hex.Length / 2).Select(i => Convert.ToByte(hex.Substring(2 * i, 2), 16)).ToArray();
            Receive(id, data);
        }

        public string LastFrame(uint id)
        {
            return lastTx.TryGetValue(id, out var hex) ? hex : "";
        }

        public int MksSpeed(int address)
        {
            return motors.TryGetValue(address, out var m) ? m.Rpm : 0;
        }

        public bool MksEnabled(int address)
        {
            return motors.TryGetValue(address, out var m) && m.Enabled;
        }

        private void Transmit(int index)
        {
            var element = messageRam + TfqOffset + (ulong)(index * ElementSize);
            var t0 = machine.SystemBus.ReadDoubleWord(element);
            var t1 = machine.SystemBus.ReadDoubleWord(element + 4);
            var id = (t0 >> 18) & 0x7FF;
            var dlc = (int)Math.Min(8, (t1 >> 16) & 0xF);
            var data = new byte[dlc];
            for(var i = 0; i < dlc; i++)
            {
                var word = machine.SystemBus.ReadDoubleWord(element + 8 + (ulong)(i / 4 * 4));
                data[i] = (byte)(word >> (8 * (i % 4)));
            }
            TxFrames++;
            var hex = BitConverter.ToString(data).Replace("-", "");
            lastTx[id] = hex;
            this.Log(LogLevel.Info, "TX id=0x{0:X3} data={1}", id, hex);

            if((Get(CCCR) & CCCR_INIT) != 0)
            {
                return; // not started
            }
            if((Get(CCCR) & CCCR_TEST) != 0 && (Get(TEST) & TEST_LBCK) != 0)
            {
                Receive(id, data);
                return;
            }
            if(EmulateMks)
            {
                MksAnswer(id, data);
            }
        }

        private void Receive(uint id, byte[] data)
        {
            if(rxFill == RxElements)
            {
                regs[IR] = Get(IR) | IR_RF0L;
                this.Log(LogLevel.Warning, "RX FIFO 0 full, frame 0x{0:X3} lost", id);
                UpdateInterrupts();
                return;
            }
            var element = messageRam + Rf0Offset + (ulong)(rxPut * ElementSize);
            machine.SystemBus.WriteDoubleWord(element, (id & 0x7FF) << 18);
            machine.SystemBus.WriteDoubleWord(element + 4, (uint)(data.Length & 0xF) << 16);
            for(var w = 0; w < 2; w++)
            {
                uint word = 0;
                for(var b = 0; b < 4; b++)
                {
                    var i = 4 * w + b;
                    if(i < data.Length)
                    {
                        word |= (uint)data[i] << (8 * b);
                    }
                }
                machine.SystemBus.WriteDoubleWord(element + 8 + (ulong)(4 * w), word);
            }
            rxPut = (rxPut + 1) % RxElements;
            rxFill++;
            regs[IR] = Get(IR) | IR_RF0N;
            UpdateInterrupts();
        }

        private void UpdateInterrupts()
        {
            // The firmware routes RX FIFO 0 to interrupt line 0 (ILS = 0).
            var pending = Get(IR) & Get(IE);
            IRQ0.Set(pending != 0 && (Get(ILE) & 1) != 0);
            IRQ1.Set(false);
        }

        private void MksAnswer(uint id, byte[] data)
        {
            if(data.Length < 2 || !motors.TryGetValue((int)id, out var m))
            {
                return;
            }
            uint sum = id;
            for(var i = 0; i < data.Length - 1; i++)
            {
                sum += data[i];
            }
            if((byte)sum != data[data.Length - 1])
            {
                this.Log(LogLevel.Warning, "MKS {0}: bad checksum", id);
                return;
            }
            var now = machine.ElapsedVirtualTime.TimeElapsed.TotalSeconds;
            m.Turns += m.Rpm / 60.0 * (now - m.LastUpdate);
            m.LastUpdate = now;
            byte[] reply;
            switch(data[0])
            {
            case 0xF3:
                m.Enabled = data[1] != 0;
                if(!m.Enabled)
                {
                    m.Rpm = 0;
                }
                reply = new byte[] { 0xF3, 1 };
                break;
            case 0xF6:
            {
                var mag = ((data[1] & 0x0F) << 8) | data[2];
                var ok = m.Enabled;
                if(ok)
                {
                    m.Rpm = (data[1] & 0x80) != 0 ? -mag : mag;
                }
                reply = new byte[] { 0xF6, (byte)(ok ? 1 : 0) };
                break;
            }
            case 0xF7:
                m.Rpm = 0;
                reply = new byte[] { 0xF7, 1 };
                break;
            case 0x32:
            {
                var v = (ushort)(short)m.Rpm;
                reply = new byte[] { 0x32, (byte)(v >> 8), (byte)v };
                break;
            }
            case 0x31:
            {
                var v = (ulong)(long)Math.Round(m.Turns * 0x4000);
                reply = new byte[] { 0x31, (byte)(v >> 40), (byte)(v >> 32), (byte)(v >> 24), (byte)(v >> 16), (byte)(v >> 8), (byte)v };
                break;
            }
            default:
                return;
            }
            var frame = new byte[reply.Length + 1];
            Array.Copy(reply, frame, reply.Length);
            uint s = id;
            foreach(var b in reply)
            {
                s += b;
            }
            frame[reply.Length] = (byte)s;
            Receive(id, frame);
        }

        private uint Get(long offset)
        {
            return regs.TryGetValue(offset, out var v) ? v : 0u;
        }

        private class Motor
        {
            public bool Enabled;
            public int Rpm;
            public double Turns;
            public double LastUpdate;
        }

        private readonly IMachine machine;
        private readonly ulong messageRam;
        private readonly Dictionary<long, uint> regs = new Dictionary<long, uint>();
        private readonly Dictionary<uint, string> lastTx = new Dictionary<uint, string>();
        private readonly Dictionary<int, Motor> motors = new Dictionary<int, Motor>();
        private int rxFill, rxGet, rxPut, txPut;

        private const long CREL = 0x00, ENDN = 0x04, TEST = 0x10, CCCR = 0x18, IR = 0x50, IE = 0x54,
            ILE = 0x5C, RXF0S = 0x90, RXF0A = 0x94, TXFQS = 0xC4,
            TXBAR = 0xCC, TXBTO = 0xD4;
        private const uint CCCR_INIT = 1u << 0, CSA = 1u << 3, CSR = 1u << 4, CCCR_TEST = 1u << 7;
        private const uint TEST_LBCK = 1u << 4, IR_RF0N = 1u << 0, IR_RF0L = 1u << 2;
        private const int RxElements = 3, TxElements = 3, ElementSize = 72;
        private const ulong Rf0Offset = 0xB0, TfqOffset = 0x278;
    }
}
