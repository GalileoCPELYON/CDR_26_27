//
// MPU6050 behind an I2C controller, for running the firmware in Renode.
// Register file with auto-increment, reset through PWR_MGMT_1, measurement
// registers computed from properties settable in the monitor:
//   i2c3.mpu6050 GyroZ 12.5      (deg/s)
//   i2c3.mpu6050 AccelZ 1.0      (g)
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class MPU6050 : II2CPeripheral
    {
        public MPU6050()
        {
            Reset();
        }

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[PwrMgmt1] = 0x40;
            address = 0;
            AccelZ = 1.0;
            Temperature = 25.0;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            address = data[0] & 0x7F;
            for(var i = 1; i < data.Length; i++)
            {
                var value = data[i];
                if(address == PwrMgmt1 && (value & 0x80) != 0)
                {
                    var keep = address;
                    Reset();
                    address = keep;
                    this.Log(LogLevel.Info, "device reset");
                }
                else if(address != WhoAmI)
                {
                    regs[address] = value;
                }
                address = (address + 1) & 0x7F;
            }
        }

        public byte[] Read(int count = 1)
        {
            Refresh();
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = regs[address];
                address = (address + 1) & 0x7F;
            }
            return result;
        }

        public void FinishTransmission()
        {
        }

        public double AccelX { get; set; }
        public double AccelY { get; set; }
        public double AccelZ { get; set; }
        public double GyroX { get; set; }
        public double GyroY { get; set; }
        public double GyroZ { get; set; }
        public double Temperature { get; set; }
        public byte Identity { get; set; } = 0x68;

        private void Refresh()
        {
            double[] gyroLsb = { 131.0, 65.5, 32.8, 16.4 };
            double[] accelLsb = { 16384.0, 8192.0, 4096.0, 2048.0 };
            var gl = gyroLsb[(regs[GyroConfig] >> 3) & 3];
            var al = accelLsb[(regs[AccelConfig] >> 3) & 3];
            Put(0x3B, AccelX * al);
            Put(0x3D, AccelY * al);
            Put(0x3F, AccelZ * al);
            Put(0x41, (Temperature - 36.53) * 340.0);
            Put(0x43, GyroX * gl);
            Put(0x45, GyroY * gl);
            Put(0x47, GyroZ * gl);
            regs[WhoAmI] = Identity;
        }

        private void Put(int at, double value)
        {
            var v = (short)Math.Max(-32768, Math.Min(32767, Math.Round(value)));
            regs[at] = (byte)((ushort)v >> 8);
            regs[at + 1] = (byte)((ushort)v & 0xFF);
        }

        private readonly byte[] regs = new byte[128];
        private int address;

        private const int GyroConfig = 0x1B;
        private const int AccelConfig = 0x1C;
        private const int PwrMgmt1 = 0x6B;
        private const int WhoAmI = 0x75;
    }
}
