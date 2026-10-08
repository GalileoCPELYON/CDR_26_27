//
// The robot around the board, for running the firmware in closed loop in
// Renode: the two SERVO42D speeds (from the FDCAN2 model) drive a
// differential base on the 3 x 2 m table; the odometry casters turn the
// TIM2/TIM4 counters and the yaw rate reaches the simulated MPU6050.
//
// Ground truth is in table coordinates (m, rad). The footprint is a
// rectangle; a step that would put a corner outside the table is not
// applied: the wheels slip against the border, the casters stand still and
// the firmware sees a blocked motion, as on the real table.
//
// Monitor:
//   sysbus.plant Snapshot              time, truth, firmware pose (0x7F1), rpm
//   sysbus.plant GyroBiasDps 0.5       disturbances: Blocked, LeftSlip,
//                                      GyroBiasDps, GyroScale
//
// The other models are reached by reflection: Renode compiles each included
// file on its own, so their types are not visible here.
//
using System;
using System.Globalization;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public class RobotPlant : IDoubleWordPeripheral, IKnownSize
    {
        public RobotPlant(IMachine machine, IPeripheral motorBus, IPeripheral robotBus, IPeripheral imu)
        {
            this.machine = machine;
            this.motorBus = motorBus;
            this.robotBus = robotBus;
            this.imu = imu;
            timer = new LimitTimer(machine.ClockSource, 1000, this, "plant", limit: 1,
                direction: Direction.Ascending, enabled: true, eventEnabled: true, autoUpdate: true);
            timer.LimitReached += Tick;
        }

        public void Reset()
        {
            casterTicks[0] = 0;
            casterTicks[1] = 0;
        }

        public long Size => 0x100;

        public uint ReadDoubleWord(long offset)
        {
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
        }

        // Geometry, set from robot.yaml by the scripts (defaults: robot.yaml).
        public double DriveWheelRadius { get; set; } = 0.035;
        public double DriveSeparation { get; set; } = 0.22;
        public double OdoWheelDiameter { get; set; } = 0.060;
        public double OdoSeparation { get; set; } = 0.200;
        public double TicksPerRev { get; set; } = 8000;
        public double FootprintLength { get; set; } = 0.25;
        public double FootprintWidth { get; set; } = 0.30;
        public double TableLength { get; set; } = 3.0;
        public double TableWidth { get; set; } = 2.0;

        // Ground truth on the table.
        public double X { get; set; } = 0.25;
        public double Y { get; set; } = 0.25;
        public double Theta { get; set; }

        // Disturbances.
        public bool Blocked { get; set; }
        public double LeftSlip { get; set; }      // fraction of the left caster travel lost
        public double GyroBiasDps { get; set; }
        public double GyroScale { get; set; }     // sensitivity error, 0.03 = +3 %

        public double LinearSpeed { get; private set; }
        public double AngularSpeed { get; private set; }
        public bool AgainstBorder { get; private set; }

        public string Snapshot()
        {
            var t = machine.ElapsedVirtualTime.TimeElapsed.TotalSeconds;
            var est = "nan nan nan";
            var hex = Call(robotBus, "LastFrame", (uint)0x7F1) as string;
            if(!string.IsNullOrEmpty(hex) && hex.Length >= 12)
            {
                Func<int, double> s16 = i => (short)Convert.ToUInt16(hex.Substring(2 * i + 2, 2) + hex.Substring(2 * i, 2), 16);
                est = string.Format(CultureInfo.InvariantCulture, "{0:F4} {1:F4} {2:F4}", s16(0) / 1000.0, s16(2) / 1000.0, s16(4) / 1000.0);
            }
            return string.Format(CultureInfo.InvariantCulture,
                "t={0:F3} truth={1:F4} {2:F4} {3:F4} est={4} rpm={5} {6} v={7:F3} w={8:F3} border={9}",
                t, X, Y, Theta, est, Rpm(1), Rpm(2), LinearSpeed, AngularSpeed, AgainstBorder ? 1 : 0);
        }

        private int Rpm(int address)
        {
            var r = Call(motorBus, "MksSpeed", address);
            return r is int v ? v : 0;
        }

        private static object Call(object target, string method, params object[] args)
        {
            var m = target?.GetType().GetMethod(method);
            return m?.Invoke(target, args);
        }

        private void Tick()
        {
            const double dt = 1e-3;
            // The right motor is mirrored on the chassis (firmware: mks_inverted).
            var wl = Rpm(1) / 60.0 * 2 * Math.PI;
            var wr = -Rpm(2) / 60.0 * 2 * Math.PI;
            var vl = wl * DriveWheelRadius;
            var vr = wr * DriveWheelRadius;
            var v = 0.5 * (vl + vr);
            var w = (vr - vl) / DriveSeparation;

            var mid = Theta + 0.5 * w * dt;
            var nx = X + v * dt * Math.Cos(mid);
            var ny = Y + v * dt * Math.Sin(mid);
            var nth = Theta + w * dt;
            AgainstBorder = !Inside(nx, ny, nth);
            if(Blocked || AgainstBorder)
            {
                v = 0;
                w = 0;
            }
            else
            {
                X = nx;
                Y = ny;
                Theta = Math.IEEERemainder(nth, 2 * Math.PI);
            }
            LinearSpeed = v;
            AngularSpeed = w;

            // Casters -> counters (ENC1 = TIM2 left, ENC2 = TIM4 right).
            var ticksPerMeter = TicksPerRev / (Math.PI * OdoWheelDiameter);
            casterTicks[0] += (v - w * OdoSeparation / 2) * dt * (1.0 - LeftSlip) * ticksPerMeter;
            casterTicks[1] += (v + w * OdoSeparation / 2) * dt * ticksPerMeter;
            machine.SystemBus.WriteDoubleWord(Tim2Cnt, (uint)(long)Math.Floor(casterTicks[0]));
            machine.SystemBus.WriteDoubleWord(Tim4Cnt, (uint)(long)Math.Floor(casterTicks[1]) & 0xFFFF);

            SetProperty(imu, "GyroZ", w * (1.0 + GyroScale) * 180.0 / Math.PI + GyroBiasDps);
        }

        private bool Inside(double x, double y, double theta)
        {
            var c = Math.Cos(theta);
            var s = Math.Sin(theta);
            foreach(var sx in new[] { -0.5, 0.5 })
            {
                foreach(var sy in new[] { -0.5, 0.5 })
                {
                    var bx = sx * FootprintLength;
                    var by = sy * FootprintWidth;
                    var px = x + c * bx - s * by;
                    var py = y + s * bx + c * by;
                    if(px < 0 || px > TableLength || py < 0 || py > TableWidth)
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        private static void SetProperty(object target, string name, double value)
        {
            target?.GetType().GetProperty(name)?.SetValue(target, value);
        }

        private readonly IMachine machine;
        private readonly IPeripheral motorBus;
        private readonly IPeripheral robotBus;
        private readonly IPeripheral imu;
        private readonly LimitTimer timer;
        private readonly double[] casterTicks = new double[2];

        private const ulong Tim2Cnt = 0x40000024;
        private const ulong Tim4Cnt = 0x40000824;
    }
}
