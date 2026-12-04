using System;
using DotNet.SoftPid;

var parameters = new PidParameters
{
    Kp = 2.2,
    Ki = 0.45,
    Kd = 0.3,
    Setpoint = 75.0,
    SetpointRampRatePerSecond = 5.0,
    OutputMin = 0,
    OutputMax = 100,
    AlarmHigh = 80.0,
    AlarmHighHigh = 90.0,
    AlarmLow = 25.0
};

var pid = new PidController(parameters);
var plant = new FirstOrderPlantSimulator(initialPv: 20.0, ambient: 20.0, processGain: 1.2, timeConstantSeconds: 8.0);

Console.WriteLine("Time(s) | RampedSP |    PV    |   MV(%)  | Alarm");
Console.WriteLine("--------+----------+----------+----------+--------");

const double dt = 0.5;
for (int step = 0; step <= 60; step++)
{
    var res = pid.Step(plant.ProcessVariable, dt);
    if (step % 6 == 0)
        Console.WriteLine($"{step * dt,7:F1} | {res.RampedSetpoint,8:F2} | {res.ProcessVariable,8:F2} | {res.ManipulatedVariable,8:F2} | {res.AlarmLevel}");
    plant.Advance(res.ManipulatedVariable, dt);
}
