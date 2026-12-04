using System;
using DotNet.SoftPid;
using Xunit;

namespace DotNet.SoftPid.Tests;

public sealed class SoftPidTests
{
    [Fact]
    public void ClosedLoopSimulation_ConvergesAccuratelyToSetpoint()
    {
        var pid = new PidController(new PidParameters
        {
            Kp = 2.0, Ki = 0.5, Kd = 0.2,
            Setpoint = 75.0, OutputMin = 0, OutputMax = 100
        });
        var plant = new FirstOrderPlantSimulator(initialPv: 20.0, ambient: 20.0, processGain: 1.2, timeConstantSeconds: 8.0);

        PidStepResult last = null!;
        for (int i = 0; i < 400; i++)
        {
            last = pid.Step(plant.ProcessVariable, 0.25);
            plant.Advance(last.ManipulatedVariable, 0.25);
        }

        Assert.InRange(plant.ProcessVariable, 74.5, 75.5);
        Assert.Equal(PidAlarmLevel.Normal, last.AlarmLevel);
    }

    [Fact]
    public void SetpointRamping_LimitsRateOfChangePerSecond()
    {
        var pid = new PidController(new PidParameters
        {
            Kp = 1.0, Ki = 0, Kd = 0,
            Setpoint = 100.0, SetpointRampRatePerSecond = 10.0
        });

        var r1 = pid.Step(20.0, 1.0);
        var r2 = pid.Step(25.0, 1.0);
        Assert.Equal(30.0, r1.RampedSetpoint, precision: 5);
        Assert.Equal(40.0, r2.RampedSetpoint, precision: 5);
    }

    [Fact]
    public void AntiWindup_PreventsIntegralRunawayDuringOutputSaturation()
    {
        var pid = new PidController(new PidParameters
        {
            Kp = 5.0, Ki = 2.0, Kd = 0.0,
            Setpoint = 100.0, OutputMin = 0, OutputMax = 100
        });

        PidStepResult res = null!;
        for (int i = 0; i < 50; i++)
            res = pid.Step(0.0, 1.0); // Stuck at 0 -> saturated at 100

        Assert.Equal(100.0, res.ManipulatedVariable);
        Assert.True(res.ITerm <= 100.0, $"Integral should not wind up unchecked, got {res.ITerm}");
    }

    [Fact]
    public void ReverseActing_IncreasesOutputWhenPvExceedsSetpoint()
    {
        var coolingPid = new PidController(new PidParameters
        {
            Kp = 2.0, Ki = 0.0, Kd = 0.0,
            Setpoint = 25.0, ReverseActing = true, OutputMin = 0, OutputMax = 100
        });

        var res = coolingPid.Step(35.0, 1.0);
        Assert.Equal(20.0, res.ManipulatedVariable, precision: 5);
    }

    [Theory]
    [InlineData(5.0, PidAlarmLevel.LowLow)]
    [InlineData(15.0, PidAlarmLevel.Low)]
    [InlineData(50.0, PidAlarmLevel.Normal)]
    [InlineData(85.0, PidAlarmLevel.High)]
    [InlineData(95.0, PidAlarmLevel.HighHigh)]
    public void AlarmEvaluator_ClassifiesAllFiveAlarmBands(double pv, PidAlarmLevel expected)
    {
        var p = new PidParameters { AlarmLowLow = 10, AlarmLow = 20, AlarmHigh = 80, AlarmHighHigh = 90 };
        Assert.Equal(expected, PidController.EvaluateAlarm(pv, p));
    }
}
