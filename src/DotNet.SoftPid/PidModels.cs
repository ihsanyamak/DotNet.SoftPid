using System;

namespace DotNet.SoftPid;

public enum PidAlarmLevel
{
    LowLow,
    Low,
    Normal,
    High,
    HighHigh
}

public sealed class PidParameters
{
    public double Kp { get; set; } = 1.0;
    public double Ki { get; set; } = 0.2;
    public double Kd { get; set; } = 0.05;

    public double Setpoint { get; set; } = 50.0;

    /// <summary>Maximum setpoint change rate in engineering units per second (0 = disabled/instant).</summary>
    public double SetpointRampRatePerSecond { get; set; } = 0.0;

    public double OutputMin { get; set; } = 0.0;
    public double OutputMax { get; set; } = 100.0;

    /// <summary>Error magnitude below which error is treated as zero to avoid actuator chatter.</summary>
    public double Deadband { get; set; } = 0.0;

    /// <summary>If true, error = PV - SP (cooling / reverse acting); if false, error = SP - PV (heating / direct acting).</summary>
    public bool ReverseActing { get; set; } = false;

    public double? AlarmLowLow { get; set; }
    public double? AlarmLow { get; set; }
    public double? AlarmHigh { get; set; }
    public double? AlarmHighHigh { get; set; }
}

public sealed record PidStepResult(
    DateTimeOffset TimestampUtc,
    double TargetSetpoint,
    double RampedSetpoint,
    double ProcessVariable,
    double Error,
    double PTerm,
    double ITerm,
    double DTerm,
    double ManipulatedVariable,
    PidAlarmLevel AlarmLevel);
