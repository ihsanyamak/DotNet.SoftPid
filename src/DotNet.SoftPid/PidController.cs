using System;

namespace DotNet.SoftPid;

/// <summary>
/// Deterministic industrial Soft-PID controller featuring setpoint ramping,
/// deadband filtering, derivative-on-measurement (no setpoint kick),
/// conditional integration anti-windup, and LL/L/Normal/H/HH alarm evaluation.
/// </summary>
public sealed class PidController
{
    private double _rampedSetpoint;
    private double _integralTerm;
    private double _previousPv;
    private bool _initialized;

    public PidParameters Parameters { get; }

    public PidController(PidParameters parameters)
    {
        Parameters = parameters ?? throw new ArgumentNullException(nameof(parameters));
    }

    public void Reset(double? initialProcessVariable = null)
    {
        _integralTerm = 0.0;
        _initialized = initialProcessVariable.HasValue;
        _previousPv = initialProcessVariable ?? 0.0;
        _rampedSetpoint = initialProcessVariable ?? Parameters.Setpoint;
    }

    /// <summary>
    /// Advances the PID controller by one control interval <paramref name="dtSeconds"/>.
    /// </summary>
    public PidStepResult Step(double processVariable, double dtSeconds, DateTimeOffset? timestampUtc = null)
    {
        if (dtSeconds <= 0 || !double.IsFinite(dtSeconds))
            throw new ArgumentOutOfRangeException(nameof(dtSeconds), "dtSeconds must be a positive finite number.");

        var p = Parameters;
        if (!_initialized)
        {
            _previousPv = processVariable;
            _rampedSetpoint = p.SetpointRampRatePerSecond > 0 ? processVariable : p.Setpoint;
            _initialized = true;
        }

        // 1. Setpoint ramping
        if (p.SetpointRampRatePerSecond > 0)
        {
            double maxStep = p.SetpointRampRatePerSecond * dtSeconds;
            double deltaSp = p.Setpoint - _rampedSetpoint;
            _rampedSetpoint += Math.Clamp(deltaSp, -maxStep, maxStep);
        }
        else
        {
            _rampedSetpoint = p.Setpoint;
        }

        // 2. Error with direct/reverse acting and deadband
        double rawError = p.ReverseActing
            ? processVariable - _rampedSetpoint
            : _rampedSetpoint - processVariable;

        double error = Math.Abs(rawError) <= p.Deadband ? 0.0 : rawError;

        // 3. Proportional term
        double pTerm = p.Kp * error;

        // 4. Derivative-on-measurement (eliminates derivative kick on setpoint steps)
        double dPv = (processVariable - _previousPv) / dtSeconds;
        double dTerm = p.ReverseActing ? (p.Kd * dPv) : (-p.Kd * dPv);
        _previousPv = processVariable;

        // 5. Conditional integration anti-windup
        double candidateIntegral = _integralTerm + (p.Ki * error * dtSeconds);
        double unclampedOutput = pTerm + candidateIntegral + dTerm;
        double clampedOutput = Math.Clamp(unclampedOutput, p.OutputMin, p.OutputMax);

        bool saturatingHigh = unclampedOutput > p.OutputMax && error > 0;
        bool saturatingLow = unclampedOutput < p.OutputMin && error < 0;
        if (!saturatingHigh && !saturatingLow)
        {
            _integralTerm = Math.Clamp(candidateIntegral, p.OutputMin - Math.Abs(p.OutputMax), p.OutputMax + Math.Abs(p.OutputMin));
        }

        double finalOutput = Math.Clamp(pTerm + _integralTerm + dTerm, p.OutputMin, p.OutputMax);
        var alarm = EvaluateAlarm(processVariable, p);

        return new PidStepResult(
            timestampUtc ?? DateTimeOffset.UtcNow,
            p.Setpoint,
            _rampedSetpoint,
            processVariable,
            error,
            pTerm,
            _integralTerm,
            dTerm,
            finalOutput,
            alarm);
    }

    public static PidAlarmLevel EvaluateAlarm(double pv, PidParameters p)
    {
        if (p.AlarmHighHigh.HasValue && pv >= p.AlarmHighHigh.Value) return PidAlarmLevel.HighHigh;
        if (p.AlarmHigh.HasValue && pv >= p.AlarmHigh.Value) return PidAlarmLevel.High;
        if (p.AlarmLowLow.HasValue && pv <= p.AlarmLowLow.Value) return PidAlarmLevel.LowLow;
        if (p.AlarmLow.HasValue && pv <= p.AlarmLow.Value) return PidAlarmLevel.Low;
        return PidAlarmLevel.Normal;
    }
}
