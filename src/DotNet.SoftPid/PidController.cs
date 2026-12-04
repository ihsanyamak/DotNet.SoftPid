using System;

namespace DotNet.SoftPid;

/// <summary>
/// Industrial Soft-PID controller featuring setpoint ramping, deadband filtering,
/// derivative-on-measurement (no setpoint kick), conditional integration anti-windup,
/// Manual/Auto bumpless transfer, and LL/L/Normal/H/HH alarm evaluation.
/// </summary>
public sealed class PidController
{
    private double _rampedSetpoint;
    private double _integralTerm;
    private double _previousPv;
    private bool _initialized;

    public PidParameters Parameters { get; }
    public bool IsManualMode { get; private set; }
    public double ManualOutput { get; private set; }

    public PidController(PidParameters parameters)
    {
        Parameters = parameters ?? throw new ArgumentNullException(nameof(parameters));
        if (parameters.OutputMin >= parameters.OutputMax)
            throw new ArgumentException("OutputMin must be strictly less than OutputMax.", nameof(parameters));
    }

    public void Reset(double? initialProcessVariable = null)
    {
        _integralTerm = 0.0;
        _initialized = initialProcessVariable.HasValue;
        _previousPv = initialProcessVariable ?? 0.0;
        _rampedSetpoint = initialProcessVariable ?? Parameters.Setpoint;
    }

    /// <summary>Switches the controller to Manual mode holding <paramref name="manualOutput"/>.</summary>
    public void SetManualMode(double manualOutput)
    {
        if (!double.IsFinite(manualOutput))
            throw new ArgumentOutOfRangeException(nameof(manualOutput), "Manual output must be finite.");
        IsManualMode = true;
        ManualOutput = Math.Clamp(manualOutput, Parameters.OutputMin, Parameters.OutputMax);
    }

    /// <summary>Returns the controller to Auto mode cleanly (bumpless transfer from tracked manual state).</summary>
    public void SetAutoMode() => IsManualMode = false;

    /// <summary>Advances the PID controller by one control interval <paramref name="dtSeconds"/>.</summary>
    public PidStepResult Step(double processVariable, double dtSeconds, DateTimeOffset? timestampUtc = null)
    {
        if (!double.IsFinite(processVariable))
            throw new ArgumentOutOfRangeException(nameof(processVariable), "Process variable must be finite (check sensor fault status).");
        if (dtSeconds <= 0 || !double.IsFinite(dtSeconds))
            throw new ArgumentOutOfRangeException(nameof(dtSeconds), "dtSeconds must be a positive finite number.");

        var p = Parameters;
        if (p.OutputMin >= p.OutputMax)
            throw new InvalidOperationException("OutputMin must be strictly less than OutputMax.");

        if (!_initialized)
        {
            _previousPv = processVariable;
            _rampedSetpoint = p.SetpointRampRatePerSecond > 0 ? processVariable : p.Setpoint;
            _initialized = true;
        }

        // Manual mode: track integral and ramped SP for bumpless transfer back to Auto
        if (IsManualMode)
        {
            double manOut = Math.Clamp(ManualOutput, p.OutputMin, p.OutputMax);
            _rampedSetpoint = p.SetpointRampRatePerSecond > 0 ? processVariable : p.Setpoint;
            double manError = p.ReverseActing ? processVariable - _rampedSetpoint : _rampedSetpoint - processVariable;
            double manP = p.Kp * (Math.Abs(manError) <= p.Deadband ? 0.0 : manError);
            _integralTerm = Math.Clamp(manOut - manP, p.OutputMin, p.OutputMax);
            _previousPv = processVariable;

            return new PidStepResult(
                timestampUtc ?? DateTimeOffset.UtcNow,
                p.Setpoint,
                _rampedSetpoint,
                processVariable,
                manError,
                manP,
                _integralTerm,
                0.0,
                manOut,
                EvaluateAlarm(processVariable, p));
        }

        // Setpoint ramping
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

        double rawError = p.ReverseActing
            ? processVariable - _rampedSetpoint
            : _rampedSetpoint - processVariable;

        double error = Math.Abs(rawError) <= p.Deadband ? 0.0 : rawError;
        double pTerm = p.Kp * error;

        // Derivative-on-measurement (eliminates derivative kick on setpoint steps)
        double dPv = (processVariable - _previousPv) / dtSeconds;
        double dTerm = p.ReverseActing ? (p.Kd * dPv) : (-p.Kd * dPv);
        _previousPv = processVariable;

        // Conditional integration anti-windup
        double candidateIntegral = _integralTerm + (p.Ki * error * dtSeconds);
        double unclampedOutput = pTerm + candidateIntegral + dTerm;

        bool saturatingHigh = unclampedOutput > p.OutputMax && error > 0;
        bool saturatingLow = unclampedOutput < p.OutputMin && error < 0;
        if (!saturatingHigh && !saturatingLow)
            _integralTerm = Math.Clamp(candidateIntegral, p.OutputMin, p.OutputMax);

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
