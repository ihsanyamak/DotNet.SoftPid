using System;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;

namespace DotNet.SoftPid;

public interface IPidIoAdapter
{
    Task<double> ReadProcessVariableAsync(CancellationToken ct = default);
    Task WriteManipulatedVariableAsync(double value, CancellationToken ct = default);
}

/// <summary>
/// First-order lag process simulator (<c>dPV/dt = (Gain * MV - (PV - Ambient)) / TimeConstant</c>)
/// for testing and tuning PID loops without physical field hardware.
/// </summary>
public sealed class FirstOrderPlantSimulator : IPidIoAdapter
{
    public double ProcessVariable { get; private set; }
    public double Ambient { get; }
    public double ProcessGain { get; }
    public double TimeConstantSeconds { get; }
    public double DefaultStepSeconds { get; }

    public FirstOrderPlantSimulator(
        double initialPv = 20.0,
        double ambient = 20.0,
        double processGain = 1.2,
        double timeConstantSeconds = 10.0,
        double defaultStepSeconds = 0.2)
    {
        ProcessVariable = initialPv;
        Ambient = ambient;
        ProcessGain = processGain;
        TimeConstantSeconds = Math.Max(0.1, timeConstantSeconds);
        DefaultStepSeconds = Math.Max(0.001, defaultStepSeconds);
    }

    public double Advance(double manipulatedVariable, double dtSeconds)
    {
        double dpv = ((ProcessGain * manipulatedVariable) - (ProcessVariable - Ambient)) / TimeConstantSeconds;
        ProcessVariable += dpv * dtSeconds;
        return ProcessVariable;
    }

    public Task<double> ReadProcessVariableAsync(CancellationToken ct = default) => Task.FromResult(ProcessVariable);

    public Task WriteManipulatedVariableAsync(double value, CancellationToken ct = default)
    {
        Advance(value, DefaultStepSeconds);
        return Task.CompletedTask;
    }
}

/// <summary>
/// Executes a <see cref="PidController"/> continuously on a fixed <see cref="PeriodicTimer"/> cadence
/// using a monotonic <see cref="Stopwatch"/> clock and fault-tolerant scan error handling.
/// </summary>
public sealed class PidLoopRunner : IAsyncDisposable
{
    private readonly PidController _controller;
    private readonly IPidIoAdapter _io;
    private readonly TimeSpan _interval;
    private CancellationTokenSource? _cts;
    private Task? _runnerTask;
    private PidAlarmLevel _lastAlarm = PidAlarmLevel.Normal;

    public event Action<PidStepResult>? StepExecuted;
    public event Action<PidAlarmLevel, PidAlarmLevel, double>? AlarmChanged;
    public event Action<Exception>? LoopError;

    public PidLoopRunner(PidController controller, IPidIoAdapter ioAdapter, TimeSpan? scanInterval = null)
    {
        _controller = controller ?? throw new ArgumentNullException(nameof(controller));
        _io = ioAdapter ?? throw new ArgumentNullException(nameof(ioAdapter));
        _interval = scanInterval ?? TimeSpan.FromMilliseconds(200);
    }

    public void Start()
    {
        if (_runnerTask is not null) return;
        _cts = new CancellationTokenSource();
        var token = _cts.Token;

        _runnerTask = Task.Run(async () =>
        {
            using var timer = new PeriodicTimer(_interval);
            long lastTick = Stopwatch.GetTimestamp();

            while (await timer.WaitForNextTickAsync(token).ConfigureAwait(false))
            {
                long nowTick = Stopwatch.GetTimestamp();
                double dt = Math.Max(0.001, Stopwatch.GetElapsedTime(lastTick, nowTick).TotalSeconds);
                lastTick = nowTick;

                try
                {
                    double pv = await _io.ReadProcessVariableAsync(token).ConfigureAwait(false);
                    var result = _controller.Step(pv, dt, DateTimeOffset.UtcNow);
                    await _io.WriteManipulatedVariableAsync(result.ManipulatedVariable, token).ConfigureAwait(false);

                    StepExecuted?.Invoke(result);
                    if (result.AlarmLevel != _lastAlarm)
                    {
                        var prev = _lastAlarm;
                        _lastAlarm = result.AlarmLevel;
                        AlarmChanged?.Invoke(prev, result.AlarmLevel, result.ProcessVariable);
                    }
                }
                catch (OperationCanceledException) when (token.IsCancellationRequested)
                {
                    throw;
                }
                catch (Exception ex)
                {
                    LoopError?.Invoke(ex);
                }
            }
        }, token);
    }

    public async ValueTask DisposeAsync()
    {
        if (_cts is not null)
        {
            await _cts.CancelAsync().ConfigureAwait(false);
            if (_runnerTask is not null)
            {
                try { await _runnerTask.ConfigureAwait(false); } catch (OperationCanceledException) { }
            }
            _cts.Dispose();
            _cts = null;
            _runnerTask = null;
        }
    }
}
