# DotNet.SoftPid

[![Build & Test](https://github.com/ihsanyamak/DotNet.SoftPid/actions/workflows/ci.yml/badge.svg)](https://github.com/ihsanyamak/DotNet.SoftPid/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![.NET 8](https://img.shields.io/badge/.NET-8.0-512BD4.svg)](https://dotnet.microsoft.com/)

Zero-dependency industrial **Soft-PID** control engine for .NET 8 with setpoint ramping, derivative-on-measurement, conditional integration anti-windup, `LL/L/Normal/H/HH` process alarms, `IPidIoAdapter` hardware decoupling, and a built-in first-order plant simulator.

---

## Features

- **Setpoint Ramping:** Smooths sudden setpoint steps at a configurable rate (`SetpointRampRatePerSecond`).
- **Conditional Integration Anti-Windup:** Prevents integral runaway while the manipulated variable (MV) is clamped at `OutputMin`/`OutputMax`.
- **Derivative-on-Measurement:** Computes `D` from PV rate of change to eliminate setpoint derivative kick.
- **Manual/Auto Bumpless Transfer:** Tracks integral state during Manual mode (`SetManualMode`/`SetAutoMode`) so returning to Auto causes no output jump.
- **Direct & Reverse Acting:** Supports both heating (`SP - PV`) and cooling (`PV - SP`) control loops.
- **5-Band Industrial Alarms:** Built-in `LowLow`, `Low`, `Normal`, `High`, `HighHigh` status transitions.
- **Async `PidLoopRunner`:** Monotonic `Stopwatch`-timed `PeriodicTimer` loop over any `IPidIoAdapter` with `LoopError` recovery.

---

## Quick Example

```csharp
using DotNet.SoftPid;

var pid = new PidController(new PidParameters
{
    Kp = 2.2, Ki = 0.45, Kd = 0.3,
    Setpoint = 75.0,
    SetpointRampRatePerSecond = 5.0,
    OutputMin = 0, OutputMax = 100,
    AlarmHigh = 80.0, AlarmHighHigh = 90.0
});

var plant = new FirstOrderPlantSimulator(initialPv: 20.0);
for (int i = 0; i < 60; i++)
{
    var step = pid.Step(plant.ProcessVariable, dtSeconds: 0.5);
    plant.Advance(step.ManipulatedVariable, dtSeconds: 0.5);
}
```

## Build, Run Demo & Test

```bash
dotnet build --configuration Release
dotnet test --configuration Release
dotnet run --project samples/SoftPid.Demo
```

## License

MIT — see [LICENSE](LICENSE).

## Author

Developed by [İhsan Yamak](https://github.com/ihsanyamak).
