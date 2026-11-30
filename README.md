# Xsignal4SVmodel

Reusable SystemVerilog models for event-driven mixed-signal simulation.
Extracted from prj_SVmodeling; this library contains model sources only.
It excludes testbenches, runners, MATLAB scripts, noise datasets, and simulation outputs.

## Modeling approach

Digital events carry supplementary continuous-time information:

- `xbit`: logic value and true edge offset in ps. True edge time is the scheduler time converted to ps plus `t_offset`.
- `xexp`: coefficients of a continuous segment, with helpers for evaluation and analytic integration.
- Oscillators solve for the next phase crossing and preserve accumulated phase when control changes.

The implementation draws on Park (2011), "Fast and Accurate Event-Driven Simulation of Mixed-Signal Systems with Data Supplementation", and Kim (2014), "Advanced Modeling and Simulation of High-Speed I/O Interfaces".

## Contents

| Location | Models |
| --- | --- |
| `src/svmodel_pkg.sv` | Shared signal types and waveform mathematics |
| `src/noise/` | Continuous phase-noise spline reader and reference-clock edge reader |
| `src/pll/` | PFD, charge pump / loop filter, VCO, divider, CPPLL top |
| `src/dpll/` | TDC, digital PI, DCO, fractional DSM, DTC and calibration, fractional frontend, DPLL top |
| `src/mmd/` | Structural dual-modulus and multi-modulus dividers |
| `src/mixed/` | DSM, DAC / RC, analog-input oscillator, mixed-DPLL top |

These are behavioral simulation models; the library as a whole is not intended for synthesis.
The PLL tops are reusable compositions, without simulation stimulus or testbench logging.

## External module integration

See [外部模块开发与联合仿真规范](MODULE_DEVELOPMENT.md) for connecting modules owned by another project to this library. Keep those modules, testbenches, and build configuration in their own project; no changes to this library or its `files.f` are required. The guide covers shared interfaces, time conversion, state evolution, event publication, and integration checks.

## Integration

`files.f` lists all sources in compilation order. Paths are relative to this library root.
For example, with ModelSim commands available, compile from this directory:

```powershell
vlib work
vlog -sv -work work -f files.f
```

For another project's build, resolve these paths against the library root and compile into that project's own simulation library. Supply your own testbench, simulator settings, and output directory. No fixed installation path or MATLAB dependency is required for the SV models.

### Interface contracts

- Edge offsets, `xexp.t0`, time-valued real parameters, and time-valued monitor outputs are expressed in ps (unless explicitly named otherwise, such as `_UI`). These physical units do not depend on the module timeunit.
- Sources ship with a default `1ps / 1fs`. Models normalize simulator time and delay scheduling explicitly, so their timeunit can be changed independently, including mixed timeunits across modules; callers need not use the same timeunit. Changing timeprecision is a separate concern: event ordering, `#1step`, and event capacity still require validation.
- Frequencies are in Hz; waveform poles are in 1/s; waveform integration returns V*s.
- Consumers must preserve `xbit.t_offset`, not just the logic value.
- Compile packages before their consumers. Compile `phase_noise_spline.sv` for VCO/DCO models even when phase noise is disabled.
- Noise data is external and optional. Enabling noise requires supplying compatible files via the module parameters; relative data paths resolve against the simulation working directory.
- `phase_noise_spline.sv` documents its spline CSV format; `noisy_reference_clock.sv` documents its edge CSV format. Data must cover the requested simulation duration and fit configured array capacities.
- Match behavioral-model and digital parameters to your own system; shipped PLL defaults are examples, not mandatory library settings.

The original implementation targets ModelSim 10.5b. Other simulators require validation of unpacked-struct ports and event scheduling. Native `event` handles are deliberately not embedded in the shared waveform structs; waveform consumers enumerate coefficient changes explicitly.

### Implementing time conversions

Perform conversions in the module that reads simulator time or schedules delays:

```systemverilog
localparam real PS_IN_TIMEUNIT = 1s / 1.0e12;
// Read simulator time as physical ps:
now_ps = $realtime / PS_IN_TIMEUNIT;
// Schedule a physical delay specified in ps:
#(delay_ps * PS_IN_TIMEUNIT);
```

Keep this constant in the consuming module scope: a package helper that reads
`$realtime` would use the package timeunit instead. The constant derives one ps
from `1s` using real arithmetic rather than a `1ps` literal, which could round
to zero in a scope with coarser timeprecision. Preserve `#0` and `#1step` as
scheduler operations; they are not ps-valued physical delays.

Timeunit normalization was checked with ModelSim 10.5b using model timeunits
of 1fs, 1ps, 1ns, 1us and a mixed-unit build, keeping timeprecision at 1fs.
The checks use an external validation workspace; no testbench or runner is
included in this source-only library.

## Provenance and release status

Model sources were extracted from the source project. Simulator-time reads and physical delay scheduling have since been normalized to remove the dependency on a 1ps module timeunit; public ps-valued interfaces are retained. In particular, divider source headers retain references to earlier implementations; those path comments are provenance, not runtime file dependencies.

No LICENSE file was found in the source project, and this extraction does not assign a license. Before publishing as open source, confirm rights to the included implementations and choose an appropriate license.
