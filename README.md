# LinearActuatorSystem

An electric linear actuator turns a motor's spin into a straight push: a small
DC motor turns a lead screw, and a nut on that screw moves a carriage along a
guide. This library models one such actuator with
[Dyad](https://help.juliahub.com/dyad), from the 24 V supply all the way to the
carriage, along with the controller that keeps it moving at the right speed.

The actuator runs a back-and-forth move: speed up, cruise, stop, wait, then do
the same in reverse. Partway through the forward stroke, an 800 N load suddenly
starts pushing back on the carriage. The controller has to hold the commanded
speed through that load hit without drawing more current than the motor drive
allows.

The demo also shows three modelling patterns:

- **C++ in the loop**: the current controller is C++ code, compiled to a
  shared library and called at 20 kHz during the simulation.
- **A custom acausal component**: friction in the lead screw, with the
  friction law chosen by an `enum`.
- **Variants and Monte Carlo**: one named variant per friction law, and a
  parameter-tolerance study that compiles the model once and reruns it
  hundreds of times.

## Get this demo

This demo is part of the [DyadDemos](https://github.com/DyadLang/DyadDemos) collection.
Get it on its own with:

```sh
git clone https://github.com/DyadLang/LinearActuatorSystem.git
cd LinearActuatorSystem
```

## How it is put together

```
speed profile → speed PI → current PI → PWM → H-bridge → DC motor → gearbox → lead screw → carriage
                 (2 kHz)    (C++, 20 kHz)                    │         │     (screw friction)
                   ↑           ↑                              │         │
                   │           └──── armature current ────────┘         │
                   └───────────────── Hall speed sensor ────────────────┘
```

The controller is cascaded: two loops, one inside the other. The outer loop
compares the commanded motor speed with the Hall sensor's estimate and asks
for a motor current. The inner loop compares that request with the measured
armature current and sets the voltage across the motor. The inner loop is
tuned to respond much faster than the outer one, so the speed loop sees the
current loop as almost instantaneous.

The controller is digital, as it would be on the drive's microcontroller. The
speed loop is a discrete PI from the DiscreteComponents library, sampled at
2 kHz. The current loop is C++ code (`cpp/current_controller.cpp`), called
once per 20 kHz PWM period while the simulation runs: software in the loop.
A continuous version of the same controller is kept as a twin for linear
analysis, and the two can be compared side by side.

Friction in the screw nut and bearings is a component written for this demo.
Its law (none, viscous, Coulomb or Stribeck) is picked with an `enum`, and
each choice is a named variant of the actuator.

The power electronics are averaged over each switching cycle. The model gets
the average voltage and current right but leaves out the 20 kHz switching
ripple, which keeps the simulation fast.

With the default parameters, the 3000 rpm cruise speed moves the carriage at
50 mm/s. Each stroke is about 25 mm. Holding off the 800 N load takes about
2.9 A of motor current with the default Stribeck screw friction (2.6 A
without friction), well inside the 8 A current limit. The load hit pulls the
motor speed down by about 300 rpm, and the controller brings it back within
1 % in about 12 ms.

## Models

The following Dyad models are defined in the `dyad/` directory:

- **`LinearActuator`**: the complete system, wired as in the diagram above.
  Motor: 1 Ω, 1 mH, 0.05 N·m/A torque constant. Drive train: 5:1 gearbox,
  5 mm screw lead, 10 kg carriage. The 800 N load is applied at 0.3 s. Two
  structural parameters pick the configuration: `friction_law` (default
  Stribeck) and `digital` (default `true`). It also declares three analysis
  points for control design: the voltage command `u_v`, the measured current
  `y_i` and the measured speed `y_n`. The controller tuning is explained in
  its docstring.

- **Variants** of `LinearActuator`, each a one-line `extends`:
  `LinearActuatorNoFriction`, `LinearActuatorLinearFriction`,
  `LinearActuatorCoulombFriction`, and `LinearActuatorContinuous` (the
  continuous controller, for linearization).

- **`ActuatorController`**: holds either the digital or the continuous
  controller, chosen by its structural `digital` flag.

- **`DigitalCascadeController`** (`dyad/DigitalController.dyad`): the
  `DiscreteSpeedController` (clock, samplers, discrete PI with anti-windup,
  zero-order hold; output limited to ±8 A) feeding the
  `CppCurrentController`.

- **`CppCurrentController`**: an `external component` whose implementation
  is `dyad/cpp_current_controller.jl`. Every `Ts` a periodic event calls the
  C++ `current_ctrl_step` through `ccall` and holds the returned voltage
  until the next sample. The C++ is a PI with output clamping and
  conditional-integration anti-windup; its state is passed in and out on
  every call, so the library holds no memory between calls.

- **`CascadeController`**: the continuous design model of the controller,
  outer speed PI and inner current PI, both `LimPID` blocks with
  anti-windup.

- **`Friction`** (`dyad/Friction.dyad`): rotational friction between a shaft
  and its housing, with the law chosen by the `FrictionModel` enum:
  `NoFriction`, `Linear(d)`, `Coulomb(tau_C, d)` or
  `Stribeck(tau_brk, tau_C, w_brk, d)`. The law is structural, so a
  `NoFriction` model has no friction equation at all, and every numeric
  field (`drivetrain.friction.law__tau_C`, ...) is a tunable parameter. The
  sign function is smoothed with `tanh` so the model stays well behaved at
  standstill. `FrictionCurves` drives all four laws through a speed ramp so
  their characteristics can be plotted side by side.

- **`AveragedPWM`**: turns the voltage command into a modulation index for
  the bridge. It scales by the DC-link voltage, adds the modulator's
  1.5-period dead time (as a Padé approximation) and limits the index to
  ±0.98.

- **`AveragedHBridge`**: a cycle-averaged full H-bridge with 10 mΩ switch
  resistance. Power in from the DC link matches power out to the motor,
  minus the switch losses.

- **`HallSpeedSensor`**: estimates shaft speed in rpm. Real Hall sensors
  count edges over a short window (2 ms here). The model represents this as
  a first-order lag, which takes no torque from the shaft.

- **`LeadScrewDriveTrain`**: motor shaft → gearbox → screw inertia → lead
  screw → carriage mass with viscous guide friction, plus an input for the
  external load force. A `Friction` element acts on the screw shaft, with
  its law set by the structural parameter `friction_law` (default
  `NoFriction` when the drive train is used on its own). The gearbox and
  screw are rigid and backlash-free.

- **`SpeedProfile`**: the trapezoidal forward/reverse speed command. It
  ramps up over 0.1 s, cruises for 0.4 s, ramps down, waits 0.3 s and then
  repeats in reverse.

Each 1.8 s analysis simulates the full move: `LinearActuatorTransient`
(Stribeck friction, digital controller), one per friction variant
(`LinearActuatorNoFrictionTransient`, `...LinearFrictionTransient`,
`...CoulombFrictionTransient`) and `LinearActuatorContinuousTransient`.
`FrictionCurvesAnalysis` plots the friction laws.

## C++ in the loop

The C++ current controller is compiled into a shared library in
`cpp/build/` the first time a model needs it, so a C++ compiler must be
installed: `g++` on Linux, or the MSYS2 UCRT64 toolchain
(`C:\msys64\ucrt64\bin\g++.exe`) on Windows. To rebuild it by hand after
changing the C++:

```sh
julia +dyad-3.6.0 --project=. scripts/build_cpp.jl
```

Windows locks a loaded DLL, so rebuild only when no Julia session has the
package loaded.

## Scripts and walkthrough

The scripts use their own environment in `scripts/`, which adds plotting and
statistics on top of the package. Instantiate it once:

```sh
julia +dyad-3.6.0 --project=scripts -e "using Pkg; Pkg.instantiate()"
```

- **`scripts/walkthrough.ipynb`**: the demo step by step, from the friction
  component to the Monte Carlo study.
- **`scripts/run_variants.jl`**: runs every friction variant through the
  nominal stroke and through a slow 100 rpm move, where the friction laws
  really differ, and compares the digital and continuous controllers. Writes
  plots to `plots/`.
- **`scripts/monte_carlo.jl [N]`**: samples motor tolerances, screw
  friction, carriage mass and load force, and reports the spread of the
  speed dip, recovery time and current. The model is compiled once and each
  run only swaps parameter values, at a few seconds per run. Writes
  `plots/monte_carlo_N<N>.png` and `.csv`.

```sh
julia +dyad-3.6.0 --project=scripts scripts/run_variants.jl
julia +dyad-3.6.0 --project=scripts scripts/monte_carlo.jl 200
```

### Things worth knowing

- **Sample periods are structural parameters.** A clock period has to be a
  number when the model is built, so `Ts_speed` and `Ts_current` are
  `structural parameter`s.
- **An analysis cannot override a structural parameter of its model**, so
  each friction law and the continuous twin are named components that
  `extends LinearActuator(...)`.
- **Friction-law fields are set on the friction element itself**
  (`drivetrain.friction.law__tau_C`, ...) when changing them with `remake`.
- **Monte Carlo runs serially.** With `EnsembleThreads` the runs share
  mutable state in the discrete-time callbacks and either corrupt each other
  or crash.
- **The clocked model cannot be linearized** directly; use
  `LinearActuatorContinuous` for Bode plots or margins.

## Tests

`dyad/ComponentTests.dyad` has a test model for each building block, each
checked against a final value that can be worked out by hand:

- **`TestAveragedHBridge`**: an R-L load on a 24 V bridge, with the
  modulation index stepping from +0.5 to −0.5 at 50 ms. The load current
  must settle at −11.76 A, and the current drawn from the DC link at 5.88 A.
- **`TestAveragedPWM`**: a voltage command ramped from −30 V to +30 V,
  past the ±24 V the DC link can supply, then stepped down to −2 V at
  15 ms to show the dead time. The modulation index must start limited at
  −0.98 and end at −2/24.
- **`TestHallSpeedSensor`**: an inertia sped up to 10 rad/s by a torque
  pulse, then left to coast. The sensor must read 95.493 rpm at the end.
- **`TestLeadScrewDriveTrain`**: 5 mN·m on the input shaft, which becomes
  31.42 N at the carriage, against a 15.71 N opposing load from 1 s. The
  carriage must settle at 0.157 m/s against the guide friction.
- **`TestSpeedProfile`**: the default forward/reverse move. The speed
  command must be back at zero at the end.

Each test also compares its full output signal against a recording in
`test/snapshots/`.

`test/runtests.jl` adds checks on the new pieces:

- **C++ current controller**: one step from rest gives `v = kp·e` and
  `integ = ki·Ts·e`; a saturated step clamps the output and freezes the
  integrator.
- **Friction laws**: on the `FrictionCurves` ramp, each law gives its
  closed-form torque, the Stribeck curve peaks at `tau_brk` at `w_brk`, and
  the laws are odd in speed.
- **Every friction variant of the actuator**: the speed is back at 3000 rpm
  before the end of cruise, and the holding current against the 800 N load
  matches the hand calculation (load, guide and motor damping, plus the
  screw friction at cruise speed) to 0.2 %. The dip after the load hit is
  between 200 and 400 rpm, the stroke is 25 mm and the carriage comes back
  home.
- **Digital vs continuous**: the digital controller's dip is deeper than
  the continuous one's, but by less than 20 %, it overshoots by less than
  40 rpm, and both hold the same current.

## Next steps

[`demo.md`](demo.md) lists the control-design work this model is set up for.
None of it is implemented yet:

- find a trim point
- linearize `LinearActuatorContinuous` and produce Bode and root-locus plots
- tune the cascaded controller with `DiscreteAutoTuningProblem`
- check the tuned loop's disk margins, then run the tuned gains on the
  digital model

## Dyad version

Requires Dyad 3.6 (Julia 1.13.4, channel `dyad-3.6.0`). See the
[Dyad 3.6 upgrade validation report](docs/upgrade-3.6-validation.md) for the
analysis inventory, the 3.5/3.6 comparison and the test results.
