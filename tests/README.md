# Checking the port against Luminary 099

The test suite asks three different questions. Does each routine agree
on known inputs? Does guidance carry the right state across a descent?
Do navigation, guidance, engine control, displays and alarm recovery still
agree when connected to one another?

The live suite runs the original assembly in yaAGC. It checks 37,729 automatic
guidance passes and, separately, four sensor replays with 1,463 guidance
passes and 27,320 attitude control cycles. The simulation supplies common
inputs to both implementations. It makes no claim of equivalence for every
AGC instruction, peripheral, trajectory or possible program state.

## Run the checks

`cargo test --offline --locked` runs the full frozen replay, 22 isolated
reference records, 143 subsystem cases, 24 gimbal boundary cases, arithmetic
regressions, scripted flights and terminal interactions. The four sensor
replays run the Rust simulator offline. Checking those against the original
requires the live suite. To print the mode changes for just the replay,
run this from the repository root.

```sh
cargo test --offline --locked --test replay -- --nocapture
```

To check the saved records against a fresh build and run additional live
comparisons, use a POSIX shell with Git, Make, a C compiler, tar and Rust.

```sh
sh tests/verify.sh
```

The script runs the entire Rust suite with live comparisons enabled.
The first live run downloads the pinned Virtual AGC sources into
`target/yaagc/upstream`. Both commands write `target/yaagc/replay.csv`.
The offline test writes only the frozen comparison. The live run includes
all the cases below and a separate diagnostic. A failed scored comparison
returns a nonzero exit status. Both commands leave the checked-in references untouched.

## How to audit the reference

1. [verify.sh](verify.sh) extracts [Virtual AGC at the pinned revision](https://github.com/virtualagc/virtualagc/tree/64b069088ee842b1852b6530ef4ce2d6e7e21cd4/Luminary099)
   into a fresh temporary directory. It builds yaYUL, assembles `MAIN.agc`,
   and compares all 73,728 bytes against a separate conversion of the
   [AP11ROPE octal transcription](https://github.com/virtualagc/virtualagc/blob/64b069088ee842b1852b6530ef4ce2d6e7e21cd4/Luminary099/AP11ROPE.binsource).
   That listing comes from a 1971 reconstruction. The comparison checks the
   transcriptions and assembly process. It does not authenticate a flown ROM.
2. The [C recorder](reference.c) loads the image and octal mission parameters
   into yaAGC. It supplies inputs at entry points and reads registers at
   breakpoints. It links no Rust code and implements no guidance equations.
   The script verifies that the 22 [routine outputs](yaagc/reference.txt)
   and all 343 [descent outputs](yaagc/descent.txt) regenerate byte for byte.
3. [luminary.rs](luminary.rs) reads the same 22 records to check individual
   routines, including window direction and the P66 altitude rate.
   [replay.rs](replay.rs) drives one Rust guidance instance per trajectory.
   It reads the saved output offline and runs the recorder directly in the
   live suite. [systems.rs](systems.rs) checks the subsystem records with the
   [routine recorder](systems.h). [instrumented.rs](instrumented.rs) and the
   [flight recorder](flight.h) compare complete sensor histories.

The image SHA-256 is
`1f5326e038de5b741b2f27b01ec949dbd688cf1906994e997402587c8628f40e`.
yaYUL reports zero fatal errors and a possible bank overflow warning at
line 1001 of the upstream erasable assignments. The full assembly listing
is in `target/yaagc/listing.txt`.

## Connected sensor replays

[Flight](../src/simulation/flight.rs) generates the motion, engine dynamics,
accelerometer pulses, gimbal readings and radar measurements. Each profile
replays the inputs against a fresh instance of Luminary. The reference starts
with the same coast samples for DDUMCALC and a common navigation fix at the
end of the 26-second trim. From then on it keeps its own navigation state,
gravity, mass estimate, landing site, guidance frame, time, mode, captured
descent rate and throttle correction.

| Profile | Guidance passes | Jet cycles | Crew actions and events |
| --- | ---: | ---: | --- |
| `automatic` | 344 | 6,872 | P63 → P64 → P65, radar corrections enabled |
| `crew` | 375 | 6,824 | Acknowledge P64, select P66 below 70 m, steer and adjust rate |
| `manual` | 370 | 6,801 | Redesignate by one pitch and one roll click, spend two passes at 30% manual throttle in P67, then return to P66 |
| `recovery` | 374 | 6,823 | Fly the crew profile with five overloads during automatic guidance and two in P66 |

Every two seconds the recorder feeds pulses to the navigation routines.
MUNRVG computes inertial speed and altitude rate. The recorder runs POSUPDAT
and VELUPDAT when readings are available, then NOR29NOW refreshes the
displayed height. The fixture supplies antenna position, acquisition timing
and measurement availability. GUILDENSTERN sees the pilot switches on
emulated channels. RODCOMP also runs between navigation updates in P66.
The harness supplies the clock readings used by THROTTLE.

The live run saves each profile’s input and output as, for example,
`target/yaagc/crew.in` and `target/yaagc/crew.txt`. After the ignition line,
each output block contains the following records.

1. The 28 integer fields named by `FIELDS` in [instrumented.rs](instrumented.rs)
   cover time, the navigation solution, program, mode-specific guidance
   quantities, throttle pulses, FWEIGHT, display data, alarm history and
   the altitude and velocity warning flags.
   Comparisons require the same decoded integer counts. Inapplicable fields
   are zero. Six steering and window components follow. Where used, the
   normalized directions must agree to within 1e-12. The row ends with ten
   numeric DSPTAB words for the automatic landing display.
2. The next row gives ten more DSPTAB words for noun 68. Both displays come
   from running PINBALL on snapshots of the original registers. Each numeric
   word must match, including signs and blank digits. The comparison excludes
   dirty bits, the separate mode relay, lights and keyboard event processing.
3. Each subsequent 100 ms jet cycle has six signed values, FIREFCT and TJET
   for each of the P, U and V axes. The recorder uses its own mass high
   word for 1/ACCS and 1/ACCONT. It feeds the simulated attitude and rate
   errors to ROT-TOUV and TJETLAW. The test checks exact integer agreement
   and verifies that the sampled controller reproduces the simulated body
   orientation and rate at each complete interval.

The vehicle follows the Rust commands. Neither the physical model nor the
scripted pilot is an independent AGC implementation. The reference covers
the arithmetic and state updates between supplied inputs. The harness
replaces job dispatch, interrupts and device timing, and stops at simulated
surface contact. [flight.rs](flight.rs), [keyboard.rs](keyboard.rs) and
[console.rs](console.rs) exercise the vehicle and crew interface separately.

## Subsystem checks

Each pair of `*.in` and `*.txt` files in [yaagc](yaagc) supplies inputs
and expected integer results for `--systems`. Live tests first reproduce
the saved records, then generate 22,200 more cases with fixed inputs or
reproducible seeds.

| Test | Extra cases | Comparison |
| --- | ---: | --- |
| [controls](systems/controls.rs) | 2,000 | Consecutive THROTTLE and RODCOMP calls, rate clicks, tilt, timing, pulses and FWEIGHT |
| [navigation](systems/navigation.rs) | 2,000 | Accelerometer calibration, gravity, position, velocity, mass, rotation and display registers |
| [radar](systems/radar.rs) | 3,000 | 2,000 height and Doppler cases plus 1,000 sequences of 12 readings with valid data and outliers |
| [jets](systems/jets.rs) | 8,000 | 6,000 single-axis and 2,000 three-axis jet law cases, including all three deadbands |
| [DSKY](systems/dsky.rs) | 2,000 | PINBALL relay words for nouns 09, 60, 63, 64, 66, 67 and 68 |
| [executive](systems/executive.rs) | 3,200 | 1,000 job allocations, 1,000 timer lists, 1,200 restart scenarios |
| [aim](systems/aim.rs) | 2,000 | Redesignation clicks with varying positions and body orientations |

Separately, `--trig` checks CDUTRIGS and QUICTRIG over all 32,768 possible
coupling data unit words. The [offline subset](yaagc/trig.txt) contains
the readings at and immediately around each 45° boundary.

The [radar sequences](yaagc/tracking.in) start with a stationary hover
fix and run consecutive height and velocity checks without advancing the
inertial solution. Each reading checks the warning flags and the resulting
position or velocity. This isolates the counters for repeated failures and
the X-axis inhibit after a bad Z reading. POSUPDAT corrects position and
gravity. The displayed height stays at the initial value until NOR29NOW
finishes the navigation cycle.

### What the alarm checks cover

The reference requests work until it runs out of interpreter areas (1201)
or core sets (1202). It checks the FAILREG writes through BAILOUT at
WHIMPER. WAITLIST overflow (1203) has a separate check. To examine recovery,
the recorder supplies the protected restart phases at a job boundary, holds
the clock still and resumes at ENEMA. It runs STARTSB1, GOPROG3 and RESTARTS
up to ENDRSTRT. The tests inspect the restored REREADAC deadline, display
job, priority, resource use and protected work.

The restart sweep covers every centisecond of a two-second interval with
each of three states (timer alone, pending SERVICER or pending guidance)
and both resource failures. The connected recovery flight continues through
all seven restarts. In P66, restart clears RODFLAG and the old throttle
correction but retains VDGVERT. The intervening rate job may be dropped.
The workload and restart times are deliberately constructed test inputs.

## What the automatic guidance replay isolates

The [navigation inputs](yaagc/navigation.txt) were frozen from an earlier
version of the synthetic descent, immediately before each guidance call.
They were rounded to the nearest representable AGC input using the scales in
the recorder. Units are SI except for the sample clock. Both versions start
in P63 with a common 590 s estimate, the same site, rotation and guidance
axes. Rust reconstructs orthonormal frames from the supplied directions.

* The first line gives phase index (0 for P63), initial seconds to target,
  site position, lunar angular velocity and the X, Y, Z rows of CG.
* Each following line gives centiseconds since throttle-up, mass, position,
  velocity, gravity and body X and Y. Throttle-up is 26 s after ignition.
  Samples are 2 s apart through burn second 710. The first elapsed time is zero.
* Each original output row gives the same clock, active and scheduled
  program numbers, positive time to target, specific thrust, thrust vector,
  updated site and window vector. P65 leaves time and window unused.

In the independent run each program carries its own site, frame, clock
and phase across calls. The recorder enters at GUILDRET and stops at STEER?
on each pass. It suppresses interrupts and lets the mode-change routine
queue display jobs without running the executive. Neither controller's
new commands affect the frozen inputs. This tests automatic guidance from
P63 through P65. It excludes the dynamics, sensors, throttle execution,
autopilot and pilot intervention. It cannot establish how far apart two
simulated touchdowns would be or reproduce the Apollo 11 mission.

### Automatic guidance comparisons

The live test currently scores 37,729 powered passes. Each run uses the
same inputs in both controllers. Only the first run has saved outputs.

| Run | Passes | What it exercises |
| --- | ---: | --- |
| `independent` | 343 | Frozen P63–P65 descent |
| `rotation 1` through `rotation 8` | 2,744 | Rotated inertial axes, signed products, the guidance-frame cutoff |
| `variation 1` through `variation 100` | 34,300 | Clock rollovers, crossrange motion, changed mass and navigation data |
| `demo` | 342 | Current simulation, starting with the coast inputs to the ignition algorithm |

The rotations transform all inertial vectors together. Each numbered
variation uses a fixed seed in [replay.rs](replay.rs). It changes the
initial estimate and spin, varies mass by up to 35%, and perturbs individual
sample times by up to 4 centiseconds. Position, velocity and gravity are
also perturbed. These inputs exercise arithmetic and branching independently
of the dynamics. If one fails, `target/yaagc/variant.txt` retains its input.

The [demo](../src/simulation.rs) supplies the two implementations with
the same unpowered state at each requested epoch. The recorder checks each
new epoch and whether DDUMCALC requests another integration. After convergence
the test checks the ignition time, trim direction and orbital plane offset.
The AGC retains its own site, clock, guidance axes and target time for the
burn. Rust's commands drive the simulated vehicle. Both programs see the
resulting samples and enter P64 at 504 s and P65 at 662 s. Their P64
redesignation countdowns also agree. The difference from 650 s on the
frozen replay comes from the different navigation inputs.

The extra `shared_site` control gives the AGC Rust's previous LAND before
each step. This diagnostic can isolate accumulated rotation error. Its
343 passes are excluded from the total and the equivalence assertions.

### Reading replay.csv

`rust_mode` and `agc_mode` identify the programs issuing the command.
The `*_next` fields show the decisions for the following pass.
Site error is the distance between the stored LAND vectors in meters.
Acceleration is in m/s². Direction errors are Euclidean distances between
unit vectors. A blank field means a quantity is unavailable, such as time
to target in P65. `outside_limits` covers the original numerical limits for
passes with matching modes. `precision_match` adds stricter checks.

The recorder prints enough decimal places to recover the signed numerical
value of each double-precision register. The test converts each value back
to the closest 28-bit count before comparison. It requires exact equality
for all three LAND components, time to target when used, and requested
specific thrust. The public API normalizes steering and window vectors.
Their distances from the normalized, decoded reference vectors must be
below 1e-12. Active and scheduled modes must match on every pass.

The live recorder also reads the guidance X and Z rows, indicated range
(RANGEDSP), horizontal speed (VHORIZ), signed clock (TTFDISP) and the P64
countdown (TREDES) and window angle (LOOKANGL).
The test compares the orthonormal frame reconstructed from those rows
within 1e-12 and requires exact decoded display values. These additional
assertions run before writing the CSV row. Near the ground, RANGEDSP may
read zero while the simulated vehicle is still above the landing site.

The [site update](../src/landing.rs) follows
[TTFINCR](https://github.com/virtualagc/virtualagc/blob/64b069088ee842b1852b6530ef4ce2d6e7e21cd4/Luminary099/LUNAR_LANDING_GUIDANCE_EQUATIONS.agc#L297-L332).
The computer keeps /LAND/ separately, so each rotation restores the
original radius. Its final left shift leaves LAND components spaced
1/8 m apart. On the frozen descent the Z component typically advances by
9.125 or 9.25 m per two seconds. Using the continuous rotation each time
previously led to a 36.05 m maximum separation and a 12 s delay entering P65.

## Isolated routine checks

* The recorder sets the interpreter work area to VAC1, suppresses interrupts
  and places the landing site on the X axis at 1,737,400 m. The default
  setup has an identity guidance frame and zero lunar angular velocity.
  The TTFINCR case advances the site by two seconds with lunar rotation
  enabled and uses a guidance frame rotated about X.
* The single-pass P63 to P65 cases normally begin at RGVGCALC and stop at STEER?. The
  redesignation case starts at REDESIG with both increments set to one click.
  The tests normalize the recorded UNFC/2 and UNWC/2 vectors when comparing
  directions. The scalar /AFC/ is independent of the steering limit.
* The ignition case starts at ?GUIDSUB+1, after the navigation input is
  supplied. It checks three guidance passes, the correction written to
  TDEC1, the trim direction and a guidance-axis component. The time origin
  in the recorder is 1,000 s. The Rust test uses zero.
* P66 runs RODCOMP through ITRPNT2 with zero instrument bias, an upright
  vehicle and 1 s of accelerometer counts. The raw-count API must match the
  decoded altitude rate and acceleration exactly. A second test supplies
  estimated velocity and measured acceleration directly and allows 0.00015
  in each respective SI unit.
* The THROTTLE+3 cases end at THDUMP. The simulator clock advances from
  500 to 501 centiseconds, so the delay from the reading at 460 is 0.41 s.
  The prior command is more than 3 s old to isolate the hysteresis branches.

## Numerical scope

The port quantizes physical target values from the [prelaunch load](https://www.ibiblio.org/apollo/Documents/padload_11_lm.pdf).
The recorder loads the octal words directly. [The arithmetic](../src/fixed.rs)
reproduces the operations needed for automatic guidance. In particular,
DMP can discard a guard word before an addition, VXSC can round it, and
signed zero can change division in the pinned emulator. Matching the
reported quantities on these inputs does not prove that every register,
alarm, timing path or possible trajectory agrees.

The continuous [quadratic solver](../src/quadratic.rs) is tested separately.

The [shared regression limits](common/mod.rs) allow 0.01 s of time error
at or above 40 s remaining and 0.06 s below it. For P63 and P64 they allow
0.002 m/s² of specific thrust error, 0.0005 of unit thrust direction error
and 0.005 of unit window direction error. The two window weights are computed
in single precision. P65 allows 0.0001 m/s² and 0.0001 in direction.
The isolated throttle cases require exact whole pulses and allow 0.0005
pulse in the decimal rendering of the final correction. The subsystem tests
compare the integer correction directly. These tolerances come from the
individual test cases. They are useful for finding differences
and do not constitute general error bounds or flight acceptance criteria.
