<img src="assets/icon.svg" width="64" height="64" alt="">

# Apollo 11 in Rust

Fly a simulated lunar module with a hand-written Rust port of **Luminary 099**.
The landing programs P63–P67 run alongside inertial navigation, landing radar,
engine and attitude control, a display and keyboard (DSKY), and the executive
jobs that keep the descent running through an overload.

The port uses the Apollo Guidance Computer’s fixed-point arithmetic internally.
The public library uses SI units. A [test harness](tests/README.md) runs the
original assembly in Virtual AGC and compares the results with Rust.

## Run a descent

Use Rust 1.88 or newer. The library, simulator and offline tests have no external
dependencies.

```sh
cargo run -- --flight    # Automatic descent with instruments and radar updates
cargo run -- --pilot     # A scripted pilot takes over below 70 m in P64
cargo run -- --alarms    # Five intentional 1201/1202 overloads during descent
cargo run -- --dsky      # Fly from the terminal
cargo run                # Original guidance example with ideal navigation
```

All runs plan ignition and apply 26 seconds of trim thrust. The instrumented
runs then feed measured acceleration, gimbal angles and radar readings to
the computer. The commands change the simulated vehicle, which changes the
next readings. The simulator stops at the first intersection with the
surface. It reports speed relative to the rotating Moon and distance from
the current aim point, including any changes made by the pilot.

## Try the DSKY

Run `cargo run -- --dsky`. The clock pauses between commands. Enter these
lines one at a time to enable radar corrections, move the landing point,
trigger an overload, read its alarm code and take over the approach.

```text
V57E
until P64
PRO
aim 1 0
alarm 1202
V05N09E
RSET
KEY REL
until 70m
rate +1
tilt -8 0
step
pilot
quit
```

The first register should show `01202` after `V05N09E`. The restart discards
background work and restores protected descent jobs. `RSET` clears the alarm
history and lights. `KEY REL` returns the display to guidance. The last
`pilot` command lets the example pilot finish the landing.

| Command | Effect |
| --- | --- |
| Empty line, `step`, `run 10` | Fly one pass or a specified number of passes. Most passes take 2 s. P66 adds a rate pass halfway through. |
| `until P64`, `until P65`, `until 70m` | Stop at an automatic program or an indicated height. |
| `PRO`, then `aim 1 0` | Acknowledge the flashing P64 request, then apply signed pitch and roll clicks while the countdown is active. |
| `rate +1`, `rate -1` | Select P66 and change the captured vertical speed by 1 ft/s per click. Positive clicks slow a descent. |
| `tilt -8 0` | Set downrange and crossrange tilt in degrees in P66 or P67. |
| `throttle 30`, `auto` | Select P67 with 30% thrust, then return to P66 and capture a fresh rate. |
| `land`, `pilot` | Continue with current controls or let the example pilot fly. The pilot switches manual throttle back to automatic. |
| `alarm 1201`, `alarm 1202`, `alarm 1203` | Exhaust interpreter work areas, core sets or timer slots, respectively. |
| `restart`, `new`, `help`, `quit` | Simulate a hardware restart, start over, list commands or exit. |

`V06N63E` holds a decimal reading. `V16N63E` monitors it as time advances.
Use `KEY REL` to resume a suspended monitor, then again to return to the
automatic display. `V05N09E` and `V15N09E` do the same for octal alarm codes.
`V35E` tests the lamps for five simulated seconds. `V57E` permits radar
corrections and `V58E` inhibits them while readings continue. Corrections
start inhibited in the interactive console.

| Noun | Register 1 | Register 2 | Register 3 |
| --- | --- | --- | --- |
| 09 | First alarm | Second alarm | Most recent subsequent alarm |
| 60 | Horizontal speed | Climb rate | Altitude |
| 63 | Inertial speed | Climb rate | Altitude |
| 64 | Redesignation seconds and landing point designator angle in degrees | Climb rate | Altitude |
| 66 | Radar slant range in feet | Antenna position | |
| 67 | Radar X velocity | Radar Y velocity | Radar Z velocity |
| 68 | Site range in tenths of a nautical mile | Signed minutes and seconds | Radar height residual in feet |

Nouns 60, 63 and 64 use tenths of ft/s and feet. Noun 67 uses ft/s and
shows the most recent single reading on each axis, taken at different times.
On noun 68 the approach clock runs through zero in P65. Range and clock
retain their last automatic values when the pilot takes over. Indicated
range or horizontal speed can fall to zero at the limit of AGC precision.

## Follow a guidance pass

| Rust code | What it does | Luminary routines |
| --- | --- | --- |
| [Ignition](src/ignition.rs) | Solve for ignition time and trim direction | IGNALG, ?GUIDSUB, DDUMCALC |
| [Instruments](src/instruments.rs) and [navigation](src/navigation.rs) | Convert gimbal angles and accelerometer pulses, integrate motion, update gravity and mass | CDUTRIGS, QUICTRIG, FLESHPOT, MUNRVG, MUNGRAV |
| [Landing radar](src/radar.rs) | Transform measurements, check residuals and correct position and velocity | R12, SETPOS, VELUPDAT |
| [Automatic guidance](src/landing.rs) | Rotate the site, solve for time, steer through braking (P63), approach (P64) and vertical descent (P65) | TTFINCR, RGVGCALC, ROOTPSRS, QUADGUID, P65VERT |
| [Program changes](src/guidance.rs) and [rate control](src/rate.rs) | Redesignate the site, capture descent rate in P66, hand over the throttle in P67 | REDESIG, GUILDENSTERN, RODCOMP, P67VERT |
| [Throttle](src/throttle.rs) | Convert acceleration demand to whole pulses and retain the averaging correction | THROTTLE, MASSMULT, FWCOMP |
| [Digital autopilot](src/autopilot.rs) | Compute firing times for balanced jet couples along the P, U and V axes | 1/ACCONT, ROT-TOUV, TJETLAW |
| [DSKY](src/dsky.rs) | Handle crew input and encode landing displays | PINBALL, DSPTAB |
| [Executive](src/executive.rs) | Allocate jobs, schedule timers and restore protected work | FINDVAC, NOVAC, WAITLIST, BAILOUT, RESTARTS |

## Use the library

[Flight](src/simulation/flight.rs) connects these pieces. The example pilot
uses the navigation estimate to brake horizontal drift and adjust descent
rate. You can inspect the computer’s estimate with `flight.navigation()`,
physical motion with `flight.actual()` and the last input and throttle
pulses with `flight.record()`.

```rust
use apollo11::simulation::{Flight, pilot_step};

let mut flight = Flight::new().unwrap();
flight.enable_radar(true);
for _ in 0..500 {
    if flight.contact().is_some() {
        break;
    }
    pilot_step(&mut flight).unwrap();
}
assert!(flight.contact().unwrap().speed() < 1.0);
```

For just the guidance loop, supply your own navigation data.
Pass a Moon-centered state in inertial, stable-member axes. Use meters,
seconds, kilograms, newtons and radians. The local guidance axes point up
at the landing site (X), crossrange (Y) and downrange (Z). The example below
starts on approach with the two frames aligned and lunar rotation turned off
to isolate one guidance pass.

```rust
use apollo11::{Frame, Guidance, Phase, Pilot, Sample, State, Vec3};

let site = Vec3::X * 1_737_400.0;
let state = State {
    position: site + Vec3::new(2_000.0, 0.0, -7_000.0),
    velocity: Vec3::new(-35.0, 0.0, 155.0),
};
let mut guidance = Guidance::new(Phase::Approach, 150.0, site, Vec3::ZERO, Frame::IDENTITY).unwrap();
let sample = Sample {
    state,
    gravity: state.gravity().unwrap(),
    mass: 8_000.0,
    body: Frame::IDENTITY,
    thrust_acceleration: 3.0,
};
let pass = guidance.step(0.0, sample, Pilot::Proceed).unwrap();
assert_eq!(pass.redesignation_seconds, 99);
assert!((pass.time_to_go.unwrap() - 154.12).abs() < 0.01);
```

Keep the same `Guidance` instance for successive passes. Supply an updated
sample and elapsed time, normally 2 s or 1 s in P66. A failed step leaves the
instance unchanged. `Pass::program` identifies the command just produced.
`Guidance::program()` tells you what is scheduled next.

* `Pilot::Proceed` enables subsequent P64 pitch and roll clicks until the
  countdown expires. Use `Pilot::Redesignate` for the net clicks in one pass.
* `Pilot::AttitudeHold { clicks: 1 }` selects P66, captures the current
  climb rate and raises it by 0.3048 m/s. Each further click adjusts the
  stored rate. The pilot supplies attitude.
* `Pilot::ManualThrottle` selects P67. Returning the throttle to automatic
  selects P66 and captures a fresh rate.
* When driving the instruments directly, call `Navigation::advance`, process
  any `LandingRadar::range` and `LandingRadar::velocity` measurements, then
  call `Navigation::finish_cycle` to refresh the displayed height.
* Use `Throttle::update` with a measured force and a guidance command. For
  P66 with raw accelerometer counts, use `Guidance::step_p66` followed by
  `Throttle::update_p66`. This preserves the intermediate instrument and
  throttle values across the two calculations.

## How the arithmetic works

The [fixed-point operations](src/fixed.rs) keep two signed 14-bit fractions
and, when needed, a third word. Where the code rounds or drops that word
affects the landing-site position, timing, steering and engine pulses.

`Guidance` returns positive seconds to the mathematical target. Internally
Luminary’s `TTF/8` is negative. The high word alone determines when P63 and
P64 schedule the next phase, at thresholds of 62 s and 12 s. The transition
to P64 adds 110 s to the estimate. Elapsed time rounds to centiseconds.
Inputs must fit the AGC scales, including a starting estimate below 1,310.72 s.
[`Target::solve`](src/quadratic.rs) provides a separate continuous solution.

## Verify against Luminary 099

```sh
cargo test --offline --locked
sh tests/verify.sh
```

The first command includes a frozen 343-pass descent, individual routine
checks and scripted flights. The second builds the pinned assembler and
emulator, compares the assembled image byte for byte with AP11ROPE and
regenerates the saved outputs. It needs a network connection on first use.

The live tests also replay four complete synthetic sensor histories through
Luminary, compare display words and jet firing times, and exercise overload
recovery. See the [verification guide](tests/README.md) for the checks, reports
and limits on what these comparisons establish.

## Scope

This is an educational simulation of the lunar module’s powered descent.
The orbit, pilot actions and overload times are synthetic. The model assumes
a spherical Moon, point-mass gravity, ideal pulse generators, simplified
radar tracking and a delayed, rate-limited engine. It integrates vehicle
motion at 100 Hz and updates the jet controller at 10 Hz. The original
`cargo run` example uses perfect navigation and instantaneous steering.

The port covers the powered, undocked jet law with healthy balanced couples,
the landing subset of the keyboard and displays, and job-level restarts.
It omits instruction timing, engine gimbal trim, full hardware and interrupt
behavior, contact switch and shutdown logic, and the command module. It
does not reconstruct the flown trajectory. This software is unsuitable for
flight.

## Source material

The source is the public-domain [Luminary 099 transcription](https://github.com/virtualagc/virtualagc/tree/64b069088ee842b1852b6530ef4ce2d6e7e21cd4/Luminary099)
from Virtual AGC and the MIT Museum scans, especially
[The Lunar Landing](https://github.com/virtualagc/virtualagc/blob/64b069088ee842b1852b6530ef4ce2d6e7e21cd4/Luminary099/THE_LUNAR_LANDING.agc),
[Throttle Control Routines](https://github.com/virtualagc/virtualagc/blob/64b069088ee842b1852b6530ef4ce2d6e7e21cd4/Luminary099/THROTTLE_CONTROL_ROUTINES.agc)
and [Lunar Landing Guidance Equations](https://github.com/virtualagc/virtualagc/blob/64b069088ee842b1852b6530ef4ce2d6e7e21cd4/Luminary099/LUNAR_LANDING_GUIDANCE_EQUATIONS.agc)
on listing pages 785–828. Target states, phase timing and control parameters
come from the [Apollo 11 prelaunch erasable load](https://www.ibiblio.org/apollo/Documents/padload_11_lm.pdf),
pages 4–10 and 14–15.
