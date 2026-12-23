# Technical details

For using the guide, see the [README](../README.md).

## How the angle is worked out
Two-side mode uses the plane halfway between the two measured blade faces. This accounts for
changes in lift direction near the tip. It assumes planar faces and a level stone. The sensor
cannot detect edge contact or a change in the grind along the blade. The display and pitch
use separate smoothing times (65 ms and 35 ms). They can differ briefly during a correction.

## Serial output
Serial at 115200: `i` prints status, `l` starts or stops a CSV log.

## Command line

    pio run
    pio run -t upload

## Test the math on the PC
    g++ -std=c++11 -O2 -o sim test/sim.cpp
    ./sim
Add `checks`, `1`, `2` or `3` to run one part. The simulator drives the same calibration, zeroing, flip
and live code as the stick, for 40 knives in each of three cases: a typical sensor, a sloped stone, and a
harsh case (gyro offset up to 3 dps, drift, hand tremor, strap flex and one-sided vibration).
Typical error while sharpening is 0.20 degrees, or 0.27 in the harsh case (95 % under 0.37). The number on
the screen lags a little, so it is about 0.4 to 0.5 from the true angle at any instant.

## Files
- `lib/angle/angle.h`: all the math and the zeroing, flip and calibration logic, no Arduino code
- `src/imu.h`: BMI270 at 200 Hz through its buffer
- `src/tone.h`, `src/main.cpp`: sound, screens and buttons
