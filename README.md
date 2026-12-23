# Knife angle guide (M5StickS3)

Estimates the sharpening angle while you move the knife, and hums a steady note when you are on target.
Front button = **A**, side button = **B**. Hold A to go back to the menu.

> **Not tested on a real knife yet.** The firmware builds and the math passes its simulator, but the accuracy figures
> below are simulated. Check it with the built-in accuracy test before you trust it. You are holding a sharp knife:
> watch the blade, not the screen.

## Mount
Strap the stick to the **handle**, close to the blade, with two tight rubber bands or a hook-and-loop strap.
Any direction works. Do not put it on the side of the blade: it hits the stone when you sharpen that side.
It must not shift. Wrap it in cling film for water stones, and keep the edge away from you when you fit it.

## First time
1. **Calibrate**: rest the stick on each of its six sides and wait for the beep. Lean it on something if it
   will not stand. Exactly square is not needed, but it must be still.
   Then lean it at about 45 degrees, for example against a book, so that it rests between two sides.
   Do this in different directions until all six boxes are green (at least three leans).
   The light blue outline shows which sides a pose counts for. This finds a side that was read wrong.
   If the error is over 4 mg (1 mg = 0.001 g) the old calibration stays. Press A to calibrate again,
   or hold B to use the new one anyway.
2. **Level the stone**: lay the stick on the stone and press A, turn it half a turn and press A. Shim the
   stone until the number is under 0.2.

## Sharpen
1. Lay one side of the blade flat on the stone, handle past the edge of the stone. Hold still, press A.
2. Turn the knife over, lay it flat, press A. This also measures the blade's taper.
   Hold B to skip this for a convex, hollow or single-bevel knife. Angles are then from the flat side, and
   you must zero again after each flip.
3. Sharpen. The number is the angle on this side, measured from the middle of the blade.
   Green and steady pitch = within 1 degree, yellow = within 2, red = more. Past 1 degree the pitch slides
   up when the spine is too high and down when it is too low.
4. At the bottom: passes, average angle and spread for each side. "Total edge" is both sides together.
5. Lay the blade flat at any time. It should read near 0. Hold still for at least 3 s.
   If the reading stays above 0.5 degrees, check the strap and the surface, then zero again.

While sharpening: A = sound on/off, B = target +1 (40 wraps to 5), hold B = zero again. Off after 10 minutes without movement.

Two-side mode uses the plane halfway between the two measured blade faces. This accounts for
changes in lift direction near the tip. It assumes planar faces and a level stone. The sensor
cannot detect edge contact or a change in the grind along the blade. The display and pitch
use separate smoothing times (65 ms and 35 ms). They can differ briefly during a correction.

## Accuracy test
Menu > Accuracy test, with the stick on a flat ruler or board. Press A to zero, then prop one end on a block.
The screen shows the angle and how far a 200 mm length should rise, to compare with the real block height.

## Build and flash
You need [PlatformIO](https://platformio.org/install/cli).

    pio run
    pio run -t upload
If the upload does not find the stick, hold its power button until the internal green light flashes, then retry.
Serial at 115200: `i` prints status, `l` starts or stops a CSV log.

## Test the math on the PC
    g++ -std=c++11 -O2 -o sim test/sim.cpp
    ./sim
Add `checks`, `1`, `2` or `3` to run one part. The simulator drives the same calibration, zeroing, flip
and live code as the stick, for 40 knives in each of three cases: a typical sensor, a sloped stone, and a
harsh case (gyro offset up to 3 dps, drift, hand tremor, strap flex and one-sided vibration).
Typical error while sharpening is 0.20 degrees, or 0.27 in the harsh case (95 % under 0.37). The number on
the screen lags a little, so it is about 0.4 to 0.5 from the true angle at any instant.
These are simulated figures. The real stick, a slipping strap and the sound have not been measured.

## Files
- `lib/angle/angle.h`: all the math and the zeroing, flip and calibration logic, no Arduino code
- `src/imu.h`: BMI270 at 200 Hz through its buffer
- `src/tone.h`, `src/main.cpp`: sound, screens and buttons

## Undo
Flashing replaces the factory demo. M5Burner can put the factory StickS3 firmware back.

## License
MIT, see [LICENSE](LICENSE).
