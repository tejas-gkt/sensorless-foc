# Design notes

## One step

`foc_step()` runs once per PWM period, 20,000 times a second:

    currents -> faults -> observer -> state machine -> current control -> duty cycles
                                         every 20th step: speed control

It has no hardware access and uses single precision only. Sine and arc tangent are
polynomials with errors below 5e-7 and 5e-6 rad.

## The delay of one period

Currents sampled at the start of a period lead to duty cycles that act during the
next one. The observer must integrate the voltage that was really there, so voltages
wait in a short queue: `v_next`, `v_wait`, `v_now`. Confusing them by one period makes
the tests fail.

The rotor also turns on during that delay. `control_current()` therefore aims the voltage
at where the rotor will be in the middle of the period in which it acts. The tests do not
notice if this is left out: at the speeds of the three motors, the integrators make up
for it. It is kept because the error grows with speed.

## Finding the angle

The stator flux is the integral of `v - R i`. Without its part from the current, `Lq i`,
it is a vector that points along the magnet. A plain integral drifts, but the length of
that vector is known, and a cubic term pulls it back to that length. This observer comes
from Lee, Hong, Nam, Ortega, Praly and Astolfi, *Sensorless Control of Surface-Mount
Permanent-Magnet Synchronous Motors Based on a Nonlinear Observer*, IEEE Transactions on
Power Electronics, 2010.

It was made for motors with `Ld = Lq`. With buried magnets the length changes with the
current: it is `flux + (Ld - Lq) id`, known as the active flux. Using that keeps the
observer valid for both kinds. Without it, starts of the third motor fail.

A phase-locked loop turns the vector into a smooth angle and a speed.

## Resistance

At low speed, nearly all voltage is lost in the winding, so a wrong resistance ruins the
angle. Copper gains 31 % over 80 K. Two measures deal with that:

- **At each start.** While the rotor is held in place by a steady current, voltage over
  current is the resistance.
- **While running.** What goes into the motor, less `speed * flux * iq`, is heat. An
  angle error hardly disturbs this, since it enters through its cosine. The value is only
  followed at a steady speed between 3 % and 35 % of the maximum. While the speed
  changes, its estimate lags, and the difference would be taken for resistance. Near
  full speed a small error in the flux would outweigh the heat.

That is why a winding that heats up during a run at high speed shows an error of 2 to 3
degrees in the tests: the resistance stays at its old value there. It costs 0.1 % of
the torque.

## Starting

1. **Catch.** Is the rotor already turning? The induced voltage is worked out from the
   voltage applied and the change of current. If it is a vector that rotates and whose
   length fits its speed, angle and speed are known within a millisecond or two. This has
   to be quick: the current control cannot follow the voltage of a fast rotor yet, brakes
   it, and pumps up the supply. A slow rotor is left to the observer for 80 ms.
2. **Align.** Current first in one direction, then in one 90 degrees away, since a rotor
   exactly opposite to the first would feel no torque.
3. **Ramp.** The current vector turns faster and faster, and the rotor follows like a
   compass needle.
4. **Run.** Once the observer agrees with the ramp for 50 ms, its angle is used. Current
   and voltage are converted to the new frame, so that nothing jumps.

A rotor held by a magnetic field is a pendulum with almost no friction. Its swinging
induces a voltage, and `damping_current()` answers with a current that brakes it. The
voltage across the inductance must be left out of that. An earlier version did not, and
the current jumped back and forth at its limit without the rotor moving. The start tests
passed all the same. It showed only when the resistance measurement gave values that
were 27 % and 64 % too high.

## Dead time

Both transistors of a half bridge are off for a moment at each switching, and the motor
loses a voltage whose sign follows the current. `foc_modulate()` adds it back, with a
gradual change around zero current, where the sign is uncertain. This is why the angle
error grows at low speed and low load, where it does little harm.

## Braking

A braking motor returns energy to the supply. A diode or a laboratory supply cannot take
it back, so the capacitor voltage rises within milliseconds. From `vbus_regen` on, the
allowed braking current shrinks. It reaches zero halfway to `vbus_max`. The limit is
applied in every step, since the speed control is too slow for small capacitors.

## What the simulation contains

A two-axis motor model with different inductances, cogging, friction and a sixth
harmonic in the magnet flux. A power stage with dead time and transistor resistance.
A supply that cannot take energy back. Current sensors with offset, 1 % gain error that
differs between phases, noise, 12-bit steps and a limited range. It runs in double
precision with ten steps per PWM period, and it averages the switching over the period.

It leaves out saturation, iron losses, switching ripple in the current and heating as a
consequence of the losses.

## Timing on the STM32F411

TIM1 counts up and down, and new duty cycles should be taken over only at the peak. The
timer can skip every second turning point, but which one it skips depends on how it was
started, and the descriptions of that contradict each other. `setup_pwm()` therefore looks at the
counting direction after an update and shifts by one if needed. This part cannot be
checked without a board.
