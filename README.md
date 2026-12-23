# Sensorless motor control (FOC), with a simulated motor to test it on

Field-oriented control for brushless and permanent-magnet motors without a position
sensor. The controller works out the rotor angle from the motor's voltages and
currents alone. It comes with a simulated motor, power stage and current
measurement, so that everything can be tried and tested without any hardware.

![A simulated run](docs/run.png)

```c
foc_init(&drive, &motor, &config);
foc_set_speed(&drive, 900.0f);          /* electrical rad/s, the sign is the direction */

void adc_interrupt(void)                /* once per PWM period */
{
    foc_step(&drive, &currents, &out);  /* three currents in, three duty cycles out */
}
```

| Property | How |
|---|---|
| Rotor angle without sensor | flux observer that also handles motors with buried magnets |
| Starts from standstill | aligns the rotor, turns it up to 12 % speed, then switches to the observer |
| Restarts a turning motor | finds speed and angle from the voltage the motor induces |
| Measures the motor itself | resistance, both inductances and magnet flux in about 3 seconds |
| Follows the temperature | winding resistance is measured at each start and tracked while running |
| More speed, less current | field weakening, and reluctance torque where the motor offers it |
| Protection | current, supply voltage, blocked rotor, failed start, dead current sensor, energy from braking |
| Small | 9 KB of code, 316 bytes of RAM, about 850 instructions per step |

## Status

| Part | State |
|---|---|
| Controller and self-measurement | tested on a PC against three simulated motors, address and undefined-behaviour sanitizers |
| The same code on a Cortex-M4F | runs in the QEMU emulator, results match the PC |
| Firmware for NUCLEO-F411RE with X-NUCLEO-IHM07M1 | compiles. **Not yet run on a board or with a real motor** |

All numbers below come from simulation. The three motors have typical values for
their kind and are not models of particular products.

## Test results

**Starting.** 200 starts per motor, from a random rotor position, with friction and with
wrong motor data (resistance ±30 %, inductance ±20 %, flux ±10 %, inertia ±40 %). All
600 reached their speed at the first try, typically in 0.7 seconds.

**Accuracy.** Mean error of the estimated rotor angle at 50 % torque, in degrees:

| Motor | Motor data | 8 % speed | 10 % | 25 % | 50 % | 100 % |
|---|---|---|---|---|---|---|
| Industrial, 24 V | exact | 0.1 | 0.1 | 0.0 | 0.1 | 0.0 |
| | winding heats up by 80 K while running | 0.3 | 0.3 | 0.0 | 2.4 | 2.8 |
| | resistance and inductance 15 % too high | -2.0 | -2.0 | -2.1 | -2.0 | -1.8 |
| Small drone, 12 V | exact | 0.5 | 0.4 | 0.2 | 0.1 | -0.1 |
| | winding heats up by 80 K while running | 0.5 | 0.4 | 0.2 | 0.7 | 0.5 |
| | resistance and inductance 15 % too high | -0.7 | -0.8 | -1.0 | -1.0 | -1.3 |
| Buried magnets, 36 V | exact | -0.3 | -0.2 | -0.3 | -0.1 | -0.2 |
| | winding heats up by 80 K while running | 0.0 | -0.1 | -0.3 | 2.4 | 1.5 |
| | resistance and inductance 15 % too high | **lost** | -4.1 | -4.0 | -4.1 | -3.3 |

**Dynamics and trouble.**

| | Industrial | Small drone | Buried magnets |
|---|---|---|---|
| Speed dip when 50 % torque is applied at half speed | 28 % | 35 % | 22 % |
| Back within 2 % after | 102 ms | 106 ms | 96 ms |
| Top speed with field weakening, against without | 2400 / 1663 rad/s | 6781 / 5422 rad/s | 2880 / 2078 rad/s |
| Blocked rotor noticed after | 57 ms | 57 ms | 57 ms |
| Supply voltage when braking 5 times the inertia | 30.7 V | 15.5 V | 45.9 V |
| The same without the brake limit | 78.1 V | 63.0 V | 129.5 V |
| Self-measurement, largest error of any value | 1.0 % | 1.5 % | 0.9 % |

**Time per step.** 1011 instructions at most on a Cortex-M4F. At 100 MHz and 20 kHz,
5000 clock cycles are available. The emulator counts instructions, not clock cycles, so
the real share has to be measured on a board. The firmware prints it.

**Do the tests notice mistakes?** Fourteen parts of the controller were taken out or
broken, one at a time. The tests failed for thirteen. The one they miss is described in
[docs/DESIGN.md](docs/DESIGN.md).

## Try it without hardware

On Ubuntu or Debian:

```sh
sudo apt install build-essential qemu-system-arm gcc-arm-none-eabi libnewlib-arm-none-eabi
make -j4 test      # about 10 s
make -j4 qemu      # about 30 s
pip install -r tools/requirements.txt && make plot
```

`build/campaign trace 1` prints a run of motor 1 as CSV.

## On a board

**Read this first.** The firmware has never driven a real motor. Use a laboratory supply
with its current limit set to about 1 A, take off the propeller, fix the motor to the
table, and be ready to switch off.

You need a NUCLEO-F411RE, an X-NUCLEO-IHM07M1 motor board on top of it, a small
three-phase motor, and a supply of 8 V or more.

1. Set the jumpers J5 and J6 of the motor board to three shunts. They come set to one.
2. Put your motor's pole pairs and limits into
   [port/stm32f411/motor.h](port/stm32f411/motor.h). The board can take 2.8 A at most.
3. `make stm32`, then `st-flash write build/foc-stm32.bin 0x08000000`.
4. Open the board's USB serial port at 115200 baud.
5. With the potentiometer at zero, press the blue button. The motor is measured and
   turns while that happens. Copy the printed values to `motor.h`.
6. Turn the potentiometer up. The blue button also clears a fault.

What to check with a scope before trusting it: that the currents are sampled while all
three low-side transistors are on, and that the current signs are right. If they are
wrong, the self-measurement fails or gives nonsense.

## Limits

- Slowest speed about 8 % of the rated speed, 10 % if the motor data is only roughly
  known. No full torque at standstill. That needs a sensor, or signal injection.
- During the start, 60 % of the maximum current turns the rotor. A load above that
  blocks it, and after three tries the drive reports a fault.
- The rotor may turn backwards by part of a turn while it aligns.
- The motor stops being controlled below the slowest speed and coasts from there.
- A supply that cannot take energy back limits how hard the drive may brake.
- Three current sensors are expected. One or two would need changes.
- The simulated motor has no iron losses and no magnetic saturation. Real motors do,
  and their inductance falls at high current.

## Layout

```
core/foc.c     controller: modulation, observer, current and speed control, states
core/ident.c   measures the motor
sim/plant.c    simulated motor, power stage, supply and current measurement
sim/campaign.c the test runs behind the tables above
tests/         unit tests, comparison of PC and emulator
port/          emulator and STM32F411
tools/plot.py  draws the picture
docs/          design notes
```

MIT licensed.
