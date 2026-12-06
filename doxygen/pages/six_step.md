# Six step BLDC {#six_step}

Six step, or trapezoidal, control drives two phases at a time and leaves the third floating. One phase is
switched high with the PWM duty, one is held low. Every 60 electrical degrees the pair changes, so an
electrical revolution takes six steps.

\htmlinclude six_step.html

The table lives in `bldc_6step_commutation_table`. Reading figure 2 column by column, step 0 drives A high and
B low while C floats, step 1 moves the low side to C, and so on. Each phase spends 120° driven high, 120° driven
low and two 60° stretches floating, and while it floats its terminal shows the back EMF ramping between the
rails.

## Sensored, halls pick the step

Three hall sensors 120° apart give a 3 bit code that changes once per step. The driver maps it straight to
the forward step, and `000` or `111` mean a broken sensor.

Reverse is not the previous step. The step before is only 60° behind and still pushes the rotor forward. Reverse
torque needs the opposite vector, three steps on.

\f[
  \text{step}_{\text{rev}} = (\text{step}_{\text{fwd}} + 3) \bmod 6
\f]

Speed comes from the time between hall edges, 60 electrical degrees each.

\f[
  \omega_m = \frac{\pi / 3}{T_{\text{step}} \, p}
\f]

with \f$p\f$ pole pairs and \f$T_{\text{step}}\f$ in seconds.

## Sensorless, back EMF zero crossing

Without halls the floating phase is the sensor. Its back EMF crosses zero halfway through the step, 30° before
the ideal commutation point.

\htmlinclude zero_crossing.html

### Compare against the virtual neutral

The motor star point is not brought out, so the floating terminal is compared against the average of the two
driven terminals. With the three back EMFs summing to zero this difference is a scaled copy of the floating
phase back EMF.

\f[
  V_{\text{float}} - \frac{V_{\text{high}} + V_{\text{low}}}{2} = \frac{3}{2} \, e_{\text{float}}
\f]

Comparing against 0 V instead never crosses, the floating terminal sits around \f$V_{\text{bus}}/2\f$.

### Blank, detect, wait

1. **Blank.** When a phase stops conducting its current freewheels through a diode and clamps the terminal to a
   rail. That spike looks like a crossing, so crossings in the first quarter of the step are ignored.
2. **Detect.** Only the expected edge counts. Going forward even steps see a falling back EMF and odd steps a
   rising one, reverse flips both.
3. **Wait.** The time since the last crossing is the step period \f$T\f$. The driver schedules the next
   commutation \f$T/2\f$ after the crossing, which is the 30° delay.

No crossing within 50 ms means the rotor lost sync and the driver returns `MOTOR_STALL_ERROR`.

### Startup

Back EMF is too small to detect at standstill. The driver aligns the rotor on step 0, then forces steps open
loop with a shrinking period until the motor is fast enough, then hands over to zero crossing detection.

## Current feedback

Current enters through the high phase and leaves through the low phase, so the conducting current is

\f[
  i = \frac{i_{\text{high}} - i_{\text{low}}}{2}
\f]

Averaging the two, or reading the floating phase, gives roughly zero.
