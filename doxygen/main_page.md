# JUPITER

\htmlonly
<p class="eyebrow">Motor control library, C11, Cortex-M4F</p>

<p class="lede">Six step BLDC and field oriented PMSM control in plain C, written to drop into an existing
STM32 project. The algorithms are hardware agnostic, the HAL is the only part your board provides.</p>

<div class="cards">
  <a class="card" href="architecture.html">
    <div class="card-kicker">01</div>
    <div class="card-name">Architecture</div>
  </a>
  <a class="card" href="six_step.html">
    <div class="card-kicker">02</div>
    <div class="card-name">Six step BLDC</div>
  </a>
  <a class="card" href="md_math.html">
    <div class="card-kicker">03</div>
    <div class="card-name">Equations</div>
  </a>
</div>
\endhtmlonly

## What is in it

| Driver | Feedback | Header |
| --- | --- | --- |
| Six step, sensored | Hall sensors | bldc_6step_sensored.h |
| Six step, sensorless | Back EMF zero crossing | bldc_6step_sensorless.h |
| FOC, sensored | Encoder | foc_sensored.h |
| FOC observer | Back EMF plus PLL | backemf_pll_observer.h |

Shared building blocks live in `utils`, PID with anti windup, PLL, Clarke and Park transforms and SVPWM.

## Add it to a project

The library builds as one static target, `mc::core`. As a subdirectory only the library is built, tests and
the simulation stay with this repo.

```cmake
add_subdirectory(third_party/motor-control)
target_link_libraries(my_firmware PRIVATE mc::core)
```

Your firmware then implements the functions in hal.h for its timers and ADCs, and calls `motor_run()` from
the control interrupt. See @ref architecture for the call order.

## Units

| Quantity | Unit |
| --- | --- |
| Voltage, current | V, A |
| Control math time step | s |
| `hal_get_micros()` | µs |
| `state.velocity` | mechanical rad/s |
| Angles | rad |
| PWM duty | 0.0 to 1.0 |

Float only, the target needs a single precision FPU. The build uses `-Wdouble-promotion` so accidental
double math, which the M4 runs in software, fails review.
