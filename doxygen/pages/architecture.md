# Architecture {#architecture}

Every motor is a `Motor_t`. It holds the configuration, the measured state, the setpoint and a
`MotorDriver_t`, a table of function pointers filled in by one of the drivers. The application never calls a
driver directly, it calls `motor_run()` once per control period and the setters when it wants something new.

\htmlinclude pipeline.html

## One control period

`motor_run()` calls three driver functions, always in this order.

| Stage | Six step | FOC |
| --- | --- | --- |
| Update state | read phase currents and voltages, check limits, run the outer loop | read currents and encoder, Clarke and Park, run the cascade |
| Commutate | pick the next step from halls or a zero crossing | nothing, the angle comes from the encoder or observer |
| Update PWM | write one duty to the two driven phases | inverse Park, SVPWM, write three duties |

Any stage can return an error and `motor_run()` stops at the first one. Faults such as overcurrent, a bad
hall code or a stall also put the driver in `MOTOR_MODE_ERROR`, where it stays until it is initialized again.

## Control modes

The setters pick what the outer loop controls, and switching mode resets the PID integrators so no stale
integral carries over.

| Setter | Loop |
| --- | --- |
| `set_voltage` | open loop, duty is V / Vbus |
| `set_current`, `set_torque` | current PI, torque divided by the torque constant |
| `set_velocity` | velocity PI into the current loop |
| `set_position` | position PID into velocity into current |

## The HAL

Drivers only talk to hardware through hal.h, a flat set of functions your firmware implements. Two
implementations ship with this repo, `hal_sim.c` for the simulation and `hal_mock.c` for the unit tests.

\note Phase 3 replaces the global HAL with a per motor port struct and splits the fast current loop from the slower
speed loop, so this figure will change.
