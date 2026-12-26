# Battery electric vehicle: drive control model in MATLAB

A forward-facing model of a battery electric vehicle. A driver controller follows a speed reference through
a PMSM drive, a single-speed gear, vehicle dynamics and a battery.

    speed reference -> speed PI + feedforward -> torque filter -> current references
    -> current PI -> inverter lag -> PMSM -> gear and wheel -> vehicle -> speed feedback
    (the battery sets the DC voltage limit)

## Features
- PI speed control with road-load feedforward and anti-windup
- dq current control with decoupling and d-axis voltage priority
- Field weakening within the voltage and 500 A current limits
- Regenerative braking blended with friction braking
- Thevenin (1 RC) battery model with SOC
- NEDC energy consumption and disturbance tests

## Files
| File | Purpose |
|---|---|
| `Paramaters.m` | Vehicle, motor, inverter and battery parameters |
| `ev_main.m` | Full-pedal step response (no speed control or field weakening) |
| `ev_nedc.m` | Full controller on the NEDC cycle |
| `ev_tests.m` | Gradient, headwind and hard-stop tests |

Run any `ev_*.m` script from this folder. `ev_nedc.m` and `ev_tests.m` override the gear efficiency (0.95)
and inverter efficiency (0.97) from the parameter file and add an 857 W auxiliary load.

## NEDC results
| Quantity | Value |
|---|---|
| Distance | 10.89 km |
| Max speed error | 0.36 km/h |
| Max current | 171 A |
| Energy from battery cells | 1388 Wh |
| Regenerated (motor side) | 384 Wh |
| Consumption | 127.5 Wh/km |
| SOC | 80 % to 77.72 % |

## Disturbance tests
The controller is not told about the gradient or wind.

| Test | Max speed error (km/h) | Max current (A) | Peak friction brake (N) | Regenerated (Wh) |
|---|---|---|---|---|
| 6 % uphill at 60 km/h | 1.60 | 182 | 0 | 0 |
| 10 m/s headwind at 90 km/h | 0.38 | 241 | 0 | 0 |
| Hard stop from 100 km/h, 80 % SOC | 1.74 | 500 | 9888 | 56 |
| Hard stop from 100 km/h, 96 % SOC | 1.74 | 276 | 11089 | 0 |

Speed error in this table is measured after the initial acceleration.

## Assumptions and limitations
- Average-value inverter (first-order lag); no switching
- Constant gear and inverter efficiencies; no motor iron or mechanical losses
- Rotor and gear inertia neglected
- No tyre grip limit and no front/rear brake split
- Regeneration is off below 5 km/h, full above 10 km/h, and fades out from 90 % to 95 % SOC (chosen values)
- No battery charge-power limit or thermal model
- Parameters are representative, and the results are not validated against a real vehicle

## Reference
E. Schaltz, "Electrical Vehicle Design and Modeling", in *Electric Vehicles - Modelling and Simulations*.
Used for vehicle equations, the auxiliary load and background on the NEDC.
