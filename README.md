# Battery electric vehicle: drive control model in MATLAB

A forward-facing model of a battery electric vehicle. A driver controller follows a speed reference through
a PMSM drive, a single-speed gear, vehicle dynamics and a battery. It is provided both as MATLAB scripts
and as a Simulink model.

![Animation of the car and its signals over the NEDC cycle](Media/ev_animation.gif)

*Simulink results over the full NEDC at 20x speed: vehicle speed, motor current, battery power and state of
charge. [MP4 version](Media/ev_animation_mp4.mp4)*

    speed reference -> speed PI + feedforward -> torque filter -> current references
    -> current PI -> inverter lag -> PMSM -> gear and wheel -> vehicle -> speed feedback
    (the battery sets the DC voltage limit)

## What is the NEDC test?
The **New European Driving Cycle (NEDC)** is a standard speed-versus-time profile that was used in Europe to
certify the fuel consumption, emissions and electric range of passenger cars. Because every car follows the
same profile on a chassis dynamometer (rolling road), results can be compared between vehicles.

It lasts 1180 s and has two parts:

- **Urban (ECE-15):** a 195 s stop-and-go pattern repeated four times
- **Extra-urban (EUDC):** 400 s of faster driving, up to 120 km/h

| Part (as modelled here) | Duration | Distance | Average speed | Max speed |
|---|---|---|---|---|
| Urban, 4 x ECE-15 | 780 s | 3.98 km | 18.4 km/h | 50 km/h |
| Extra-urban, EUDC | 400 s | 6.91 km | 62.2 km/h | 120 km/h |
| Total | 1180 s | 10.89 km | 33.2 km/h | 120 km/h |

The profile in this repository is built from straight-line segments, so its distance is slightly below the
roughly 11 km usually quoted for the NEDC.

The NEDC has gentle accelerations and many stops, and it tends to give more optimistic figures than real
driving. In the EU it was replaced by the **WLTP** (Worldwide Harmonised Light Vehicles Test Procedure),
phased in from September 2017, which is longer, faster and more dynamic. It is used here as a simple,
repeatable benchmark. The consumption below is a simulation result, not a certified figure.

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
| `ev_control_model.slx` | Simulink version of the NEDC model |
| `ev_init.m` | Parameters and NEDC profile for the Simulink model |
| `build_ev_simulink.m` | Rebuilds `ev_control_model.slx` from code |
| `ev_run_sim.m` | Runs the Simulink model, prints and plots the results |
| `ev_animate.m` | Animates the Simulink results and saves MP4 and GIF |
| `Media/` | Screenshots and animation |

## Getting started
You need MATLAB, plus Simulink for the model, `ev_run_sim.m` and `ev_animate.m`. From the repository folder:

```matlab
ev_main      % full-pedal step response
ev_nedc      % NEDC cycle, script version
ev_tests     % disturbance tests
ev_run_sim   % NEDC cycle, Simulink version
ev_animate   % animation (run after ev_run_sim)
```

`ev_nedc.m`, `ev_tests.m` and the Simulink model override the gear efficiency (0.95)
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

![NEDC results from the Simulink model](Media/Git%20simulink%20results%20via%20matlab%20code.png)

## Simulink model
![Simulink block diagram](Media/GIT%20simulink%20pic.png)

## Full-pedal step response
Output of `ev_main.m`.

![Pedal input, torque and vehicle speed](Media/Ev_main_inp_outp.png)

<details>
<summary>Current loop, mechanical and battery plots</summary>

![Current and voltage](Media/EV_main_current_and_voltage_loop.png)
![Mechanical quantities](Media/EV_main_mechanical.png)
![Battery quantities](Media/EV_main_battery.png)

</details>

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

## License
MIT. See [LICENSE](LICENSE).
