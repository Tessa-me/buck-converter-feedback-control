# Buck Converter Feedback Control

A MATLAB project comparing feedback control and state estimation for an averaged DC-DC buck converter under an input-voltage disturbance. Developed for ECE 5754 – Applied Linear Systems at Virginia Tech.

## Project overview

The converter operates at a 50 V reference with a nominal input of 100 V. At 10 ms, the input drops to 90 V. With a fixed duty cycle of 0.5, the output settles at 45 V. Feedback adjusts the duty cycle to recover the 50 V output.

The project compares an open-loop baseline with five feedback configurations:

| Method | Approach |
| --- | --- |
| Open loop | Fixed duty cycle; baseline for comparison |
| PI | Present and accumulated voltage error |
| Pole placement | State feedback with specified closed-loop poles |
| Discrete LQR | State feedback that minimizes a quadratic cost |
| Luenberger + pole placement | Fixed-gain state estimation and pole-placement feedback |
| Kalman + LQR (LQG) | Noise-aware state estimation and LQR feedback |

All feedback methods include integral action. The full-state pole-placement and LQR designs use the actual simulated states; the observer-based designs estimate current and voltage from measured output voltage and known applied input. The voltage-error integrator uses the measured voltage.

## Model and test conditions

The states are inductor current and capacitor voltage. The averaged model is

$$
L\dot i_L = dV_{in}-v_C,\qquad C\dot v_C=i_L-\frac{v_C}{R}.
$$

The effective plant input is $u=dV_{in}$; the output is $y=v_C$. Zero-order hold discretization is used for the sampled simulation.

| Parameter | Value |
| --- | ---: |
| Nominal input voltage | 100 V |
| Input after disturbance | 90 V |
| Output reference | 50 V |
| Load resistance | 10 Ω |
| Inductance | 1 mH |
| Capacitance | 100 µF |
| Sampling period | 10 µs |
| Simulation duration | 0.15 s |
| Disturbance time | 0.01 s |
| Voltage measurement noise (when enabled) | 0.15 V standard deviation |

The model starts at the nominal equilibrium (5 A, 50 V). Noise is disabled by default in the dashboard. Both noise cases are simulated once using a reproducible noise sequence.

## Results

The following plots and rounded numerical results are from the original course report (Figures 4–5 and Tables V–VI), rather than a new execution of the refactored script.

**Without measurement noise**

![Output voltage response without measurement noise](assets/response_noise_off.png)

**With measurement noise**

![Output voltage response with measurement noise](assets/response_noise_on.png)

| Controller | Final error, noise off (V) | IAE, noise off (V·s) | Final error, noise on (V) | IAE, noise on (V·s) |
| --- | ---: | ---: | ---: | ---: |
| Open loop | 5.0000 | 0.6995 | 5.0000 | 0.6995 |
| PI | 0.0000 | 0.0063 | 0.0731 | 0.0099 |
| Pole placement | 0.0000 | 0.0003 | 0.0007 | 0.0016 |
| Discrete LQR | 0.0000 | 0.0002 | 0.0013 | 0.0009 |
| Luenberger + pole placement | 0.0000 | 0.0003 | 0.0105 | 0.0020 |
| LQG | 0.0000 | 0.0002 | 0.0013 | 0.0009 |

Integral absolute error (IAE) is the integral of the absolute voltage tracking error after the disturbance, from 0.01 s to 0.15 s. All metrics are calculated using the true simulated voltage. Under the tested conditions, discrete LQR and LQG have the lowest reported IAE. LQG achieves comparable regulation without directly measuring inductor current. PI remains the simplest feedback method.

## Tuned parameters

| Design | Parameter | Value |
| --- | --- | --- |
| PI | Kp, Ki | 0.016, 10 |
| Pole placement | Continuous-time target poles | -1500, -10000 ± 8000j |
| Discrete LQR | Q, R | diag(1, 100, 1e7), 100 |
| Luenberger | Continuous-time target poles | -1800, -2000 |
| Kalman filter | Qw, Rv | diag(2.5e-9, 4e-8), 0.0225 |

Target poles are mapped to discrete time using the exponential mapping. LQG shares the LQR gain; the Luenberger-based controller shares the pole-placement feedback gain. The assumed Kalman process covariance is a design parameter; process noise is not injected into the plant.

## Getting started

Requirements: MATLAB and Control System Toolbox (`ss`, `c2d`, `place`, `dlqr`, `ctrb`, `obsv`). The interactive dashboard requires MATLAB graphics with `xline`, `yline`, and clickable legends.

1. Download or clone this repository.
2. Open the repository folder in MATLAB.
3. Run the following in the Command Window:

```matlab
BuckConverter_LinearSystems
```

Both test cases are printed as tables. The dashboard displays voltage, inductor current, and duty cycle. Click controller names in the legend to show/hide their curves, enable measurement noise using the checkbox, or switch between light and dark themes.

To save numerical metrics and complete time-series traces as CSV files:

```matlab
[metricsOff, metricsOn] = BuckConverter_LinearSystems('results');
```

The `results` folder is created automatically, with separate metrics and traces for each noise condition. The additional metrics include peak absolute error, minimum and maximum voltage, settling time relative to a ±2% voltage band, and duty-cycle extrema. `NaN` means the voltage did not settle within the simulated interval; zero means it never left the band following the disturbance.

## Limitations and future work

This is a coursework simulation using ideal components, a resistive load and an averaged continuous-conduction model. It does not simulate PWM switching, losses, battery electrochemistry or actual charger hardware. The noise test uses one repeatable realization and does not establish statistical robustness. Future work includes switching-level modeling, battery loads, parameter variations and hardware validation.

## Credits

Group 1 – Halah Alshabo and Tessa Ann Josy, ECE 5754, Virginia Tech.

Project report: *Feedback Voltage Regulation of a DC-DC Buck Converter for EV Charging Applications*.

