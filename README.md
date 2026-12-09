# Smart Parcel Delivery Robot: System Identification and Simulation Twin

A reproducible Python workflow for estimating DC motor dynamics from step-response data, building a parameterized differential-drive robot simulation twin, comparing model response with reference measurements, and evaluating PID velocity tracking.

## Project capabilities

- Includes board-targeted MSP430G2553 C firmware for the TI MSP-EXP430G2ET LaunchPad to log motor commands and encoder-speed samples over UART.
- Estimates the observable motor-dynamics ratios (input acceleration gain, viscous-friction ratio and Coulomb-friction ratio) with SciPy least-squares fitting. Derives the time constant and steady-state gain.
- Derives motor time constant and steady-state gain from the fitted parameters.
- Compares identified-model response with the supplied reference trace using RMSE.
- Evaluates PID velocity tracking with actuator saturation and conditional-integrator anti-windup.
- Includes a MuJoCo XML scene for a differential-drive parcel robot with a payload and independently actuated wheels.
- Exports CSV results, JSON metrics and plots for reproducible review.

## Pipeline architecture

```mermaid
flowchart TD
    A[MSP430 motor command and encoder samples] --> B[CSV data acquisition]
    B --> C[Preprocess and validate time series]
    C --> D[SciPy system identification]
    D --> E[Estimate motor parameters]
    E --> F[Configure simulation twin]
    F --> G[Compare model and reference response]
    G --> H[Compute RMSE and diagnostics]
    E --> I[PID controller evaluation]
    I --> J[Tracking metrics and plots]
    F -. optional scene asset .-> K[MuJoCo differential-drive model]
```

## Repository layout

```text
smart_parcel_robot/
├── configs/                 # Experiment configuration (extendable)
├── data/demo/               # Deterministic synthetic step-response fixture
├── firmware/                # MSP430G2553 LaunchPad firmware and wiring guide
├── mujoco/                  # MuJoCo differential-drive parcel robot XML
├── results/                 # Generated CSV, JSON and plots
├── src/parcel_robot/        # Dynamics, identification, PID and pipeline code
├── tests/                   # Automated tests
├── pyproject.toml
└── README.md
```

## Quick start (Windows PowerShell)

```powershell
py -3 -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -e ".[dev]"
```

Run the reproducible demonstration:

```powershell
parcel-twin
```

Or, from the repository root:

```powershell
python -m parcel_robot.cli
```

Run tests:

```powershell
pytest -q
```

## Use measured MSP430 data

Export a CSV with these required columns:

| Column | Meaning | Unit |
|---|---|---|
| `time_s` | Monotonic sample timestamp | s |
| `input_v` | Applied motor command expressed as voltage | V |
| `speed_rad_s` | Encoder-derived angular velocity | rad/s |

Then run:

```powershell
parcel-twin --input path\to\your_motor_log.csv
```

The script writes the fitted response, parameter metrics and plots to `results/`.

## L293D motor-driver reference circuit

The repository includes the user-provided MSP430 + L293D + DC motor schematic at `docs/hardware/msp430_l293d_reference_wiring.png` (also copied into `results/figures/` for convenient viewing). It is a useful conceptual reference for the motor-drive stage: the MSP430 supplies PWM and direction logic, while the L293D switches the separate motor supply to the DC motor.

![MSP430 and L293D reference wiring](docs/hardware/msp430_l293d_reference_wiring.png)

**Wiring caution:** Treat this as a reference drawing, not a verified pin-by-pin wiring instruction for the MSP-EXP430G2ET. The board artwork/pin labels in the drawing may not match the exact G2ET revision or the firmware pin assignments in this repository. Before wiring, cross-check the MSP430G2553 pin functions against the G2ET user guide and the L293D datasheet. The firmware's PWM, direction and encoder assignments must match the actual jumper wires and timer/UART pin multiplexing. The shown potentiometer is an optional manual speed-command input; this project normally generates its speed command in firmware. The drawing also does not show an encoder, which is required for measured speed feedback and motor system identification.

For an encoder-equipped parcel robot, add an encoder to the motor/gearbox and connect its signal to a suitable timer capture or GPIO interrupt input. Use a driver rated for the motor's stall current, a separate motor supply, and a common signal ground. Never connect the motor directly to an MSP430 GPIO or its 3.3-V rail.

## Firmware acquisition and hardware setup

The `firmware/msp430g2553_motor_logger.c` source targets the TI MSP-EXP430G2ET LaunchPad populated with the MSP430G2553. It configures Timer_A PWM, USCI_A0 UART, a GPIO encoder pulse interrupt, and a 50 Hz step/reverse-step acquisition loop. See `firmware/README.md` for the pin map, external H-bridge wiring, calibration settings, and CCS build/capture procedure.

![Conceptual hardware setup (illustration, not a photograph of a working experiment)](results/figures/hardware_setup_illustrative.png)

*The hardware setup image is an illustrative system diagram/render, not photographic evidence of a physical experiment. The firmware is board-targeted but has not been flashed or tested on a physical LaunchPad in this environment.*

## Results

The checked-in demo outputs are generated from a deterministic **synthetic motor response**, with small measurement noise added. They are useful for verifying the software workflow and visualizing the expected analysis. They are **not measurements from a physical MSP430 robot**. The hardware illustration is conceptual; no physical MSP430 experiment or firmware execution is claimed. Replace the demo CSV with a real encoder log to obtain hardware-based parameter estimates and simulation-to-hardware error.

Generated artifacts:

- `results/identification_metrics.json` — fitted motor parameters, time constant, gain and RMSE values.
- `results/identified_step_response.csv` — measured/demo and fitted response samples.
- `results/pid_tracking.csv` — reference speed, simulated speed and motor command.
- `results/figures/motor_identification.png` — step-response fit.
- `results/figures/simulation_comparison.png` — reference-versus-twin comparison.
- `results/figures/pid_tracking.png` — PID tracking response.
- `results/figures/robot_platform.png` — parcel robot platform illustration.
- `results/figures/hardware_setup_illustrative.png` — conceptual hardware acquisition setup illustration (not a real experiment photograph).

## MuJoCo scene

`mujoco/parcel_robot.xml` defines a differential-drive chassis, two actuated wheels, a caster and a parcel payload. Install the optional simulator dependency with:

```powershell
pip install -e ".[sim]"
```

The XML is an asset for MuJoCo inspection and extension. The current Python demonstration performs motor fitting and PID evaluation with the explicitly documented reduced-order motor model; it does not claim that the generated plots were rendered by MuJoCo. The XML actuator inputs are generalized motor controls and require calibration/mapping before they represent a specific physical motor driver.

## Model and assumptions

The reduced-order motor model is:

`domega/dt = (K/J) * u - (b/J) * omega - (Tc/J) * sign(omega)`

Velocity-only step-response data identify the ratios `K/J`, `b/J` and `Tc/J`; they do not uniquely identify absolute inertia and torque constants separately. An independent inertia/torque calibration is required for those absolute values. The estimated time constant is `1/(b/J)` and the steady-state gain is `(K/J)/(b/J)` when Coulomb friction is neglected around the operating point.

This is a motor-level system-identification and simulation-twin exercise, not a complete navigation, obstacle-avoidance or parcel-routing stack.

## Tests

The test suite checks model integration, positive fitted parameters, identification error bounds and end-to-end artifact generation.
