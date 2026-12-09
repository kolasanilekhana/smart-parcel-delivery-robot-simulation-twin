# Results provenance

The checked-in numerical outputs and plots are deterministic software demonstration results generated from synthetic motor step-response data. They are not physical measurements captured from an MSP-EXP430G2ET LaunchPad.

The firmware source `firmware/msp430g2553_motor_logger.c` is specifically written for the MSP-EXP430G2ET populated with an MSP430G2553. It has not been compiled, flashed, or run on a physical board in this environment. No actual hardware serial log or photograph of a working hardware experiment is included.

The hardware setup image is a conceptual illustration. The firmware's `input_v` column represents a supply-voltage-times-PWM-duty command estimate, not a directly measured motor-terminal voltage. Encoder speed depends on the actual encoder counts-per-revolution calibration.

To create genuine hardware-derived results, flash and run the firmware on the LaunchPad with a correctly rated external H-bridge, motor supply, motor, and encoder; capture the UART CSV; calibrate `MOTOR_SUPPLY_V` and `ENCODER_CPR`; then run the Python identification pipeline on that captured file.
