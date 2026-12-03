# Inverted Pendulum on Cart

Modeling, control design, and ESP32 implementation of an inverted pendulum on a cart, built for the EL4031 Multivariable Control Systems course.

Three controllers are compared: pole placement, pole placement with a Luenberger observer, and LQR.

## Contents

- `matlab/` – nonlinear and linear models, controller design, and simulation
- `firmware/` – ESP32 firmware (PlatformIO and Arduino IDE versions)
- `pengujian/` – MATLAB scripts for parameter identification from test logs
- `docs/` – model derivation and lab guide

## Hardware

ESP32, L298N motor driver, geared DC motor with belt and pulley, and quadrature encoders for cart position and pendulum angle. Control loop runs at 5 ms.
