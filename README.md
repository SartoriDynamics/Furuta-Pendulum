# Furuta Pendulum

A low-cost, open-source Furuta pendulum platform for control research and education at UFMG.

This project is released under the MIT License.  
Copyright (c) 2024 GTI - UFMG

---

## 🔩 Hardware

- 1× Wemos D1 R32 development board based on ESP-WROOM-32
- 1× NIDEC 24H DC motor assembly with driver and integrated encoder
- 1× OVW6-036-2HC incremental encoder for the pendulum rod
- 4× 32 mm suction cups supporting the platform

---

## 🛠️ Features

- State-space modeling, upright linearization, and physical-parameter estimation.
- LQR state-feedback stabilization without a Kalman filter.
- Motor step-response and pendulum free-decay experiments.
- Pulse and step disturbance tests with nonlinear Python simulations.
- Real-time ESP32 control using PWM and two rotary encoders.
- 3D-printable ABS structure with assembly and wiring documentation.

---

## ⚙️ How It Works

1. The ESP32 runs the LQR control loop at 100 Hz (`Ts = 10 ms`) and reads both encoder positions.
2. Angular velocities are calculated from encoder-count increments; no Kalman filter is used.
3. The selected disturbance is added to the LQR command and sent to the motor driver through PWM.
4. The pendulum rod is positioned upright by hand before the controller begins stabilizing it.
5. Pulse and step disturbances can be selected in the firmware to evaluate disturbance rejection.
6. The firmware streams measured states, control commands, and disturbance values through the serial interface.

---

## 📂 Repository Structure

- **Arduino IDE Configuration.txt** → Arduino IDE and ESP32 board setup notes.
- **Furuta 3D printing files/** → STL files for printing the structural parts.
- **Arduino codes/** → ESP32 firmware for stabilization and parameter experiments.
  - **LQR/**  
    - `LQR.ino` → LQR firmware for upright stabilization and serial output.
  - **NIDEC_experiment/**  
    - `NIDEC_experiment.ino` → Motor step-response experiment.
  - **B2_experiment/**  
    - `B2_experiment.ino` → Pendulum free-decay experiment.
- **Python codes/** → Notebooks and measurement files for modeling and analysis.
  - `LQR_Controller.ipynb` → LQR design and nonlinear disturbance simulations.
  - `NIDEC_experiment.ipynb` → Motor step-response parameter estimation.
  - `b2_experiment_model.ipynb` → Pendulum friction estimation from free decay.
  - `PulseData.txt` and `StepData.txt` → LQR response records.
  - `motorExperiment.txt` and `b2Experiment.txt` → Motor and pendulum experiment records.

---

## 📸 Images

<table>
  <tr>
    <td align="center" width="50%" border="1" cellpadding="12">
      <img src="Furuta images/Furuta.png" alt="Assembled Furuta pendulum platform" width="57.24%"/>
    </td>
    <td align="center" width="50%" border="1" cellpadding="12">
      <img src="Furuta images/Diagram.png" alt="ESP32 wiring and electronics diagram" width="100%"/>
    </td>
  </tr>
  <tr>
    <td align="center">
      <em>Assembled Furuta pendulum platform.</em>
    </td>
    <td align="center">
      <em>ESP32 wiring and electronics diagram.</em>
    </td>
  </tr>
</table>
