# BLDC Team Project

A sensor-based **BLDC motor controller for a scooter** using 6-step trapezoidal commutation with Hall effect sensors, ported from PIC18F25K40 to the **Infineon AURIX TC375 Lite Kit V2** (iLLD).

## Repository Structure

* `src/` — Contains `code.c`, the main C source code implementing 6-step BLDC commutation, GTM/TOM 20 kHz PWM generation, EVADC 12-bit potentiometer reading, bootstrap pre-charge, and dynamic braking.
* `simulation/` — Contains `ESC PCB 3PWM.pdsprj`, the Proteus schematic and simulation file for the 3-phase inverter / ESC hardware.

## Pin Mapping (`AURIX TC375 Lite Kit V2`)

| Signal | Function | Port / Pin | Code Macro / Mapping |
| :--- | :--- | :--- | :--- |
| **Hall A** | Hall sensor A input (pull-up) | `P00.1` | `HALL_A_PORT` (`&MODULE_P00`), `HALL_A_PIN` (`1`) |
| **Hall B** | Hall sensor B input (pull-up) | `P00.2` | `HALL_B_PORT` (`&MODULE_P00`), `HALL_B_PIN` (`2`) |
| **Hall C** | Hall sensor C input (pull-up) | `P00.3` | `HALL_C_PORT` (`&MODULE_P00`), `HALL_C_PIN` (`3`) |
| **Brake** | Brake input (pull-up, 1=run, 0=brake) | `P00.4` | `FREIN_PORT` (`&MODULE_P00`), `FREIN_PIN` (`4`) |
| **AH** | Phase A High-Side PWM (GTM TOM0) | `P02.0` | `IfxGtm_TOM0_8_TOUT0_P02_0_OUT` |
| **BH** | Phase B High-Side PWM (GTM TOM0) | `P02.1` | `IfxGtm_TOM0_9_TOUT1_P02_1_OUT` |
| **CH** | Phase C High-Side PWM (GTM TOM0) | `P02.3` | `IfxGtm_TOM0_11_TOUT3_P02_3_OUT` |
| **AL** | Phase A Low-Side GPIO | `P02.4` | `AL_PORT` (`&MODULE_P02`), `AL_PIN` (`4`) |
| **BL** | Phase B Low-Side GPIO | `P02.5` | `BL_PORT` (`&MODULE_P02`), `BL_PIN` (`5`) |
| **CL** | Phase C Low-Side GPIO | `P02.6` | `CL_PORT` (`&MODULE_P02`), `CL_PIN` (`6`) |
| **Potentiometer** | Throttle ADC input (12-bit EVADC) | `AN36` (Group 0, Ch 0) | `POT_ADC_GROUP` (`0`), `POT_ADC_CHANNEL` (`0`) |

## Team

* **Zayneb Hachem** (`@zaynebhachem10-H`) — Repository setup, Git workflow, and project documentation.
* **Farouk Mastouri** (`@farouk1705`) — Embedded C firmware development and AURIX TC375 porting.
* **Mehdi Ben Ammar** (`@mahdibr01`) — Proteus ESC circuit design and hardware simulation.
