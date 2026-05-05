# STM32 Bluetooth Robot Car

Final project for the **Microprocessors and Microcontrollers** course at Universidad Carlos III de Madrid (Robotics Engineering, 2025).

Autonomous/manual robot car built on the **STM32L152** microcontroller with obstacle avoidance, Bluetooth control, and an interrupt-driven architecture.

---

## Hardware

| Component | Model |
|---|---|
| Microcontroller | STM32L152RETx (Nucleo) |
| Motor driver | L298N |
| Ultrasonic sensor | HC-SR04 |
| Bluetooth | HC-05 |
| Buzzer | MH-FMG |
| Potentiometer | P20C4K7A |

---

## Operation Modes

**Automatic** (default): obstacle avoidance based on distance thresholds.

| Distance | Speed | Buzzer |
|---|---|---|
| ≥ 50 cm | 100% | Off |
| 20 – 50 cm | 35% | Intermittent |
| < 20 cm | Stop → reverse → random turn | Continuous |

**Manual**: activated via the onboard blue button. Control via Bluetooth serial at 9600 baud.

| Command | Action |
|---|---|
| `F` | Forward |
| `B` | Backward |
| `L` | Turn left |
| `R` | Turn right |
| `S` | Stop |

---

## Build

1. Open in **STM32CubeIDE** → import `FinalProject` folder.
2. Build: `Ctrl+B`.
3. Flash via USB with the Nucleo connected.

---

## Authors

Jorge Serrano Navas · Lucas Kohley Aguilar · Álvaro Narváez López  
UC3M · 2025
