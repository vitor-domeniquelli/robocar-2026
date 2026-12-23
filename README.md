# RoboCar 2026 — autonomous car

A scale car for the RoboCar Race 2026, built on a Raspberry Pi 5. It recognizes traffic signs and traffic lights with a Hailo-8 accelerator, follows the track lane with a floor-facing RealSense camera, and holds its heading with a BNO055 IMU and a Hall-effect odometry sensor.

The competition program is called **MASTER**. The other programs test and calibrate each part of the car, and are launched from a panel on the car's touchscreen.

> **Source of truth:** `programas/` is an exact copy of `~/Desktop/programas` on the car (`alesana@supermarx`), verified by sha256 at the last sync on **2026-12-23**. To update it, see [docs/operation.md](docs/operation.md#update-this-repository-from-the-car).
>
> The source code, user interface and code comments are in Portuguese, exactly as they run on the car.

## Documentation

| Document | Contents |
|---|---|
| [Architecture](docs/architecture.md) | How the parts connect and how the code is organized |
| [Operation](docs/operation.md) | Power on, SSH access, running programs, PC simulation, deploying changes |
| [MASTER](docs/master.md) | How to configure and use the competition program |
| [Programs](docs/programs.md) | What each `.py` file does |
| [Hardware](docs/hardware.md) | Parts, wiring and pins |
| [Vision](docs/vision.md) | From photos to a model running on the Hailo |
| [Competition](docs/competition/) | RoboCar Race 2026 rules (Portuguese), official signs and the original flowchart |

## Hardware at a glance

Raspberry Pi 5 · Hailo-8 · 2× RealSense D435i (front and floor) · RPLIDAR C1 · BNO055 · KY-003 Hall sensor · PCA9685 (CH4 throttle, CH0 steering) · 60A ESC + 3650 motor · S0600P servo · HC-06 Bluetooth · 2 IR line sensors · Touch Display 2 · 2S LiPo.

Details in [docs/hardware.md](docs/hardware.md).

## Repository layout

```
robocar-2026/
├── programas/            ← copy of ~/Desktop/programas on the car
│   ├── painel_testes.py  ← touchscreen launcher panel
│   ├── testes/           ← programs (*_teste.py), modules (_*.py), settings and logs
│   ├── modelos/          ← YOLO models compiled for the Hailo (.hef)
│   └── percursos/        ← example routes
├── sistema/              ← system files from the car (systemd, udev, autostart, config.txt)
└── docs/                 ← documentation
```

Kept only on the car, not in this repository: `biblioteca/` (videos, ~185 MB), `dependencias/` (compiled RealSense SDK), `backups/`, `versoes/` and the `staging_*` folders.
