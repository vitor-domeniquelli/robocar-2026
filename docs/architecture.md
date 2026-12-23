# Architecture

How the car's parts connect and how the competition program (MASTER) decides what to do.

## Overview

```mermaid
flowchart LR
    subgraph Sensors
        CF[RealSense D435i<br/>front]
        CP[RealSense D435i<br/>floor ~45°]
        BNO[BNO055<br/>relative heading]
        HALL[KY-003 Hall<br/>odometry]
        LID[RPLIDAR C1<br/>obstacles]
        IR[2 IR sensors<br/>BCM19 / BCM26]
    end

    subgraph Pi["Raspberry Pi 5"]
        HAILO[Hailo-8<br/>YOLO .hef]
        VIS[Vision<br/>signs and lights]
        LANE[Lane<br/>Stanley / edge]
        EST[MASTER<br/>state machine]
        CTRL[Control<br/>heading and throttle]
        UI[Touch panel<br/>Touch Display 2]
    end

    subgraph Actuators
        PCA[PCA9685 0x40]
        ESC[60A ESC + motor<br/>CH4 throttle]
        SERVO[Servo<br/>CH0 steering]
    end

    CF --> VIS
    VIS <--> HAILO
    CP --> LANE
    VIS --> EST
    LANE --> EST
    BNO --> CTRL
    HALL --> EST
    HALL --> CTRL
    EST --> CTRL
    CTRL --> PCA
    PCA --> ESC
    PCA --> SERVO
    LID -. other tests .-> CTRL
    IR -. IR follower .-> CTRL
    UI --- EST
```

- **Vision:** the front camera sends 640×480 RGB to the Hailo-8, which runs two independent YOLO models: one for **signs** and one for **traffic lights**. The floor camera feeds the lane follower, which finds white segments with Canny + Hough and applies the Stanley control law.
- **Heading and distance:** the BNO055 runs in IMUPLUS mode and gives a **relative** heading (not a compass). The Hall sensor counts pulses without knowing the direction and estimates distance (~17.76 mm/pulse).
- **Actuation:** the PCA9685 generates 50 Hz PWM. CH4 drives the ESC (throttle) and CH0 drives the servo (steering: 1054 µs right, 1500 µs center, 1932 µs left). Every stop ends in neutral followed by **FULL OFF**.
- **LiDAR and IR:** used by the dedicated test programs (obstacles, SLAM, auto calibration, IR follower). MASTER does **not** use the LiDAR.

## MASTER flow

```mermaid
stateDiagram-v2
    [*] --> AGUARDAR_VERDE: START (hold 2 s)
    AGUARDAR_VERDE --> ANDANDO: green confirmed
    ANDANDO --> CONTAGEM: sign confirmed, then gone (N frames)
    CONTAGEM --> AVANCO: 3, 2, 1 in neutral
    AVANCO --> CURVA: configured advance (Hall)
    CURVA --> INERCIA_CURVA: target turn − anticipation (BNO)
    INERCIA_CURVA --> SAIDA: throttle neutral, measure inertia
    SAIDA --> ANDANDO: exit distance / lane reacquired
    ANDANDO --> PARADO_FAROL: red light (optional)
    PARADO_FAROL --> ANDANDO: green
    ANDANDO --> FALHA: invalid vision/BNO/Hall, timeout, limit
    CONTAGEM --> PLACA_SEM_MOVIMENTO: prohibition with no alternative
    FALHA --> [*]
```

State names are the ones used in the code: AGUARDAR_VERDE (wait for green), ANDANDO (driving), CONTAGEM (countdown), AVANCO (advance), CURVA (turn), INERCIA_CURVA (turn inertia), SAIDA (exit), PARADO_FAROL (stopped at light), FALHA (failure), PLACA_SEM_MOVIMENTO (sign with no defined move).

- Passing a sign is **inferred from it disappearing** for N consecutive valid frames (20 by default).
- Turns end on the BNO's relative rotation. Advances are measured by the Hall sensor and configured in centimeters.
- **MODO COMPETICAO** (competition mode, off by default) tolerates transient failures after arming: with no lane it keeps going on the BNO for up to 10 s, and if a sensor fails and recovers within 5 s, it resumes.
- Operation and configuration details are in [master.md](master.md).

## Code organization

Programs live in `programas/testes/` and follow two conventions:

- **`*_teste.py`**: programs with a GUI. The panel (`painel_testes.py`) automatically lists and launches every file with this suffix.
- **`_*.py`**: shared modules. Most are "pure": importing them opens no hardware, so they can be tested on a PC.

Every program accepts `-simulacao`, which runs without hardware on Windows or Linux (see [programas/SIMULACAO_LOCAL.md](../programas/SIMULACAO_LOCAL.md), in Portuguese).

MASTER is split into layers:

| Layer | File | Role |
|---|---|---|
| Interface | `master_teste.py` | Tabs, guided setup, PREPARE/START buttons |
| State | `_master_estado.py` | Pure state machine (no camera, Hailo or PWM) |
| Runtime | `_master_runtime.py` | Vision (`VisaoMaster`), Hailo (`RedesHailo`), hardware and session threads |
| Throttle | `_master_tracao.py` | MASTER throttle steps |
| Lane | `_stanley_controle.py`, `_borda_fuga.py` | Lane detection and Stanley law |
| Profile | `_perfil_movimento.py`, `_master_perfil.py` | Gains, trim, Hall scale and turns shared with Auto calibration |
| Logging | `_master_registro.py` | Session log in `testes/master_sessoes/*.jsonl` |

## Settings and generated data

| File in `programas/testes/` | Contents |
|---|---|
| `MASTER_CONFIG.json` | Selected models (paths and hashes), class maps, advances, turns and limits |
| `PERFIL_MOVIMENTO.json` + `perfis_movimento/` | Shared vehicle profile and its revisions ([master.md](master.md#shared-motion-profile)) |
| `STANLEY_MONTAGEM.json` | Floor camera mounting and Stanley options |
| `PERCURSO_*.json`, `PERCURSOS_PROGRAMADOS.txt` | Straight and programmed routes |
| `AUTOCALIBRACAO_*.json` | Auto calibration geometry, results and adjustments |
| `master_sessoes/`, `*_EVENTOS.jsonl`, `*.log` | Run logs |
| `diagnosticos_bno/`, `mapas_lidar_slam/` | BNO diagnostic captures and SLAM maps |

## Vision models

Stored in `programas/modelos/`. Each package contains the `.hef`, a `metadata.yaml` with the class names, and a `target_architecture.txt`. MASTER only offers packages compatible with the installed accelerator (Hailo-8).

| Package | Use |
|---|---|
| `importados_cc315348/signs_yolo11n_hailo8` | Signs |
| `importados_cc315348/tl_yolo11n_hailo8` | Traffic light |
| `robocar_master_yolo11n_gpu_fixed_hailo_model` | Combined model (signs + lights), HAILO8L |
| `multiarquitetura/…_hailo8 / _hailo8l / _hailo10h` | The same training compiled for three accelerators |

How a model goes from training to `.hef` is described in [vision.md](vision.md).
