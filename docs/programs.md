# Programs

What each file in `programas/` does. Every program with a GUI accepts `-simulacao` to run without hardware. Panel button names are shown as they appear on screen (in Portuguese).

## Panel

| File | Purpose |
|---|---|
| `painel_testes.py` | Touchscreen panel opened at boot. Lists the `*_teste.py` files (except SLAM) and runs one at a time. **Hold a button for 1 s** to open it |

## Panel programs (`testes/*_teste.py`)

### Competition and routes

| Panel button | File | What it does | Moves the car? |
|---|---|---|:-:|
| MASTER | `master_teste.py` | Competition program: traffic light, signs, maneuvers ([master.md](master.md)) | yes |
| Percurso reto | `percurso_5m_teste.py` | Straight route: drives a Hall-measured distance, holding heading with the BNO | yes |
| Percurso programado | `percurso_programado_teste.py` | Programmed route: up to 20 legs (direction + distance), typed in or read from a TXT. Optional traffic-light start | yes |
| Auto calibração | `autocalibracao_movimento_teste.py` | One START chains straight and turn runs to tune gain, stops and anticipation. The LiDAR acts as a proximity interlock | yes |

### Lane following

| Button | File | What it does | Moves? |
|---|---|---|:-:|
| Seguidor borda | `seguidor_borda_branca_teste.py` | Follows the right white edge with the floor camera | yes |
| Linha diagnóstico | `seguimento_linha_teste.py` | Same processing as the follower, only for tuning the camera | no |
| Seguidor linha IR | `seguidor_linha_ir_teste.py` | Follows the line with the 2 IR sensors (10 s per run) | yes |
| Sensores IR digitais | `sensores_ir_teste.py` | Shows the BCM19/BCM26 sensor states live | no |
| Stanley Teste | `stanley_teste.py` | Lane following by vanishing point with the Stanley law (also used by MASTER) | yes |
| *(not on panel)* | `stanley_diagnostico.py` | Compares the steering Stanley would request with the current controller's. Read-only | no |

### Vision

| Button | File | What it does | Moves? |
|---|---|---|:-:|
| Placas + Hailo | `placas_hailo_teste.py` | Live sign and traffic light detection on the Hailo. Records original and annotated video | no |
| Coleta de placas | `coleta_placas_teste.py` | Records images for the Roboflow dataset. Optional BT control tab | optional |
| RealSense D435i | `realsense_d435_teste.py` | Camera diagnostics: RGB, depth, IR, IMU, recording and replay | no |

### Sensors

| Button | File | What it does | Moves? |
|---|---|---|:-:|
| BNO055 | `bno055_teste.py` | IMU orientation and calibration, with a visual guide | no |
| Fusão IMUs | `fusao_imus_teste.py` | Compares the BNO055 rotation with the D435i's IMU | no |
| Odometria | `odometria_teste.py` | Counts Hall pulses and calibrates mm/pulse | no |
| LiDAR obstáculos | `lidar_c1_mapa_teste.py` | Visual alert for nearby obstacles with the RPLIDAR C1 | no |
| *(not on panel)* | `lidar_c1_slam_teste.py` | Experimental 2D SLAM with the LiDAR (aided by Hall and BNO) | no |

### Actuators and manual control

| Button | File | What it does | Moves? |
|---|---|---|:-:|
| Motores PWM | `motores_teste.py` | Direct test of two PCA9685 channels | yes |
| Controle BT | `Controle_BT_teste.py` | Drive from a phone (BT Car Controller app via HC-06). Also has a UART diagnostic mode | yes |
| Buzzer | `buzzer_teste.py` | Turns the buzzer on and adjusts the frequency live | no |

## Shared modules (`testes/_*.py`)

Not shown on the panel. Most of them open no hardware when imported.

| Area | Modules |
|---|---|
| MASTER | `_master_estado` (state machine), `_master_runtime` (vision, Hailo, hardware, session), `_master_guiada` (guided setup), `_master_tracao`, `_master_inercia`, `_master_perfil`, `_master_registro`, `_master_aviso`, `_master_seletor`, `_master_checkbox_ui` |
| Lane | `_stanley_controle`, `_borda_fuga` (Canny + Hough, vanishing point), `_seguimento_linha` |
| Routes | `_percurso_programado`, `_percurso_rumo` (BNO heading control), `_percurso_velocidade`, `_percurso_parada`, `_percurso_semaforo`, `_percurso_visao` |
| Shared motion | `_perfil_movimento` (shared profile), `_calibracao_compartilhada`, `_curva_comum` |
| Auto calibration | `_autocalibracao_movimento`, `_autocalibracao_seguranca` (LiDAR interlock), `_autocalibracao_espaco`, `_autocalibracao_eventos`, `_autocalibracao_diagnostico` |
| Vision | `_hailo_detector` |
| Sensors | `_fusao_imus`, `_lidar_slam`, `_slam_sensors`, `_entrada_ir_filtrada` (anti-vibration filter), `_seguidor_ir`, `_log_assincrono_ir`, `_bno_calibracao_ui`, `_buzzer_calibracao`, `_uart_diagnostico` |
| UI and network | `_display_ui` (853×480 screen tweaks), `_rede_status` (Wi-Fi, hotspot, Tailscale on the panel), `_wifi_seletor` |
| Simulation | `_simulacao_local`, `_simuladores_locais` |

## Other files

| Path | Contents |
|---|---|
| `testes/*.json`, `testes/*.txt` | Settings and calibrations saved by the programs ([architecture.md](architecture.md#settings-and-generated-data)) |
| `testes/master_sessoes/`, `perfis_movimento/`, `diagnosticos_bno/`, `mapas_lidar_slam/` | Run logs and captures |
| `modelos/` | YOLO models compiled for the Hailo ([vision.md](vision.md)) |
| `percursos/exemplo_percurso.txt` | Example route for the Programmed route |
| `SIMULACAO_LOCAL.md`, `requirements-simulacao.txt` | How to run on a PC without hardware |
