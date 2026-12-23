# MASTER — competition program

`programas/testes/master_teste.py`, launched from the **MASTER** button on the panel.

The car waits for the traffic light to turn green, drives along the track and, at each recognized sign, performs the indicated maneuver (left, right or straight). The **sign** and **traffic light** models are independent and can come from different trainings.

> The initial advance, steering and angle values are **experimental starting points**, not a track-approved calibration.

UI labels are quoted below exactly as they appear on screen (in Portuguese), with a translation when useful.

## Original idea

The state machine design started from the [original flowchart](competition/O%20Fluxograma%20do%20Chagas.txt) (in Portuguese): start on the green light, drive following the lane, turn when a sign is recognized, and go back to driving.

## How to use

1. Open **MASTER** on the panel.
2. Use **CONFIGURAÇÃO GUIADA** (guided setup, Operação tab). There are 10 steps: mode and lane, sign model, sign classes, traffic light model, light classes, left turn, right turn, trigger and exit, limits, and review. Nothing is saved until you tap **SALVAR E VOLTAR** (save and return).
3. **PREPARAR VISÃO** (prepare vision) opens the front camera and both models without opening the motors. The screen shows the detected boxes: signs in green, traffic lights in yellow.
4. To actually drive, check **MOVIMENTO REAL** (real movement) *before* preparing. Then **hold START for 2 s and release**. The program checks the BNO and that the Hall sensor is still, arms in neutral, waits 5 s, and only moves after a confirmed green.
5. **FINALIZAR / PARAR** (finish / stop) ends at any time. The program does not detect the finish line by itself.

Without **MOVIMENTO REAL**, PREPARE + START test the camera, models and trigger without moving the car. The screen shows *"Preparando curva para direita em… 3, 2, 1"* ("preparing right turn in… 3, 2, 1").

**DEMO SEM HARDWARE** (demo without hardware), or `python3 master_teste.py -simulacao`, runs the same logic with synthetic data.

## Mission flow

Prepare → START → **wait for green** → **drive** → confirm a sign → the sign **disappears** for 20 consecutive valid frames → stop in neutral and count **3, 2, 1** → configured **advance** → **turn** → **exit** → drive again.

- MASTER concludes it has passed a sign when the sign disappears from the image. Repeated or stale frames and camera failures do not count.
- A prohibition sign with no configured alternative makes the car **STOP** (the default).
- MASTER does not use the LiDAR and has no obstacle detection.

## Turns

The same strategy is used by MASTER, Auto calibration and Programmed route:

1. Steer to the chosen side, using the steering value from the shared profile.
2. On reaching `target angle − anticipation` (measured by the BNO), put the throttle in neutral and keep the steering.
3. Wait for the inertia to settle: at least 1.2 s, with about 1 s without Hall pulses (4 s maximum).
4. Check the final angle with a 3° tolerance. If it is outside, stop instead of continuing with an incomplete turn.
5. Drive the exit distance and resume driving.

## Important options

| Option | Where | Effect |
|---|---|---|
| **SEM SEGUIR BORDA** (no lane following) | Operação | Drives without the floor camera. On straights the BNO holds the heading but does not correct lateral position |
| **ACEITAR SO ESQUERDA** (accept left only) | Stanley (checked by default) | Allows driving when only the left line is visible |
| **MODO COMPETICAO** (competition mode) | Operação (unchecked by default) | After arming, tolerates transient failures: with no lane it keeps going on the BNO for up to 10 s, and if a sensor fails and recovers within 5 s, it resumes. It still stops on operator command, stalled car, watchdog and limits. *Validated only with simulated failures* |
| **Semáforos no percurso** (lights along the route) | Limites | Also evaluates traffic lights while driving |
| **Teste E / Teste D** | Tabs | Run a single left/right maneuver and stop |

Advances (before turning left/right, crossing straight, after the turn) are entered in **centimeters**.

## Models and classes

- In the **Modelos** tab you pick one `.hef` for signs (PLACAS) and another for the traffic light (SEMÁFORO). The selector only lists models compatible with the installed Hailo.
- In the **Classes** tab, each model class ID is mapped to an action. Signs: `ESQUERDA` (left), `DIREITA` (right), `FRENTE` (straight), `PROIBIDO_ESQUERDA`, `PROIBIDO_DIREITA`, `PROIBIDO_FRENTE` (no left/right/straight), `IGNORAR` (ignore). Traffic light: `VERMELHO`, `AMARELO`, `VERDE` (red, yellow, green), `IGNORAR`. Names are read from the model's `metadata.yaml` when possible.
- The model must be an RGB 640×640 detector with built-in NMS. A training `.pt` must first be converted to `.hef` (see [vision.md](vision.md)).

## Where things are

| File | Contents |
|---|---|
| `testes/MASTER_CONFIG.json` | Saved configuration: models (with hash), class maps, advances, turns, limits |
| `testes/PERFIL_MOVIMENTO.json` | BNO gain, trim, Hall scale, steering and turn anticipation, shared with the other programs |
| `testes/STANLEY_MONTAGEM.json` | Floor camera mounting and Stanley options |
| `testes/master_sessoes/*.jsonl` | Log of each session: configuration, instructions, states and failures |

## Shared motion profile

The vehicle parameters live in a single place (`PERFIL_MOVIMENTO.json`), used by Auto calibration, MASTER, Straight route, Programmed route, Edge follower and Odometry. Each save keeps a revision in `perfis_movimento/`. A change never alters a maneuver already in progress.

| Parameter | Unit | Value at migration (Dec 2026) |
|---|---|---:|
| BNO heading gain | µs/degree | 4 |
| Straight trim | µs (added to 1500) | 0 |
| Hall scale | mm/pulse | 17.7568 |
| Left / right steering | µs | 1932 / 1054 |
| Anticipation L90 / R90 | degrees | 8.5 / 11.56 |
| Straight stop | pulses | 19 |
| Max turn time | s | 12 |

Current values are in `PERFIL_MOVIMENTO.json` itself.
