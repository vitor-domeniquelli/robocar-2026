# Vision: from photos to a model on the Hailo

How a sign or traffic light model is created and installed on the car.

```
track photos     ──►  Roboflow    ──►  Colab + Ultralytics   ──►  Hailo DFC (x86 Linux)  ──►  Raspberry Pi
(sign collection)     labeling         YOLO training → best.pt    .pt → .hef                  programas/modelos/
```

## 1. Collect images

Use the **Coleta de placas** (sign collection) program on the panel (`coleta_placas_teste.py`). It records the front camera in the same format used for inference (RGB 640×480, 30 FPS) and, when stopped, produces the video, the JPEGs and an 80/20 train/validation split. The **Controle BT** tab lets you drive the car from a phone while recording.

Videos already recorded and stored in `programas/biblioteca/` on the car can also be used.

## 2. Label in Roboflow

Upload the images, create one class per sign (or per light color), label them and generate a dataset version. Export it in **YOLO** format. The official competition signs are in [competition/placas_a4_svg/](competition/placas_a4_svg/).

## 3. Train

In Google Colab, with Ultralytics, train a small YOLO (the current models are **YOLO11n**) using the exported `data.yaml`. Keep `best.pt` and the metrics.

## 4. Convert for the Hailo

The conversion runs on an x86-64 Linux computer with the **Hailo Dataflow Compiler** (it does not run on the Raspberry Pi). It quantizes the model to INT8, using real images for calibration, and produces a folder with:

- `best.hef`: the compiled model;
- `metadata.yaml`: the class names;
- `nms_config.json`;
- `target_architecture.txt`: `hailo8`, `hailo8l` or `hailo10h`.

The car has a **Hailo-8**. A model compiled for `hailo8l` also runs, but slower. Ideally, compile for `hailo8`.

## 5. Install on the car

Copy the **whole folder** (not just the `.hef`) to `~/Desktop/programas/modelos/` on the car. In MASTER or in **Placas + Hailo**, tap **ATUALIZAR** (refresh) on the model list. Only models compatible with the installed accelerator are shown.

Software packages used on the Raspberry Pi: `hailort`, `hailort-pcie-driver`, `python3-hailort`. To check the accelerator:

```bash
hailortcli fw-control identify
```

## 6. Test

The **Placas + Hailo** program (`placas_hailo_teste.py`) shows the detected boxes live and can record the original and annotated video side by side. Use it to evaluate a model before configuring it in MASTER.

A single detection should never become a command: MASTER requires a sign to be confirmed over several frames and then disappear.
