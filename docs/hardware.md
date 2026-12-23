# Hardware

Parts installed on the car and how they are wired. Values marked **experimental** were measured on the bench or chosen as a starting point, but have not been validated on the track.

## Computing

| Item | Detail |
|---|---|
| Computer | Raspberry Pi 5 Model B, AArch64 |
| OS | Raspberry Pi OS 64-bit (Debian 13 "trixie"), kernel 6.18, Python 3.13.5 |
| AI accelerator | **Hailo-8** (26 TOPS) on a PCIe HAT, `/dev/hailo0`, HailoRT 4.23 |
| Display | Raspberry Pi Touch Display 2 on the DSI connector, landscape; GUIs use 853×480 |
| Network name | hostname `supermarx`, user `alesana` |

## Sensors

| Sensor | Model | Connection | Notes |
|---|---|---|---|
| Front camera | Intel RealSense D435i, serial `920312072189` | USB | Signs and traffic lights. RGB 640×480 at 30 FPS |
| Floor camera | Intel RealSense D435i, serial `918512072307` | USB | White lane line. Tilted ~45° toward the floor |
| 2D LiDAR | SLAMTEC RPLIDAR C1 (CP2102N bridge) | USB, `/dev/ttyUSB0`, 460800 baud | Obstacles and SLAM. Not used by MASTER |
| IMU | BNO055 9DOF | I²C-1, address `0x28` | IMUPLUS mode: **relative** heading, no compass. Centered on the chassis |
| Odometry | KY-003 / A3144E Hall + 6 magnets on the gear reduction | GPIO17 (pin 11), through a 560 Ω / 10 kΩ divider | 11.5 pulses per wheel turn (Ø 65 mm) ≈ **17.757 mm/pulse**. Cannot tell direction |
| IR line sensors | 2 digital outputs on an arm on the right side | **BCM19** (pin 35, outer) and **BCM26** (pin 37, inner), GND on pin 39 | **Active low**: 0 = line detected |

## Actuation

| Item | Model | Connection |
|---|---|---|
| PWM controller | PCA9685, 16 channels, 50 Hz | I²C-1, address `0x40` (ALLCALL `0x70`) |
| Throttle | Surpass 3650 3100 KV motor + Surpass 60A ESC with fan | **PCA9685 CH4**. Neutral 1500 µs. Minimum steps 1406 µs (reverse) / 1598 µs (forward) |
| Steering | Surpass S0600P digital servo | **PCA9685 CH0**. 1054 µs right, 1500 µs center, 1932 µs left |
| PCA9685 power (V+) | ESC BEC, ~5.8 V measured | — |

Every stop requests neutral and then **FULL OFF** (PWM disabled). This is not a brake: the car still coasts.

## Other

| Item | Connection |
|---|---|
| HC-06 Bluetooth (*BT Car Controller* app) | UART0 `/dev/ttyAMA0` (GPIO14 TX, pin 8 / GPIO15 RX, pin 10), 115200 8N1 |
| Passive buzzer | BCM20 (pin 38), powered at 3.3 V |
| FIT0992 UPS | BCM16 (charging state) and BCM6 (power loss) |
| Power battery | 2S LiPo 7.4 V, 3600 mAh, 45C |
| Main Wi-Fi | `wlan0` (built-in) |
| Maintenance hotspot | `wlan1`, USB Realtek adapter, network `SignUrbNav-Manutencao`, IP `10.42.0.1` |

## Raspberry Pi pins in use

| Physical pin | BCM | Use |
|---:|---:|---|
| 3 / 5 | 2 / 3 | I²C-1 SDA/SCL: PCA9685, BNO055 |
| 8 / 10 | 14 / 15 | UART0: HC-06 |
| 11 | 17 | Hall (odometry) |
| 35 | 19 | Outer IR |
| 37 | 26 | Inner IR |
| 38 | 20 | Buzzer |
| 36 | 16 | UPS: charging |
| 31 | 6 | UPS: power loss |

Raspberry Pi GPIOs are **3.3 V**. Measure every sensor output before connecting it and make sure it never exceeds 3.3 V.

## Related system files

Copied from the car into [`sistema/`](../sistema/):

| File | Location on the car | Purpose |
|---|---|---|
| `boot-config.txt` | `/boot/firmware/config.txt` | I²C, UART, display |
| `99-signurbnav-realsense.rules` | `/etc/udev/rules.d/` | Access permissions for the RealSense cameras |
| `labwc-autostart` | `~/.config/labwc/autostart` | Sets up the screen and opens the panel at boot |
| `configure_touch_display.py` | `~/.local/bin/` | Touchscreen orientation and scale |
| `signurbnav-network-recover*` | `/etc/systemd/system/`, `/usr/local/sbin/`, `/etc/default/` | Every 15 s, reconnects the main Wi-Fi if it dropped |

## Manuals

In [`docs/hardware/manuals/`](hardware/manuals/): BNO055 datasheet (Bosch) and the motor/ESC combo guide.
