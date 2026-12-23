# Operation

How to power on, access and run programs on the car, and how to keep the car and this repository in sync.

## Power on

When the Raspberry Pi boots, the graphical session (Labwc) sets up the touchscreen and opens the **test panel** (`programas/painel_testes.py`) automatically. The panel shows one button per `*_teste.py`; **hold a button for 1 s** to open it. At the top it shows the status of the main Wi-Fi, the hotspot and Tailscale, plus the SSH address.

The panel runs one program at a time. Close the current program before opening another that uses the same devices (PCA9685, cameras, GPIO, UART).

## SSH access

User `alesana`, hostname `supermarx`. Try in this order:

| Route | Command | When it works |
|---|---|---|
| Car hotspot | `ssh alesana@10.42.0.1` | PC connected to the `SignUrbNav-Manutencao` Wi-Fi |
| Local network | `ssh alesana@172.16.30.102` | PC and car on the same network (`embarcados-IoT`) |
| Tailscale | `ssh alesana@100.117.86.10` | From anywhere, with Tailscale running on the PC |

Access uses SSH keys. No password is stored in the project.

If the main Wi-Fi drops, the `signurbnav-network-recover` service tries to reconnect every 15 s (see [hardware.md](hardware.md#related-system-files)).

## Running a program

From the panel, hold the button. From a terminal (SSH with a display, or directly on the car):

```bash
cd ~/Desktop/programas/testes
python3 master_teste.py
```

Rules for every program that moves the car:

- Opening a program does **not** move anything. Motion only starts after you **hold START (or ARMAR) for 2 s and release**.
- **PARAR** (stop), or closing the window, puts the throttle in neutral and disables PWM (FULL OFF). The car still coasts.
- A program refuses to arm if another one is already controlling the motors.
- Test in a clear area and keep a physical way to stop the car within reach.

## Running on a PC (simulation)

Every program accepts `-simulacao` and runs on Windows or Linux without any hardware. Windows show a red *SIMULAÇÃO LOCAL* banner.

```powershell
py -m pip install -r programas/requirements-simulacao.txt
```

```powershell
cd programas/testes; py ../painel_testes.py -simulacao
```

Files generated during simulation go to `resultados/simulacao/`, which is ignored by Git. Details in [programas/SIMULACAO_LOCAL.md](../programas/SIMULACAO_LOCAL.md) (Portuguese).

## Deploying a change to the car

The version that counts is always **the one on the car**. Before replacing a file:

1. Compare the car's file with yours. If it differs from what you expected, someone changed it directly on the car: understand the difference before overwriting.
   ```powershell
   ssh alesana@100.117.86.10 "sha256sum ~/Desktop/programas/testes/master_teste.py"
   ```
2. Back it up on the car:
   ```powershell
   $d = Get-Date -Format yyyyMMdd_HHmm; ssh alesana@100.117.86.10 "mkdir -p ~/Desktop/programas/backups/$d && cp ~/Desktop/programas/testes/master_teste.py ~/Desktop/programas/backups/$d/"
   ```
3. Copy the file and check that the hash on the car matches the PC:
   ```powershell
   scp programas/testes/master_teste.py alesana@100.117.86.10:Desktop/programas/testes/
   ```
   ```powershell
   Get-FileHash programas/testes/master_teste.py; ssh alesana@100.117.86.10 "sha256sum ~/Desktop/programas/testes/master_teste.py"
   ```
4. Close and reopen the program on the panel to load the new version.
5. Bring the change into this repository (next section) and commit.

## Update this repository from the car

To make `programas/` match the car again:

```powershell
ssh alesana@100.117.86.10 "cd ~/Desktop && tar czf /tmp/programas.tgz --exclude=__pycache__ --exclude=.cache --exclude=biblioteca --exclude=dependencias --exclude=backups --exclude=versoes --exclude='staging_*' --exclude=.lgd-nfy0 programas"
```

```powershell
scp alesana@100.117.86.10:/tmp/programas.tgz $env:TEMP\programas.tgz
```

```powershell
Remove-Item -Recurse -Force programas; tar xzf $env:TEMP\programas.tgz
```

```powershell
git add -A programas; git status
```

Review `git status` / `git diff` and commit with a message describing what changed on the car. Files in `programas/` are stored **without line-ending conversion** (see `.gitattributes`), so they stay identical to the car's.

## Shutting down

Close any open programs, then:

```bash
sudo shutdown -h now
```

Wait for the Raspberry Pi's green LED to stop blinking before cutting power.
