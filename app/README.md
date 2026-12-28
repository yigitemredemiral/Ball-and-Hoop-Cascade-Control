# BallHoopLab

The PC program for the EE407 Ball and Hoop experiment. Students only use this program; they never write code.

It does four things:
- tracks the black ball with the webcam and sends its angle to the STM32 (about 30 times a second)
- sends the controller settings to the STM32 (all controllers run on the STM32)
- runs each test of the experiment sheet automatically (A1 to E1)
- computes the results, draws the figures and saves CSV, PNG and PDF files in `Documents/BallHoopLab/<date>`

## Running

```powershell
pip install -r requirements.txt
python ballhoop_lab.py
```

Choose **Simulation (no hardware)** in the port list to try every test without the setup.

## Packaging for the lab PC (no Python needed there)

```powershell
pip install pyinstaller
pyinstaller --noconfirm --windowed --name BallHoopLab ballhoop_lab.py
```

The program is in `dist/BallHoopLab/BallHoopLab.exe`; copy the whole `BallHoopLab` folder (or `BallHoopLab.zip`) to the lab PC.

To check an installation without the setup, run `BallHoopLab.exe --selftest`. It runs test D1 (C2 + predictor) on the simulated setup, closes by itself after about 20 s and writes `selftest.txt` in `Documents/BallHoopLab/<date>`. The settling time should be about 1.1 s.

## Files

| File | Content |
|---|---|
| `ballhoop_lab.py` | window, test scripts |
| `device.py` | serial link (FTDI, 460800 baud) and the simulated setup |
| `vision.py` | camera, ball tracker, simulated camera |
| `analysis.py` | metrics and figures for each test |

The serial protocol is in `../firmware/PROTOCOL.md`.

## Student calculations (v2)
B1 lists the steady-state speeds and time constants, B2 lists the oscillation peaks; the students compute
K_m, omega_n and zeta themselves and the LQR gains in MATLAB. "Check my values" compares their numbers with the
program's own fit (K_m 10 %, omega_n 3 %, zeta 25 %, LQR gains 5 %). Selecting two E1 runs and pressing
"Compare selected runs" overlays the delay sweeps. Default inner loop: Kp 0.083, Ti 0.07 s, ff 0.048.
