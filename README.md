# Cascade Control of a Ball and Hoop

EE407 Process Control term project, METU, Fall 2026, Group 15.
Oğuz Kaan Doğru, Göktuğhan Efe Ekinci, Yiğit Emre Demiral

![Setup](report/kaskad/figs/setup_photo.jpg)

A steel ball rolls inside a hoop that a DC motor turns. The controller damps the ball at the bottom of the hoop.

- **Slave loop:** hoop speed, measured by the encoder, PI controller at 1 kHz on an STM32F103.
- **Master loop:** ball angle, measured by a webcam at 30 pictures per second, P controller with a Smith predictor for the camera delay.

The project is a laboratory experiment for other students. They measure the motor and the ball, design both controllers and compare them on the setup.

## Files

| Path | Content |
|---|---|
| `teslim/Foy.pdf` | experiment sheet with empty answers |
| `teslim/Rapor.pdf` | filled sheet with our results |
| `teslim/Cozumler_asistan.pdf` | solutions for the assistants |
| `lab/` | Cascade Lab, the program of the experiment (Python) |
| `firmware/` | STM32 firmware; `hazir/ballhoop_v15.hex` is the version in use |
| `cad/` | Fusion script and STL files of the printed parts |
| `report/kaskad/` | LaTeX source of the sheet and the report, figure code |
| `olcumler/2026-12-26_kaskad/` | measurements used in the report |
| `app/` | earlier test program, used while building the setup |
| `BOM.md` | parts list |

## Run

Download `CascadeLab.exe` from the [latest release](../../releases/latest). It needs no installation and also has a simulated setup.

From the source, with Python 3.12:

```
pip install numpy scipy matplotlib pillow opencv-python pyserial PySide6 pyqtgraph
python lab/cascade_lab.py
```

The board needs firmware 1.5. Its serial commands are in `firmware/PROTOCOL.md`.

## Figures of the report

```
python report/kaskad/figures.py
```
