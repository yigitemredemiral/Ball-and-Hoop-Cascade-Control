# Cascade Lab

Program of the EE407 ball and hoop experiment. `dist/CascadeLab.exe` runs without an installation; `python cascade_lab.py` runs the source.

| File | Content |
|---|---|
| `cascade_lab.py` | window, pages, test runner |
| `ui.py` | colours, block diagram, graphs |
| `model.py` | test definitions, models, numbers read from a run, design goals (`GOALS`) |
| `link.py`, `vision.py` | control board, camera, ball tracking |
| `plant.py`, `offline.py` | simulated setup and a copy of the firmware logic |
| `export.py` | `results.zip`: separate vector figures (PDF, SVG), tables, data |
| `selftest.py` | goes through the whole experiment on the simulated setup; `CASCADELAB_PART` = 1, 2, 3 runs one part |
| `realrun.py` | goes through the sheet on the real setup and keeps the raw data |

- The board needs firmware 1.5 or later: `../firmware/hazir/ballhoop_v15.hex`.
- `CascadeLab.exe --selftest` writes `selftest.txt` into the folder of `CASCADELAB_DIR`.
- Results are saved in `Documents/CascadeLab`.
- `CascadeLab.exe --resume <folder>` opens an earlier session again, for example after the computer stopped. The setup must be connected again.
- Build: `pyinstaller CascadeLab.spec`
- Page 9, Live trials, is for the assistants: any gain, set point, disturbance, speed filter, speed limit, added delay and picture rate can be changed for one run. No firmware change is needed.
