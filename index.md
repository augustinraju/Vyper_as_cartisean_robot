# Vyper Repository Index

Consult this file before any read or edit in this repository. It maps the project layout to the files you are most likely to need. Details of the hardware, pin wiring and firmware changes are in [AGENTS.md](AGENTS.md).

## Top-level areas
- `Marlin/`: firmware source (Marlin 2.x fork, `vyper` branch).
- `Controller/`: Python tkinter host GUI for driving the printer over serial.
- `RoboCup/`: PyBullet simulation and planner (`RoboCup/Simulation/`, `RoboCup/Planner/`).
- `buildroot/`: PlatformIO board and variant files copied into the framework at build time.
- `docker/`, `docs/`, `config/`, `data/www/`: Marlin support material.
- `platformio.ini`: build environments (`[env:ac_tri_f1]` is the target).
- `AGENTS.md`: project notes, hardware facts, firmware change log, open items.

## Firmware: key files (`Marlin/`)
- `Marlin/Configuration.h`: motherboard, extruder count, temperature sensors, endstops, motion tuning, axis limits, home positions, leveling and safety features.
- `Marlin/Configuration_adv.h`: `X_DUAL_STEPPER_DRIVERS`, `INVERT_X2_VS_X_DIR`, gripper geometry (`X_GRIPPER_HOME_GAP`, `X_GRIPPER_MIN_GAP`), `X2_*` / `Z2_*` pin mapping, Z multi-endstops.
- `Marlin/src/pins/stm32f1/pins_AC_TRI_F1_V1.h`: board pin map (endstop pins, `Z2_MIN_PIN`).
- `Marlin/src/gcode/control/M606.cpp`: X motor selection, X2 homing, gripper modes.
- `Marlin/src/gcode/control/M607.cpp`: rotary base home sensor (KY-024 on PC6): `M607` state, `M607 H` homing.
- `Marlin/src/gcode/calibrate/G28.cpp`: homing (X1 to min, then X2 to max).
- `Marlin/src/gcode/geometry/G92.cpp`: G92 with dual X behaviour.
- `Marlin/src/gcode/host/M114.cpp`: position report (`X1:` / `X2:`).
- `Marlin/src/module/stepper.cpp` / `stepper.h`: step/direction logic, per-motor X counters, X motor locks.
- `Marlin/src/module/motion.cpp` / `motion.h`: X soft limits (`dual_x_motion_limits()`).
- `Marlin/src/module/endstops.cpp`: endstop tests tied to the active X motor.
- `Marlin/src/module/settings.cpp` / `settings.h`: EEPROM settings (`EEPROM_VERSION`).
- `Marlin/src/lcd/extui/lib/anycubic_dgus/dgus_tft.cpp`, `Marlin/src/lcd/extui/ui_api.cpp`: DGUS touchscreen UI.

## Build support (`buildroot/`)
- `buildroot/share/PlatformIO/boards/ac_tri_f103re.json`: board definition.
- `buildroot/share/PlatformIO/variants/AC_TRI_F103RE/`: variant files (`variant.cpp/.h`, `PeripheralPins.c`, `PinNamesVar.h`, `hal_conf_custom.h`, `ldscript.ld`).
- `buildroot/share/PlatformIO/scripts/generic_create_variant.py`: copies the board and variant into the framework.

## Host GUI (`Controller/`)
- `Controller/printer_control_gui.py`: entry point (tkinter).
- `Controller/vyper_host/config.py`: constants.
- `Controller/vyper_host/protocol.py`: framing and parsing.
- `Controller/vyper_host/connection.py`: `PrinterConnection`.
- `Controller/vyper_host/commands.py`: G-code sequences (usable without the GUI).
- `Controller/vyper_host/widgets.py`: Tk panels.
- `Controller/vyper_host/app.py`: `App`.

## Simulation and planning (`RoboCup/`)
- `RoboCup/Simulation/vyper.urdf`: simplified printer model.
- `RoboCup/Simulation/run_gui.py`: PyBullet GUI.
- `RoboCup/Simulation/plan_gripper_move.py`: collision-free gripper moves.
- `RoboCup/Planner/path_planner.py`: empty placeholder.

## Maintenance
- Keep this index current: when a file or directory is added, removed or renamed, update the matching entry here in the same change.
