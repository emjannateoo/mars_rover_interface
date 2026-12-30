# Mars Rover Interface

A desktop controller for a four-wheel Mecanum rover. A camera feeds live video to a Python application, which detects a person, estimates their bearing and distance, and sends speed and steering commands to an ESP32. The interface displays the camera feed and wheel encoder readings.

This team robotics project was tested on a physical rover. The desktop interface is in French.

## How the rover follows a person

1. OpenCV captures video on the computer. A separate thread runs YOLOv8n inference.
2. The controller selects the largest eligible detection. The standard model accepts people and mobile phones. A closer phone or a second person can therefore change the target.
3. The bounding box center gives the steering direction. Its height and an assumed object size give an approximate distance. The controller smooths the angle and reduces forward speed as the rover approaches.
4. The desktop application sends velocity commands over serial at 115200 baud. ESP32 firmware drives the four wheels and returns telemetry.

The controller uses a 0.90 m target distance for a person and a 0.5 s timeout when detections disappear. These are configuration values, not measured accuracy or a guarantee of stopping distance. The software does not recognize individual people.

## Desktop setup

Use Python 3.11 or later. From the repository root in Windows PowerShell:

```powershell
python -m venv .venv
./.venv/Scripts/python.exe -m pip install -r requirements.txt
```

Place a trusted copy of **yolov8n.pt** next to **rover_interface.py**. Model weights are excluded from this repository. For the original project, copy the file from the local project archive. Alternatively, obtain the standard weights through [Ultralytics](https://docs.ultralytics.com/models/yolov8/). The optional custom model is not required.

```powershell
./.venv/Scripts/python.exe rover_interface.py
```

The default camera index is 0. Set the environment variable ROVER_SERIAL_PORT before launch to specify a serial device, for example COM5. Start with the rover disconnected to check the camera feed. Before enabling motion, verify the wiring, direction of each wheel, camera calibration and stop controls on a supported chassis with the wheels clear of the ground.

## ESP32 firmware

Open this folder as a PlatformIO project. The board configuration and library dependencies are in **platformio.ini**. Check all pin assignments and chassis constants in **src/main.cpp** against your own hardware.

For local Wi-Fi configuration, copy **src/wifi_local.h.example** to **src/wifi_local.h** and edit only the local copy. Keep that file and compiled firmware out of the repository. The controller uses a serial connection for the desktop app.

```sh
pio run -e esp32dev
```

The firmware starts in FlySky mode. The desktop application requests serial control with the command `mode radio`. The velocity format is `v vx vy omega`. The firmware interprets decimal and integer inputs differently. See `handleSerial` before changing the command format.

## Project files

| File | Purpose |
| --- | --- |
| rover_interface.py | PyQt5 interface, camera capture, YOLO inference and control logic |
| src/main.cpp | Motor control, encoders, sensors and serial telemetry |
| platformio.ini | ESP32 build configuration |
| docs/partie_yolo_ia.tex | French LaTeX report section on vision and control |

