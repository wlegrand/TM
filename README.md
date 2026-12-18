
# 3D LiDAR Mapping System

Maturité thesis (travail de maturité) in embedded computing, Gymnase de Nyon, 2025.
Authors: William Legrand and Vlad Dragan.

Several battery-powered LiDAR units scan a room and stream their measurements over Wi-Fi to a central server, which aligns the scans from the different units and displays the reconstructed scene.

## How it works

Each scanning unit is built around a Raspberry Pi Pico W running MicroPython:

- a TF-Luna LiDAR range sensor read over I2C,
- a stepper motor for the horizontal angle (2048 steps per turn, about 0.18° per step) and a servo for the vertical angle,
- a small SSD1306 OLED screen showing status and battery level,
- a 3S UPS battery pack monitored through an INA219.

A Raspberry Pi 5 runs the server (Python, NumPy, Matplotlib). It accepts the units over TCP, sends scan commands to all of them at once, receives the points as they are measured, and plots them live in 2D or 3D.

```
 Pico W unit 1 ─┐
 Pico W unit 2 ─┼── Wi-Fi / TCP (port 8008) ──> Raspberry Pi 5 server + GUI
 Pico W unit n ─┘
```

## Aligning scans from different units

Each unit measures distances in its own frame, so two scans of the same room are shifted and rotated relative to each other. The server offers three ways to bring them into one frame:

- **Manual**: uses the position and orientation entered for each unit.
- **Translation only**: matches the centroids of the two scanned outlines. The centroid is weighted by arc length so that it does not depend on how densely each wall was sampled.
- **Rotation and translation**: each outline is re-expressed as a radius profile r(φ) around its centroid on a uniform angular grid. The rotation is the circular shift that minimises the squared difference between the two profiles, and the translation then follows from the centroids of the rotated scans.

## Communication protocol

On connection a unit sends `LiDAR<id>` and receives its ID as a 4-byte integer. After that, messages are fixed-size binary structs:
| Direction | Format | Fields |
|---|---|---|
| Server to unit | `iffiffi` | command, θ min, θ max, number of θ steps, φ min, φ max, number of φ steps |
| Unit to server | `ifff` | command, φ, θ, distance in cm |

Command `101` requests a 2D scan and `102` a 3D scan.

Each unit also runs a small web server on port 80 that can perform a 360° scan on its own and return it as an SVG plot, which is useful for testing a unit without the server.

## Simulation mode

The server can run without any hardware. `SimLidarData.py` models a room as a polygon and computes the distance a LiDAR at a given position would measure in each direction (ray and wall intersection with Shapely). Simulated units can be added from the GUI, which made it possible to develop and test the alignment before the hardware was reliable.

## Repository layout

```
RPI_pico/            MicroPython code for a scanning unit
  main.py            start-up, Wi-Fi, web server, TCP client, command loop
  func_tcp.py        2D and 3D scan routines
  TFLuna.py          TF-Luna driver (I2C)
  PowerMan.py        battery level from the UPS
  WebFunctions.py    on-board web server and SVG plot
  display.py         OLED status display
  stepper.py, Servo.py, ssd1306.py   third-party drivers (see Credits)

PI_5/                Server code for the Raspberry Pi 5
  main_RadarServ.py  entry point, command handling, alignment
  ServerTCP.py       threaded TCP server
  LiDAR.py           per-unit data and coordinate transforms
  RadarGui2.py       Matplotlib GUI
  SimLidarData.py    room simulator
```

## Running it

Server (Raspberry Pi 5 or any computer with Python 3):

```
pip install numpy matplotlib shapely
cd PI_5
python main_RadarServ.py
```

Scanning unit: copy the contents of `RPI_pico/` to a Pico W running MicroPython, then set `ssid`, `password`, `server` and `myID` at the top of `main.py`. Pin assignments are listed in the same place.

To try it without hardware, start the server, click "Sim New Lidar" once or more, then "Sim Scan" and one of the "Align" buttons.

## Credits

- `stepper.py` and `Servo.py` are adapted from Random Nerd Tutorials (Rui and Sara Santos); the stepper class is forked from larsks/micropython-stepper-motor.
- `ssd1306.py` is the MicroPython SSD1306 OLED driver by Adafruit.
- `TFLuna.py` follows the Waveshare TF-Luna documentation.
