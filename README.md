# Rift Runner

A cockpit-view vector-graphics space shooter for the **TENSTAR TS-ESP32-S3** (Adafruit Feather
ESP32-S3 TFT clone: 240×135 ST7789 + QMI8658C IMU). Hold the board like a handheld console,
**USB connector on the left**, and **tilt it to fly**.

![Title](docs/title.png)

| Gates: fly through the window | Half walls and pylons |
|---|---|
| ![Gate](docs/gate.png) | ![Half wall](docs/halfwall.png) |
| **Bridges and Hornets** | **Level complete** |
| ![Bridge and a Hornet going down](docs/hornet.png) | ![Level complete fireworks](docs/levelup.png) |

You fly from the cockpit: canopy pillars, a dashboard with shields, score and a radar scope
(green = fighters, orange = bolts, yellow = turrets, red = obstacles, magenta = the vent).
The `master` branch has the earlier version without the cockpit, *Star Rift*.

*Frames captured from the device over USB serial (`tools/screenshot.py`).*

## Build and flash

```sh
pio run -t upload
```

`platformio.ini` uses `COM13`; change `upload_port` / `monitor_port` for your board.

## Controls

- **Tilt**: bank left/right to slide sideways, tip the top edge away from you to dive and towards
  you to climb. The ship and the crosshair follow the tilt angle directly (±14° = full deflection).
  The way you're holding the board when you start a game becomes the centre.
- **FIRE**: the **BOOT** button, or an **external pushbutton** wired between **GPIO 5** and **GND**
  (no resistor needed, the internal pull-up is used). Hold to auto-fire. To use another pin, change
  `-DPIN_FIRE_EXT=5` in `platformio.ini`; `-1` turns it off. If the pin reads low the whole time
  at boot, it's ignored so a shorted pin can't cause endless firing.

## The game

The whole game is a run down a narrow channel cut into the Citadel. You can't leave it: the
walls and floor box you in, and some stretches are roofed over.

- **Bridges** cross the channel low or high: hop over the low ones, duck under the high ones.
- **Pylons** (go around), **gates** (fly through the window) and **half walls** (use the open side).
- **Hornet fighters** drop in ahead of you, weave and fire spinning snowflake bolts. Turrets on the
  rim fire down too. Shoot the bolts or move out of their path, since they fly to where you *were*.
- The **RANGE** readout counts down to the reactor vent in the channel floor. Shoot it as it comes
  up (follow the chevrons). If you miss, you come around for another run.

Destroying the vent completes the level: fireworks, a bonus and one shield back, then the next
level is a longer, faster run with more obstacles. Level 1 is deliberately slow, has no gates or
rim turrets and only one Hornet at a time, so you can learn the controls. Gates appear from level 2,
turrets and more Hornets join as you go, and the speed tops out at level 11. You start with
6 shields, and any hit costs one.

Serial (115200): `p` print tilt, `z` re-centre, `x` / `y` invert roll / pitch (saved), `a` autopilot,
`b` FIRE, `n` skip phase, `S` screenshot.

```sh
python tools/screenshot.py COM13 shot.png        # optional 3rd arg: commands to send first
```

## How it works

- Same engine as Gyro Pong: game logic at a fixed 120 steps/s, 60 fps rendering into one of two
  framebuffers while the other streams to the LCD over 80 MHz SPI DMA (~3–8 ms to draw a frame).
- Everything is drawn as anti-aliased (Xiaolin Wu) lines **added** onto a black screen with
  saturation, so lines that cross or overlap get brighter, like on a vector CRT. Important things
  (bolts, obstacles, lasers, titles) also get a soft 1-pixel glow, and distant lines are dimmer.
- Hidden-line removal: the channel walls, floor and roofed stretches are solid, and everything in
  the channel is drawn far to near. Each solid thing (bridges, pylons, walls, gates, fighters,
  turrets) first fills its camera-facing faces with black, which erases whatever is behind it,
  then draws only the edges of those faces. You can't see through obstacles, and you can tell
  which side of a bridge is the gap.
- Simple 3D pipeline: camera at the ship looking down +z, near-plane clipping, screen clipping,
  and a slight bank when you move sideways. The text uses a stroke font, so it's vector too. The dashboard area is blanked before the
  instruments are drawn, so the world doesn't show through it.
- The IMU task (core 0) reads the accelerometer at 500 Hz and works out roll (screen x axis below
  horizontal) and pitch (screen y axis below horizontal) from the gravity vector. Each one is
  smoothed with a One-Euro filter. Tune with `TILT_FULL`, `EURO_MINCUT`, `EURO_BETA`.
- Screen-axis calibration is read from the `sand` namespace written by the tilt-toys builds,
  if present (same as Gyro Pong).
