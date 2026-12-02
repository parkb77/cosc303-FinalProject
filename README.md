# Heinrich — Roomba Motion Controller

A Raspberry Pi robot controller built around a Roomba chassis, two wheel motors,
encoders, and a TB6612FNG motor driver. Python handles the browser interface and
BFS pathfinding. C++ handles movement, encoder feedback, motor synchronization,
and wheel-drop faults.

The project can run with simulated wheels or control the physical robot. Mock mode
is the default; hardware movement requires explicit startup options.

## Requirements

- Raspberry Pi running Linux with GPIO ABI v2 and the BCM2835 two-channel PWM driver.
  The working system uses a Raspberry Pi 3B+ and Debian 13, aarch64.
- C++11 compiler and Make.
- Python 3.10+; NiceGUI 3 for the browser interface.
- TB6612FNG driver, regulated motor supply, and the wiring below for hardware mode.

The C++ backend uses the Linux GPIO interface directly. It does not need the
libgpiod development library or a Python GPIO package.

## Install and build

Open a terminal in the project root: the folder containing `Makefile`, `cpp`,
`python`, and `config`. Keep existing calibrated configuration files when updating
source code.

On Debian/Raspberry Pi OS:

```bash
sudo apt update
sudo apt install build-essential python3 python3-venv python3-pip

make
make test

python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

`make test` runs the automated checks without connected hardware. Rebuild after
changing C++ source. Restart the controller after changing configuration.

## Wiring

GPIO numbers below use **BCM numbering**. Physical pins refer to the Pi's 40-pin
header. Left and right are from the robot's perspective, facing forward.

| Connection | BCM GPIO | Physical pin |
| --- | --- | --- |
| Driver AIN1 | 17 | 11 |
| Driver AIN2 | 27 | 13 |
| Driver PWMA — hardware PWM0 | 12 | 32 |
| Driver BIN1 | 22 | 15 |
| Driver BIN2 | 23 | 16 |
| Driver PWMB — hardware PWM1 | 13 | 33 |
| Driver STBY | 24 | 18 |
| Left wheel-drop input | 5 | 29 |
| Right wheel-drop input | 6 | 31 |
| **Left encoder input** | **4** | **7** |
| **Right encoder input** | **26** | **37** |

### Power and signal connections

- Power the Pi through its normal micro-USB input using its separate supply.
- Driver **VCC** connects to Pi **3.3 V** (physical pin 1).
- Wheel encoder-board **5 V** connects to Pi **5 V** (physical pin 2 or 4).
- Regulated motor-supply **OUT+** connects to driver **VM**, approximately 4.9–5 V
  in the working setup. Battery power reaches the converter through the fused
  motor-power connection. Do not connect raw battery voltage to VM or the Pi.
- Converter **OUT−**, driver grounds, wheel-board grounds, and Pi GND (physical
  pin 6) share a common ground. No chassis/earth connection is needed.
- Left motor connects across **AO1/AO2**; right motor across **BO1/BO2**. Follow
  the printed labels: some boards place BO2 before BO1 in the pin row.
- Each WD signal has its own **10 kΩ pull-up to Pi 3.3 V**. Connect the WD signal
  junction directly to its assigned GPIO. Supported wheels read LOW; dropped or
  disconnected wheel switches read HIGH.
- STBY has a **10 kΩ pull-down to GND**, with the GPIO connected to STBY directly.
- Each encoder uses a divider: **raw ENC → 100 kΩ → GPIO junction → 100 kΩ → GND**.
  The junction, not raw ENC, connects to the Pi. The working HIGH level is around
  2.3–2.5 V; LOW is around 0 V. Do not add a 3.3 V pull-up to ENC.

The forward motor polarity is handled by the backend. The working harness uses
IN1 LOW / IN2 HIGH for forward drive on both channels.

## Enable hardware PWM

For hardware mode, edit the Pi's active boot configuration, usually
`/boot/firmware/config.txt` (older installations may use `/boot/config.txt`).
Under an effective `[all]` section, configure:

```ini
[all]
dtparam=audio=off
dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4
```

Replace conflicting PWM or analog-audio entries rather than adding duplicate
settings. Shut off motor power before changing wiring or rebooting.

```bash
sudo reboot
```

After reboot:

```bash
ls -l /sys/class/pwm/
pinctrl get 12 13
```

GPIO12 and GPIO13 should be assigned to PWM0/PWM1. The controller locates the
compatible two-channel PWM device automatically; it does not depend on a fixed
`pwmchip` number. Both motor channels use **20 kHz** PWM.

## Configuration

`config/mock.conf` configures the simulation. `config/gpio.conf` configures the
physical robot. Configuration alone does not enable motor control.

The measured geometry used by this project is:

```ini
grid_m = 0.3302
circumference_m = 0.2285
track_m = 0.23256875
left_cpr = 254
right_cpr = 254
```

One grid unit is 33.02 cm. Encoder counts are rising edges per wheel revolution.
A one-unit movement targets approximately 367 counts per wheel.

The latest successful route runs used these base duty settings:

```ini
left_duty = 0.60
right_duty = 0.60
max_duty = 0.60
sync_gain_per_m = 8
sync_max_trim = 0.20
ramp_s = 0.25
```

Some distributed configuration files still contain earlier 0.40/0.45 duties.
Keep the settings calibrated for your robot. Edit each existing key once; the
parser rejects duplicate keys. Duty controls motor drive, not a fixed speed in
metres per second. Synchronization reduces the leading wheel's duty, while the
startup ramp brings both wheels up gradually.

The optional `ccw_turn_scale` setting defaults to `1.0`. It scales CCW turn travel
without changing CW turns or straight movement. Keep the value calibrated for
your robot; this README does not change it.

Other settings include `timeout_s`, `hardware_seconds_per_m`, `stall_s`, and
`mismatch_fraction`. The hardware movement deadline is the base timeout plus the
longest wheel travel in metres multiplied by `hardware_seconds_per_m`.
`ticks_per_second` controls mock feedback only; it never generates GPIO feedback.

## Run the simulation

From the project root:

```bash
.venv/bin/python python/WebGUI.py
```

Open **http://127.0.0.1:8080** on the same machine, or **http://PI_IP:8080** from
another device on the same network. The GUI binds to `0.0.0.0` by default. To keep
it local to the machine, set `ROOMBA_HOST=127.0.0.1` before launching.

The GUI automatically starts the persistent C++ subprocess in mock mode.
For a command-line demonstration:

```bash
make demo
```

## Run the physical robot

Use the corrected source version. Encoder startup diagnostics should report
`Encoder GPIO: left=4, right=26`. Stop other controller or GPIO programs before
starting; one process owns the robot at a time.

From the project root:

```bash
sudo env \
  ROOMBA_BACKEND=gpio \
  ROOMBA_ENCODERS_VERIFIED=1 \
  ROOMBA_ENABLE_MOTORS=1 \
  ROOMBA_EXE="$PWD/build/motion_api" \
  ROOMBA_CONFIG="$PWD/config/gpio.conf" \
  .venv/bin/python python/WebGUI.py
```

The verification flag is an operator assertion that the encoder wiring has been
checked; software cannot verify the wiring just because the flag is present.
Before running a route, place the robot at the grid's START location, facing east,
with both wheels supported normally. Keep the travel area clear and the physical
motor-power disconnect accessible.

The GUI has no authentication. Use a trusted network and one operator/browser page.
Closing the browser does not stop the controller; use **Stop route** or stop the
server with Ctrl+C. Disconnect motor power if a stop cannot be confirmed.

## Use the route planner

1. Select **Place obstacles** and click or drag to mark blocked cells.
2. Select **Set stop** and choose a destination.
3. For hardware mode, click **Confirm START / facing east and reset** after
   physically placing the robot at START, facing east.
4. Click **1. Calculate route**, then **2. Upload route**, then **3. Run route**.
5. Leave **Return to start after stop** checked for an out-and-back trip that
   finishes facing east. Uncheck it for a one-way trip.

START is `(0,0)` at the bottom-left; x increases right and y increases up. BFS
searches four neighbors per cell. Upload prepares the route in Python. During
execution, the GUI waits for ARM acknowledgement, then sends one movement at a
time and waits for its completion before sending the next.

The circle shows the **last completed grid cell**, not continuous odometry.
Blocked cells guide the planner; the robot does not detect those obstacles.
Allow room for the robot's full body, turning sweep, and positioning error.

Use **Stop route** to interrupt execution. An interrupted move makes the physical
position uncertain. Reposition at START/east and confirm reset before rerunning.
Reset changes the reported pose; it does not drive the robot back to START.

## Command interface

The Python connector starts C++ once and exchanges commands over stdin/stdout.
Requests are plain text, one per line, with increasing positive request IDs.
Replies are JSON objects, one per line. Diagnostic messages go to stderr.

For direct hardware control, stop the GUI first and run:

```bash
sudo ./build/motion_api --backend gpio --config config/gpio.conf \
  --encoders-verified --enable-motors
```

For the same interface with simulated wheels:

```bash
./build/motion_api --backend mock --config config/mock.conf
```

| Example request | Action |
| --- | --- |
| `1 GET_STATE` | Read state, wheel counts, faults, duties, and pose |
| `2 CLEAR_FAULT` | Clear a latched fault if wheel-drop inputs are inactive |
| `3 RESET_POSE` | Set reported position and heading to zero while idle |
| `4 ARM` | Allow hardware movement |
| `5 MOVE 1` | Move forward one grid unit |
| `6 TURN CCW 1` | Turn counterclockwise one quarter turn |
| `7 TURN CW 2` | Turn clockwise two quarter turns |
| `8 MOVE -1` | Move backward one grid unit |
| `9 STOP` | Cancel active movement and disarm |

Wait for each movement's `completed` reply before issuing the next movement.
STOP may be sent during movement. MOVE accepts integers from −20 to 20; TURN
accepts CW/CCW and 1–4 quarter turns. Commands are case-sensitive. ARM is required
for physical movement; it is not required by the mock backend.

The controller uses IDLE, MOVING, and FAULT states. A movement first replies
`accepted`, then `completed`, `failed`, or `cancelled`. Invalid or unavailable
commands reply `rejected`. Counts are cumulative; targets are relative to the
start of the current or latest movement. Pose uses metres and radians, with
heading zero pointing east and positive heading counterclockwise.

In Python, `RobotClient.move()` and `.turn()` return tickets. Scripts can call
`ticket.wait()`. The GUI polls `ticket.done` so waiting never blocks its event
loop. A Python wait timeout does not cancel a movement; use STOP to cancel it.

## Faults and recovery

| Fault or symptom | What to check |
| --- | --- |
| `wheel_drop` | Wheel support and WD harness; both inputs must be LOW before clearing |
| `encoder_no_progress` | Wheel motion, encoder power, divider connections, and input mapping |
| `wheel_mismatch` | Unequal wheel travel, an obstruction, mechanical drag, or feedback wiring |
| `movement_timeout` | Movement taking longer than the configured deadline |
| `control_loop_stall` | Controller scheduling delay exceeding its allowed interval |
| `gpio_encoder_event_loss` | Missing encoder events or signal integrity; controller stops |
| GPIO request busy | Another controller or GPIO tool still owns the pins |
| PWM controller missing | Boot overlay, reboot, or conflicting audio/PWM configuration |
| PWM channel already enabled | Existing owner or stale enabled channel; shut motor power off before resolving |
| GUI cannot start API | Build executable, executable/config paths, and hardware permissions |

Faults latch and disarm the robot. Resolve the cause, issue CLEAR_FAULT, then ARM
before another movement. STOP does not clear a fault. If movement was interrupted,
reposition and reset the pose before using a planned route.

Encoder odometry estimates wheel travel, not actual slip or heading. Single-channel
encoder direction comes from the commanded direction. The controller has no
independent hardware watchdog or obstacle sensing. A process/OS hang can leave
hardware PWM active; the physical motor-power disconnect remains necessary.

## Project files

| Path | Purpose |
| --- | --- |
| `cpp/src/main.cpp` | Startup options and nonblocking command loop |
| `cpp/src/motion.cpp` | Parser, movement state machine, synchronization, and odometry |
| `cpp/src/gpio_backend.cpp` | Corrected pin mapping, encoder events, WD inputs, and outputs |
| `cpp/src/pwm.cpp` | Kernel hardware PWM setup and duty control |
| `cpp/include/` | C++ interfaces and configuration defaults |
| `python/WebGUI.py` | Browser interface |
| `python/course.py` | Route workflow and asynchronous execution |
| `python/pathfinding.py` | BFS and path-to-command conversion |
| `python/robot_client.py` | Persistent Python-to-C++ connector and tickets |
| `config/` | Mock and hardware configuration files |
| `tests/` | Automated motion, protocol, route, GPIO, and PWM checks |
| `requirements.txt` | GUI dependencies |

Optional GUI environment variables are `ROOMBA_EXE`, `ROOMBA_CONFIG`,
`ROOMBA_BACKEND`, `ROOMBA_ENCODERS_VERIFIED`, `ROOMBA_ENABLE_MOTORS`, `ROOMBA_HOST`,
and `ROOMBA_PORT`. Their defaults select the mock backend on port 8080.
