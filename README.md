# Heinrich — complete mock setup

This is the standalone software version of our Roomba project. The Python GUI
finds a route, a Python connector sends commands to C++, and the C++ state machine
runs simulated wheels and estimates a pose. Everything can run on one Linux
computer with no robot attached.

The hardware backends, pin maps, PWM control, motor diagnostics, and physical
CCW calibration are left out of this copy. All replies say `"backend":"mock"`.
The geometry matches our robot, but the encoder feedback is generated in code.

## Get it running

Use Linux, Raspberry Pi OS/Debian, or Ubuntu in WSL. C++ uses POSIX `poll` and
`read`, so native Windows is not supported by this build. Python 3.10+ and a
C++11 compiler are needed. The connector and tests use only Python's standard
library; the browser GUI also needs NiceGUI.

Extract `Roomba_Mock_Complete.zip` into its own folder. **Do not extract this over
the working robot project.** Open a terminal in the extracted `roomba_mock` root,
where the Makefile is.

On Debian/Ubuntu, install the tools if needed:

```bash
sudo apt update
sudo apt install build-essential python3 python3-venv python3-pip
```

Build C++ and run the headless tests:

```bash
make
make test
make demo
```

Then install the GUI package in a virtual environment:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python python/WebGUI.py
```

Open **http://127.0.0.1:8080** in a browser. No `sudo` is needed for the program.
Keep the terminal running; Ctrl+C shuts down the server and its C++ subprocess.
For later starts, activate `.venv` again and run `make gui`.

For a Pi viewed from another computer on the same trusted network:

```bash
source .venv/bin/activate
ROOMBA_HOST=0.0.0.0 python python/WebGUI.py
```

Open `http://PI_IP:8080` from that computer. This demo has one shared course and
no login, so use one operator and keep it on a trusted network. The default
127.0.0.1 setting only accepts connections on the machine running the GUI.

## Try a route

1. Click **Place obstacles** and click or drag to mark blocked cells.
2. Click **Set stop**, then choose a free destination cell.
3. Click **1. Calculate route**, **2. Upload route**, then **3. Run route**.
4. Leave **Return to start after stop** checked for an out-and-back trip. It
   finishes facing east. Uncheck it for a one-way trip.
5. Use **Stop route** to interrupt. Before another trip, click
   **Reset simulation to START / east**, calculate/upload as needed, and run.

START is the bottom-left cell `(0,0)`, initially facing east. x grows right and
y grows up. The dark circle shows the **last completed cell**, not the continuous
C++ odometry estimate. Editing the course invalidates the prepared route.
"Upload" prepares a Python command list; the GUI sends each step only when the
previous one completes. It does not send a whole route to C++ at once.

## What is in here

| File | What it does |
| --- | --- |
| `python/WebGUI.py` | NiceGUI layout, grid, buttons, and timer |
| `python/course.py` | Route execution and nonblocking ticket polling |
| `python/pathfinding.py` | Four-neighbor BFS and path-to-command conversion |
| `python/robot_client.py` | Persistent subprocess, command writes, reply reader, tickets |
| `python/demo.py` | Small command-line connector demo, including STOP |
| `cpp/src/main.cpp` | Reads command lines while continuing simulation ticks |
| `cpp/include/motion.hpp` | Config, state, counters, and Motion interface |
| `cpp/src/motion.cpp` | Parser, state transitions, simulated feedback, odometry, faults |
| `config/mock.conf` | Geometry, fake encoder speed, and fault thresholds |
| `tests/` | Parser/transport, motion, fault, route-ordering, and BFS checks |
| `Makefile` | Build, test, demo, GUI, and clean commands |

This README is the deployment and protocol reference for the whole mock copy.

## Python talks to C++

`RobotClient` launches `build/motion_api` **once**, with stdin and stdout connected
to pipes. The process keeps its pose and wheel counts across commands. Requests
are plain text, one line each. Responses are one JSON object per line.

For example, Python writes `7 MOVE 1\n`. C++ first replies with request 7's
`accepted` response and later sends its `completed` response. A reader thread
matches each reply's `id` to a `Ticket`. Replies can arrive while Python is doing
other work. Debug output belongs on stderr so it does not break the JSON pipe.

From the project root, this is a complete connector example:

```bash
PYTHONPATH=python python3 - <<'PY'
from robot_client import RobotClient

with RobotClient() as robot:
    robot.arm().wait()
    print(robot.move(1).wait())
    print(robot.turn('CCW').wait())
    print(robot.move(1).wait())
    print(robot.get_state().wait()['pose'])
PY
```

A script can call `ticket.wait()`. The GUI instead checks `ticket.done` on its
timer, and only calls `wait(0)` after completion. That keeps the page responsive.
`accepted` is not completion. A timeout in Python's `wait()` does not cancel the
C++ move; send `robot.stop()` to request cancellation.

The GUI uses ARM before each route. For compatibility with the original mock,
ARM is a tracked handshake, **not a required gate on MOVE/TURN** in this copy.
STOP, CLEAR_FAULT, RESET_POSE, and faults clear the armed flag.

## Command reference

You can also talk to the executable yourself:

```bash
./build/motion_api --backend mock --config config/mock.conf
```

Type one command at a time, pressing Enter after each. Wait for a movement's
`completed` reply before typing another movement. IDs must be positive integers
and strictly increase within a process. Commands are case-sensitive.

| Example line | Meaning |
| --- | --- |
| `1 GET_STATE` | Read state, counts, targets, and simulated pose |
| `2 ARM` | Acknowledge arming if idle and no fault is latched |
| `3 MOVE 1` | Move one grid unit forward |
| `4 MOVE -1` | Move one unit backward |
| `5 TURN CCW 1` | Turn counterclockwise 90 degrees |
| `6 TURN CW 2` | Turn clockwise 180 degrees |
| `7 STOP` | Cancel active motion; preserve any latched fault |
| `8 CLEAR_FAULT` | Clear a fault if idle and neither mock wheel is dropped |
| `9 RESET_POSE` | Set simulated pose to `(0,0,0)`; keep cumulative counts |
| `10 MOCK WD L 1` | Inject left wheel drop immediately |
| `11 MOCK WD L 0` | Remove left wheel drop; fault still needs clearing |
| `12 MOCK STALL R 1` | Freeze right wheel feedback during movement |
| `13 MOCK STALL R 0` | Restore right wheel feedback |
| `14 MOCK RATE R 50` | Set right feedback speed to 50% of configured rate |
| `15 MOCK RATE R 100` | Restore normal right feedback speed |

MOVE accepts integer units from -20 through 20. TURN accepts CW/CCW and 1 through
4 quarter turns. WD/STALL values are 0 or 1; RATE is an integer percent from 1
to 200. Use L or R for either wheel. `MOVE 0` is a valid immediate completion.

Movement statuses are `accepted`, then `completed`, `failed`, or `cancelled`.
Bad requests get `rejected`. Immediate commands usually reply `completed`.
Malformed IDs reply with ID 0; the Python connector treats an unexpected ID as a
transport error. It validates its own requests before sending them.

## State machine and mock feedback

The three motion states are IDLE, MOVING, and FAULT; armed is a separate flag.

| Current state / event | Result |
| --- | --- |
| IDLE + valid MOVE/TURN | Save starting counts and targets, enter MOVING |
| MOVING + both targets reached | Complete active ticket, return to IDLE |
| MOVING + another MOVE/TURN | Reject new request as busy; original continues |
| MOVING + STOP | Cancel original ticket, acknowledge STOP, return to IDLE |
| Any state + injected wheel drop | Latch wheel_drop, fail active movement if any |
| MOVING + stall/mismatch/timeout | Latch fault, fail active movement |
| FAULT + MOVE/TURN/ARM | Reject while fault stays latched |
| FAULT + STOP | Acknowledge STOP and remain in FAULT |
| FAULT + CLEAR_FAULT, both WD false | Clear fault and return to IDLE |
| IDLE + RESET_POSE | Reset x/y/heading, keep wheel counts |

Each main-loop tick adds `ticks_per_second * rate * dt` fake edges to an active
wheel. It keeps fractional edges between ticks, assigns the commanded direction,
and caps progress at that wheel's target. There is no randomness. Wheel-drop,
stall, and unequal rates only happen if injected. Fault recovery does not undo
STALL or RATE injections: restore those explicitly before trying another move.

Counts are signed and cumulative. Targets are signed counts **relative to the
start of the latest movement**. `count - start` is compared with that target.
With the supplied geometry MOVE 1 targets about 367 counts per wheel, and a
quarter turn targets about 203 with opposite wheel signs. Rounding means the
odometry can differ slightly from exact grid coordinates and exact 90 degrees.

Forward distance is the average wheel travel; heading change is right travel
minus left travel divided by the track width. Heading 0 is east; positive angles
are counterclockwise. C++ reports metres and radians. GUI grid positions are
integer cells. The wheel simulation does not model inertia, slipping, electrical
power, collisions, or PWM. Obstacles constrain BFS; C++ does not receive the grid.

At the default rate a one-cell move takes about 0.37 s. Adjust
`ticks_per_second` for a faster/slower simulation. `timeout_s` is a whole-command
time limit, `stall_s` is time without an edge on an unfinished wheel, and
`mismatch_fraction` bounds the difference between the wheels' completion
fractions after the first 0.3 s. A long move at a very low rate can time out.
Restart the GUI/API after changing the config; it is read once at startup.

## Try a fault

Run this in another terminal with the GUI stopped. It starts its own controller;
its injections do not affect a controller already running in the GUI.

```bash
PYTHONPATH=python python3 - <<'PY'
from robot_client import RobotClient, MotionError

with RobotClient() as robot:
    move = robot.move(20)
    robot.mock('WD', 'L', 1).wait()
    try:
        move.wait()
    except MotionError as error:
        print('Expected failure:', error.response['error'])

    robot.mock('WD', 'L', 0).wait()
    robot.clear_fault().wait()
    robot.arm().wait()
    print('Recovered:', robot.move(1).wait()['status'])
PY
```

For a stall, inject `STALL R 1`, start `MOVE 20`, wait for the failure, restore
`STALL R 0`, then clear the fault. The test suite also checks mismatches,
timeouts, process exit, fragmented input, STOP, and an out-and-back route.

## If it does not start

- **Executable missing:** run `make` in this folder. Rebuild here instead of
  copying a binary from the Pi; the archive deliberately contains source only.
- **No module named nicegui:** activate `.venv` and install `requirements.txt`.
- **Address already in use:** stop the other GUI or set `ROOMBA_PORT=8081`.
- **C++ cannot open config:** launch from the project root or pass an absolute
  `--config` path. Python's default executable/config paths resolve from its files.
- **Custom locations:** set `ROOMBA_EXE` and `ROOMBA_CONFIG` before starting the GUI.
  Older hardware environment flags are not used by this mock copy.
- **Route cannot run after STOP/one-way trip:** reset simulation to START/east,
  calculate/upload, and run again. Clear does not reset the simulated pose.
- **A fault keeps recurring:** remove mock WD/STALL injections and restore RATE
  to 100 before clearing the fault, or restart for a fresh controller.

## Verification for this copy

The C++ build uses `-std=c++11 -Wall -Wextra -Wpedantic`.
`make test` runs 26 automated checks with no GUI dependency, including a real
Python-subprocess-to-C++ out-and-back route. NiceGUI 3.19.0 was also checked for server startup and an HTTP 200 response
containing the expected page controls. Browser click interaction was not checked
in this environment; the route logic is covered by the headless integration test.
The NiceGUI dependency range is in `requirements.txt`.
