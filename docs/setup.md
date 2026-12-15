# DraftBot hardware and setup

[Back to DraftBot](../README.md)

Both stepper motors sit on the base. Four moving aluminium links and the fixed span between the motor shafts make up the five-bar linkage. This keeps the motors off the moving arms. Only the pen holder and its small lift servo need to travel with the tip.

![Aluminium linkage lifted off the two motor hubs during assembly](media/linkage.jpg)

## Controller and wiring

![Controller board with the Nano socket, regulator and two stepper drivers underneath](media/electronics.jpg)

The [desktop controller](../gui/main.py) sends a shape and its dimensions over USB serial. The Arduino Nano generates the path, calculates both joint angles and sends step and direction signals to two motor drivers. A separate signal controls the pen servo.

These are the assignments in [pins.h](../pins.h).

| Signal | Left motor | Right motor |
| --- | --- | --- |
| Step | D11 | D7 |
| Direction | D10 | D6 |
| Enable | D9 | D5 |
| Home switch | D12 | A0 |

The servo signal uses **D3**. The sketch uses active-low home switches with internal pull-ups. The [driver code](../stepper.cpp) drives enable low to turn each driver on. Check the driver polarity and switch wiring on your build before homing.

## Before the first drawing

1. Measure the linkage from pivot to pivot. Update [kinematics.h](../kinematics.h) and the matching geometry in [gui/main.py](../gui/main.py) if your dimensions differ. The preview is approximate.
2. Check the driver microstep setting, home references and pen angles against the table below. The servo should lift the tip clear of the paper and lower it without forcing the holder.
3. Open [DraftBot.ino](../DraftBot.ino) in the Arduino IDE with the Servo library installed. Select the board and port, then upload. Close the serial monitor before connecting the desktop controller.
4. Secure the paper, keep the arms clear and send `HOME`. Each motor has 30 seconds to reach its switch. Wait for `OK HOME` before sending a shape. The GUI's **HOME TEST** only sets the angles in software and cannot locate the real arms.

| Setting in this build | Value | Source |
| --- | --- | --- |
| Motor shaft spacing | 42.5 mm | [kinematics.h](../kinematics.h) |
| Motor to elbow | 100 mm | [kinematics.h](../kinematics.h) |
| Elbow to shared joint | 132 mm | [kinematics.h](../kinematics.h) |
| Shared joint to pen | 68 mm | [kinematics.h](../kinematics.h) |
| Home angles from positive X | Left 180°, right 0° | [kinematics.h](../kinematics.h) |
| Motor resolution | 200 full steps per revolution, 8 microsteps per full step | [DraftBot.ino](../DraftBot.ino) |
| Pen servo | Up 150°, down 90°, settling time 400 ms | [DraftBot.ino](../DraftBot.ino) |
| Step delay | Pen up 1,000 µs, pen down 12,000 µs | [stepper.cpp](../stepper.cpp) |

## Serial control

Use **115200 baud** and a newline after each command. The left motor shaft is the origin. Positive X points towards the right shaft and positive Y points into the drawing area.

For a square test, send `HOME` first. After `OK HOME`, send `SHAPE SQUARE 90 130 40`. The controller reports `OK SHAPE SQUARE STARTED`, lifts the pen, moves to the first corner and draws the outline. It lifts the pen again and returns to the home angles before reporting `DONE SHAPE SQUARE`.

| Command | Behaviour |
| --- | --- |
| `PEN UP` or `PEN DOWN` | Changes the pen position while idle. |
| `MOVE 90 130` | Moves the pen tip to X = 90 mm, Y = 130 mm with the current pen state. Send `PEN UP` first for a travel move. |
| `SHAPE <name> <x> <y> <size>` | Draws a [supported shape](../README.md#try-draftbot) around the given centre. |
| `STEP L +100` or `STEP R -100` | Moves one motor by a signed number of steps. This bench test bypasses homing and path checks. Home again before drawing. |

If you see `ERROR NOT_HOMED`, complete the homing cycle first. For `ERROR HOME_TIMEOUT_LEFT` or `ERROR HOME_TIMEOUT_RIGHT`, check the corresponding switch and travel direction. For `ERROR UNREACHABLE_SHAPE`, reduce the size or move the centre. A reachable centre alone doesn't guarantee that all the edges are reachable.
