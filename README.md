# DraftBot

**A five-bar drawing robot by [Aman Kumar Chouhan](https://github.com/AmanKumarChouhan)**

I built DraftBot to answer a question that sounds simple until you try it. How do you draw a straight line when both arms swing in arcs?

I pick a shape on my laptop. An Arduino Nano works out how to turn two aluminium arms to put the pen where it needs to go. A small servo lifts the pen between strokes.

<p align="center">
  <a href="docs/media/draftbot-demo.mp4"><img src="docs/media/square.gif" width="560" alt="DraftBot moving the pen around a square on ruled paper, followed by a close-up of the last corner"></a>
</p>
<p align="center">
  <a href="docs/media/draftbot-demo.mp4">Watch the controller and drawing test (19 s, silent MP4)</a><br>
  <sub>The preview above is sped up. The video plays at the original speed.</sub>
</p>

## What the pen showed me

The scribbles above the circle and square are from my first calibration runs. I adjusted the home angles, link lengths and motor directions, then tried the two shapes again on the same sheet.

![Overhead view of DraftBot with the aluminium arms, controller and test sheet showing a circle and square](docs/media/draftbot.jpg)

Both shapes closed. The circle came out a little oval, and the pen went past one corner of the square. [Look closely at the drawing](docs/media/first-drawings.jpg) and you can see both errors. My next test would be to draw the same square several times without moving the paper. That would tell me whether the pen misses the corner by the same amount each time.

## How I got a straight line

If I just give the motors the angles for the next corner, the pen can take a curved path to get there. So I split each side into steps of **1 mm or less on the paper**. For each point, the firmware calculates a fresh pair of motor angles. A circle starts as 36 short chords, then goes through the same process.

The other catch is where I mounted the pen. Its tip sits **68 mm beyond the joint** where the arms meet. That offset turns with the arm, so subtracting 68 mm from a fixed axis won't work.

![Five-bar geometry at the first corner of a 40 mm square. The left coupler continues 68 mm past the shared joint to the pen at x 70, y 150.](docs/media/geometry.svg)

For a 40 mm square centred at `(90, 130)`, the first corner is `(70, 150)`. Here's how [the solver](kinematics.cpp) finds it.

1. Solve the left arm using the full **200 mm** from the left elbow to the pen.
2. Follow that link back **68 mm** from the pen to find the shared joint, about `(14.36, 110.91)`.
3. Solve the right arm for that joint. Both motors now have a target angle for the same pen position.

## Try DraftBot

Open [DraftBot.ino](DraftBot.ino) in the Arduino IDE. Check the [hardware, pin assignments and calibration](docs/setup.md) before uploading the sketch. The settings here match my build.

For the desktop controller, use Python 3 with Tkinter. From the project folder, run

```sh
python -m pip install -r requirements.txt
python gui/main.py
```

Select the Arduino's serial port, click **Connect**, then **HOME**. Wait for `OK HOME`. In **Draw Shape**, choose **SQUARE**, enter **90** for X, **130** for Y and **40** for size, then click **DRAW**.

You can also use a serial monitor instead of the [Python controller](gui/main.py). Set it to **115200 baud** with a newline after each command. Send `HOME`, wait for `OK HOME`, then try one of these commands.

| Command | What the pen draws |
| --- | --- |
| `SHAPE SQUARE 90 130 40` | A square with 40 mm sides |
| `SHAPE CIRCLE 90 130 40` | A circle 40 mm across |
| `SHAPE TRIANGLE 90 130 40` | An equilateral triangle 40 mm tall |
| `SHAPE ROBO 90 130 20` | ROBOCON in 20 mm block letters, lifting between letters |

All coordinates and sizes are in millimetres. The firmware checks the drawing path before starting. Wait for `DONE SHAPE` followed by the shape name before sending another drawing command.

[Build photos, wiring and serial commands](docs/setup.md) · [Shape generation](shapes.cpp) · [Stepper control](stepper.cpp)
