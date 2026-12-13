# TME 441 Milestone 3 · Finding, lifting and flipping a box

Our first pickup worked when we placed the box under the claw by hand. The harder problem was getting the robot to line itself up. The camera points straight ahead, the claw sits to its left, and the camera loses the box just when the claw needs to close.

Our Arduino Mega 2560 uses a HuskyLens to find the box, an ultrasonic sensor to judge the last few centimetres and wheel encoders to line up the claw. Then we coordinated a servo, a winch and the drive wheels to tip the box over.

[Arduino sketch](tme441-milestone-3.ino) · [Clone and upload](#clone-and-upload) · [Wiring](#hardware-and-wiring) · [Commands](#serial-monitor-commands) · [Repeat the experiment](#repeat-the-experiment) · [Milestone 4](https://github.com/Reen06/tme441-milestone-4)

## How we got the claw over the box

```mermaid
flowchart TD
    A["Look for learned ID 10"] --> B["Centre the tag in three readings"]
    B --> C["Approach to 5.5 cm using sonar"]
    C --> D["Push the box 3 cm, then reverse 35 cm"]
    D --> E["Find the tag again and repeat the approach"]
    E --> F["Back up, shift right and lower the claw"]
    F --> G["Drive in, grip, lift and release"]
    G --> H["Back up, correct the heading and flip once"]
```

### Follow the tag until sonar can take over

[runProgram()](tme441-milestone-3.ino) calls `driveToBox(10)`. We search in 30° turns. For a tag centred at horizontal pixel $u$ with height $h$ pixels, [camera.ino](camera.ino) estimates the bearing and slant range in centimetres.

$$
\beta = \arctan\left(\frac{160-u}{250}\right), \qquad
r = \frac{3489/h-3}{\cos\beta}
$$

A tag left of centre gives a positive bearing. We turn through 70% of the error, capped at 10° per correction. Three readings within ±2° let the robot drive forward. The camera fit depends on the lens and printed tag size. The robot brakes when the front ultrasonic sensor reads 5.5 cm or less.

We first tried circling the box to square up with it. The robot lost sight of the tag. Instead, [driveToBox()](navigation.ino) commands 8.5 cm of travel from the stop, allowing 5.5 cm to close the gap and 3 cm to push. We back up 35 cm and measure again because the push can shift the box sideways.

### Move the wheels to move the claw

The robot has no sideways drive. In [moveToGrabPosition()](claw.ino) we reverse 16 cm, turn 90° right, drive 5.5 cm and turn 90° left. We lower the open claw **before** moving forward 16.5 cm. Our first 7.5 cm shift put the claw about 2 cm too far right. The extra 0.5 cm on the final approach closed a gap we could see during testing.

[moveWheels()](driving.ino) takes left and right distances in cm and a speed ceiling in cm/s. It returns false on a stall or timeout. Each wheel has its own encoder target. The [speed controller](motor_control.h) updates every 20 ms with proportional and integral gains of 0.1 and 0.001. The derivative gain is zero.

We used 8 cm wheels, 1,632.67 encoder counts per wheel revolution and a 17.5 cm track. For a signed encoder change $\Delta n$, wheel travel is $\Delta s = \pi(8)\Delta n/1632.67$ cm. [updateOdometry()](odometry.ino) tracks the axle midpoint and uses $(\Delta s_R-\Delta s_L)/17.5$ radians for the change in heading. A 90° turn asks each wheel to travel about 13.74 cm in opposite directions.

### Tip the box while backing away

`flipTest()` picks up the box, puts it straight back down, reverses 11 cm and turns 2° counterclockwise to compensate for observed drift. `syncMoveBack()` then brings the arm from 55% to closed as the winch rises half a turn. At 60% of the arm stroke the wheels start backing up another 5 cm, giving the box room to tip.

The winch was the limiting actuator. Asking for half a revolution in half a second didn't make it move that fast. The code stretches short requests to respect the speed ramp and 0.20 rev/s limit. We also reduced the normal closing rate from 250 to 50 percentage points per second after the gears skipped under load.

## Clone and upload

```bash
git clone https://github.com/Reen06/tme441-milestone-3.git
cd tme441-milestone-3
```

1. Open [tme441-milestone-3.ino](tme441-milestone-3.ino) in Arduino IDE 2. Keep the cloned folder name so it matches the main sketch. The other tabs and local headers open alongside it.
2. In Boards Manager, install **Arduino AVR Boards** if missing and choose **Arduino Mega or Mega 2560** with the ATmega2560. The AVR core supplies EEPROM.
3. In Library Manager, install **Encoder** by Paul Stoffregen and **Servo** by Arduino if missing. Add [DFRobot HUSKYLENS 1.0.1](https://raw.githubusercontent.com/Reen06/TME441/fa782549cf82d1ae8d1f6ea4c44ae7661c0c63a5/stages/Milestone%202/reference/HUSKYLENSArduino/HUSKYLENS.zip) using **Sketch → Include Library → Add .ZIP Library**. This ZIP comes from the course archive. We did not record exact versions of Encoder and Servo.
4. Disconnect drive power for the first upload, keep the claw clear and select the Mega's USB port. Click **Verify**, then **Upload**. Close other programs using that port first.
5. Open Serial Monitor at **9600 baud** with **Newline** or **Both NL & CR**. Confirm the startup banner reads `MILESTONE 3`. On reset, send `pos` during the five-second countdown to stay in the menu. **Without input, the robot starts automatically.**

> **Before a floor test**
>
> Keep a power cutoff within reach. During autonomous motion, sending any line such as `stop` requests braking at the next stop check. During a manual menu action, including `flip test`, the firmware waits for the action to finish before processing another line. A serial command cannot interrupt that move.

## Hardware and wiring

We used two independently driven wheels with quadrature encoders. A front-facing HuskyLens locates the tag and a trigger/echo ultrasonic sensor measures the last stretch. The claw sits left of the camera. A servo closes its arm against the cube, while rubber bands raise the assembly as a stepper winch pays out string.

| Connection | Arduino Mega pins | Setup |
| --- | --- | --- |
| Left DC motor driver | 7, 8, 9 | Direction A, direction B, PWM |
| Right DC motor driver | 12, 11, 10 | Direction A, direction B, PWM |
| Left and right encoders | Left 18, 19 · right 21, 20 | Keep each pair in this order and verify forward counts increase |
| HuskyLens | 14 TX3 → RX, 15 RX3 ← TX | UART at 9600 baud, Tag Recognition |
| Front ultrasonic sensor | 22, 23 | Trigger, echo |
| Arm servo | 6 | Signal, 0% closed and 100% open |
| 28BYJ-48 winch via ULN2003 | 24, 25, 26, 27 | IN1 through IN4, 2,048 full steps per output revolution |

The table covers signal wiring. Choose motor drivers and power supplies that match your actuators and use a common signal ground.

### Establish the claw reference

The Mega stores the last commanded arm position and winch step count in EEPROM. Neither tells us whether a gear slipped. Re-establish zero after a rebuild, a missed step or a power loss mid-move.

1. Enter the menu with `pos`. Support the assembly and send `release` to detach the servo and de-energize the winch.
2. Confirm the closed arm lines up with the servo's closed position. Bring the assembly fully down using small downward nudges if needed. Avoid forcing the stepper gearbox.
3. With **both mechanisms physically down**, send `zero` and then `pos`. Check for 0% and 0 rev. If using `lock` instead, expect the servo to drive to its closed endpoint immediately.
4. Check a small move first, such as `open 10` and then `close`. Verify direction and available travel before trying `test arm` or `test assy`. Adjust [claw_settings.h](claw_settings.h) for your mechanism.

## Serial Monitor commands

Send one line at a time, with single spaces and decimal points. The [parser](claw_calibration.ino) ignores case and trims the ends. Use complete numbers because malformed text can be interpreted as zero. Wait for the position report before sending the next move.

| Command | What happens |
| --- | --- |
| `pos`, `show` | Print estimated positions, limits and flip settings. An unknown command prints help. |
| `release` | Detach the servo and switch off the stepper coils. Remembered positions stay unchanged. |
| `zero`, `lock` | Declare both positions zero. `zero` detaches the servo. `lock` enables it at closed. |
| `open`, `close` | Go to the configured opening or to 0%. |
| `open 50`, `close 50` | Both target **50% absolute**. Numeric targets span 0–100%, even if the `open` preset is smaller. |
| `up`, `down` | Raise to the configured limit or lower to zero. |
| `up 0.3`, `down 0.3` | Both target 0.3 revolutions above zero, clamped to the current lift limit. |
| `rise`, `fall` | Raise then open, or lower then close. |
| `sync 0 0.7 3` | Command arm %, winch rev and optional seconds together. Omit time or use 0 for the fastest allowed move. Speed limits may extend a request. |
| `nudge -0.05` | Relative winch move in revolutions, capped at ±0.25 per command. Stops at zero but can exceed the upper setting. |
| `force -0.05` | Recovery only. Same increment cap, bypasses **both** position limits. |
| `pickup`, `drop` | Open, lower, grip and lift, or lower and open. A fresh pickup releases anything already held. |
| `test arm`, `test assy` | Close/open/close or lower/raise/lower with a two-second pause at the far end. |
| `test grab` | Pick up a hand-positioned cube, hold for five seconds and release. |
| `flip start`, `flip` | Stage the arm and winch, or stage and perform one flip with wheel backup. |
| `flip test` | Pick up, drop, reverse, correct heading and flip once. Wheels move. |
| `run` | From startup, leave the menu and continue into the program. After a serial stop or a completed run, restart the sketch with a new countdown. |

During a run, the firmware discards the line that triggered the stop. Wait for `STOPPED.` and the menu, then send a new command. There is no resume at the interrupted step. A restart clears live tuning. Opening the monitor may also reset the board.

### Tuning without recompiling

These commands change settings in RAM. Use `pos` to inspect them and copy the values you want to keep into [claw_settings.h](claw_settings.h). Each example below is a separate line.

| Commands with our defaults | Meaning |
| --- | --- |
| `arm 100`, `assy 0.7` | Opening preset in percent and lift limit in revolutions. Parser ranges are 0–100 and 0–10 respectively. Mechanical travel can be much smaller. |
| `flip arm start 55`, `flip arm end 0`, `flip arm time 2` | Start %, end % and requested seconds for the arm. |
| `flip assy start 0`, `flip assy end 0.5`, `flip assy time 0.5` | Start rev, end rev and requested seconds for the winch. Targets are limited by `assy` during motion. |
| `flip back at 60`, `flip back cm 5` | Start reversing at 60% of arm travel. Reverse 5 cm. Ranges are 0–100% and 0–20 cm. |
| `fstep 11`, `fturn 2` | Retreat after release in cm (0–50), then turn in degrees (−45 to +45, positive counterclockwise). A single `flip` skips this retreat and turn. |

## Repeat the experiment

1. **Prepare the target.** Print [this tag sheet](docs/tag36h11_10.png) at a size that fits the box face with a white margin. Teach it to the HuskyLens. Check the **learned ID** on the display. The filename doesn't assign it. If it differs from 10, edit `BLOCK_TAG_ID` in [the main sketch](tme441-milestone-3.ino).
2. **Check the sensors.** For a stationary test, set `CALIBRATION_MODE` to `true` and change `CALIBRATION_TAG_ID` from 1 to your box ID. Upload, let the countdown expire and compare `heading_deg`, `range_cm` and `ultrasonic_cm` against known positions. Start around 30 cm with the box square. Restore `CALIBRATION_MODE = false` and upload again for motion.
3. **Isolate the mechanism.** After zeroing, place the cube in the grip position. Send these lines separately, waiting for each move to finish.

   ```text
   pos
   test grab
   pos
   ```

4. **Try one flip.** On a clear floor, reposition the box under the claw. Send `flip test` and watch the top face. If the box slips, check grip height and gear alignment before changing the timing.
5. **Try the whole sequence.** Start with the box visible and leave space for the 35 cm retreat and turns. Send `run` from the startup menu. With the default ID, look for `Tag detected: 10`, `Arrival confirmed` and `Nudging the box square.` The second approach should end with the lateral shift. `Program finished.` also prints after an early return, so check the preceding messages and the box itself.

## What we observed

Our [Milestone 3 testing log](https://github.com/Reen06/TME441/blob/2d2520ea4592cf21077f151fcd741a3b7ea96b0c/stages/Milestone%203/TESTING_LOG.md) records a successful hand-positioned pickup, release and flip. We tested the approach and the flip separately. The log does not establish an end-to-end success rate.

- At about 45° the box corner could catch on the ultrasonic sensor during the push. The robot has no check for successful squaring.
- At 7.5–17.5 cm the camera sometimes saw the top tag too. The sketch backs out of that band before searching. A start at 5 cm remains a blind spot.
- The claw has no grip or orientation feedback. Watch the actual box to distinguish a completed motion from a successful flip.

In [Milestone 4](https://github.com/Reen06/tme441-milestone-4) we replaced the nudge with checks for multiple visible faces and added field localization, carrying routes and a second flip.

## Team and source

[Reen06](https://github.com/Reen06) · [manheluw](https://github.com/manheluw) · [minhthuwu](https://github.com/minhthuwu) · [minhcong-uw](https://github.com/minhcong-uw)

Matthew Ford provided the TME 441 starter code and motor control library. This standalone sketch preserves the firmware from [the team's original project at `dc96196`](https://github.com/Reen06/TME441/tree/dc96196167775bfc758db3e3b3834c0e561ca658/stages/Milestone%203/tme441-milestone-3).
