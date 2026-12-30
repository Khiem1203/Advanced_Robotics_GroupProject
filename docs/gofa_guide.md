# GoFa drawing robot: how we built it, step by step

Dec 24, 2026 · @Trương Gia Bảo

## The project in brief

An ABB GoFa robot (CRB 15000, 5 kg, 0.95 m) holds a pen and draws a path from a CSV file on an A4 sheet. This is group work for MANU2478 Advanced Robotics.

In RobotStudio, the test drawing stays within 0.23 mm of the ideal line and circle. It has not been run on the real robot yet.

![Pipeline from the CSV drawing to the robot](images/pipeline.png)

The CSV says what to draw, the tool says where the pen tip is, and the corners say where the paper is. The converter turns all three into joint angles.

## Step 1: Understand the robot and the lab data

Every position in the project is measured in one of four frames:

| Frame | Where it is | Why we need it |
| --- | --- | --- |
| Base (`wobj0`) | Bottom centre of the robot | All final positions are in this frame |
| Flange (`tool0`) | End of joint 6 | The joint angles give this position directly |
| Pen tip (`tPen`) | 0, 152, 98.5 mm from the flange, turned -90° about X | The point that must follow the drawing |
| Paper | On the A4 sheet (297 × 210 mm) | The CSV points are measured from its centre |

The pen data and an approximate paper position came from the lab’s robot backup of 27 August 2024. The paper may have moved since then, so we treat that position as a guess and measure it again.

![Lines from the lab backup files showing the date, RobotWare version, pen data, paper position and home position](images/fig1_backup.png)

Figure 1. The lab backup, with file names and line numbers: backup date and RobotWare version, pen tip (tPen), paper position (wobj\_penVBOT) and home position. Line 41 is a drawing point, with the pen at a height of -3.48 mm.

**The angle signs matter.** The course’s URDF robot model turns joints 2, 3 and 5 the opposite way to the ABB controller. Our first file, `data/trajectory.csv`, uses the URDF directions and a guessed surface, so it must not go to the robot.

### Where each number comes from

The backup is the folder `15000-500800_BACKUP_2024-08-27_GOFA_working_version`, supplied in the course’s Problem 2 material. The ABB manual is *Product manual - CRB 15000*, 3HAC077389-001, Revision P.

| Number | Source | Shown in |
| --- | --- | --- |
| Backup date, 27 August 2024 | Backup: `BACKINFO/backinfo.txt`, line 5 | Figure 1 |
| RobotWare 7.12.0 | Backup: `BACKINFO/backinfo.txt`, line 12 | Figure 1 |
| Pen tip 0, 152, 98.5 mm | Backup: `M1_Data_NoEdit.modx`, line 3 | Figure 1 |
| Paper position | Backup: `M2_Teachching_PositionRecipe.modx`, line 2 | Figure 1 |
| Pen touches at -3.5 mm | Backup: same file, line 41 (-3.48, rounded) | Figure 1 |
| Home position 597.47, 0, 837.78 mm | Backup: `Wizard_Params.sysx`, line 8 | Figure 1 |
| Arm lengths 265, 444, 110, 470, 101, 80 mm | ABB manual, page 81 | Figure 2 |
| Joint limits | ABB manual, page 52. The backup’s `SYSPAR/MOC.cfg` has the same limits | Figure 6 |
| Line and circle, 5.6 s | `test_trajectory.csv` from the lecturer | Figure 7 |
| IK tolerances and damping | Our choice, in `export_rapid.py`, lines 101-123 | Figure 3 |
| Check limits (5°, 10°, 0.3 mm, 100°/s) | Our choice, in `export_rapid.py`, lines 39-42 | Figure 7 |
| RobotStudio results | Our measurements from the virtual robot on 24 December 2026 | Step 7 |

## Step 2: Forward and inverse kinematics

Forward kinematics (FK) asks: “if the joints are at these angles, where is the pen?” Inverse kinematics (IK) asks the reverse: “which joint angles put the pen here?” The robot needs the IK answer for every point in the drawing.

### Forward kinematics

FK starts at the base and applies each joint’s offset and rotation in turn, then adds the pen:

$$
T_{pen}(q) = T_1(q_1)\,T_2(q_2)\,T_3(q_3)\,T_4(q_4)\,T_5(q_5)\,T_6(q_6)\,T_{tool}
$$

These are the offsets in `export_rapid.py`, in ABB’s directions. The distances are the ones in ABB’s drawing (Figure 2):

| Joint | Offset before the joint, x, y, z (mm) | Turns about |
| --- | --- | --- |
| 1 | 0, 0, 0 | Z |
| 2 | 0, 0, 265 | Y |
| 3 | 0, 0, 444 | Y |
| 4 | 0, 0, 110 | X |
| 5 | 470, 0, 0 | Y |
| 6 | 101, 0, 80 | X |

![ABB dimension drawing of the CRB 15000-5/0.95 with 265, 444, 110, 470, 101 and 80 mm marked](images/fig2_dimensions.png)

Figure 2. Robot dimensions in mm. Source: ABB, Product manual - CRB 15000, 3HAC077389-001 Rev. P, page 81.

**Check:** at the lab’s home position (0, 0, 0, 0, 30, 0 degrees), our FK puts the flange at 597.47, 0, 837.78 mm. That matches the home position in the lab backup.

### Inverse kinematics

We solve IK numerically, by making small corrections until the pen is in the right place:

1. Start from a known pose. For each later point, start from the previous answer, so the arm moves smoothly and doesn’t flip.
2. Use FK to find where the pen is now.
3. Find the error `e`: how far the pen is from the target, in position and in angle.
4. Build the Jacobian `J`. It tells us how much the pen moves when each joint turns a little.
5. Calculate a small change for all six joints, using the formula below.
6. If the error got smaller, keep the change. If not, increase the damping and try again.
7. Stop when the error is under 0.000001 mm. The angle must also be within 0.00000001 rad.

The Jacobian column for joint i uses the joint’s axis `z`, its position `o`, and the pen position `p`:

$$
J_i = \begin{bmatrix} z_i \times (p - o_i) \\ z_i \end{bmatrix}
$$

The joint change in each round (damped least squares) is:

$$
\Delta q = J^T \left( J J^T + \lambda^2 I \right)^{-1} e
$$

The damping λ keeps the steps small and stable near a singularity, where the arm loses a direction of movement and a plain inverse would ask for huge joint speeds.

![The ik function in export\_rapid.py, lines 98 to 125](images/fig3_ik_code.png)

Figure 3. The solver code. Line 106 is the error e, line 113 the Jacobian J, line 114 the damped least squares formula, and line 116 the new joint angles. Line 101 (W = 500) makes 1 radian of angle error count as much as 500 mm. Source: code/python/export\_rapid.py.

### Worked example: lower the pen onto the first point

The solver needs four rounds to lower the pen 50 mm onto the first point of the test trajectory. This example uses the 2024 paper position.

![Program output with the start joints, error, Jacobian, four solver rounds and final joints](images/fig4_ik_example.png)

Figure 4. Every number in the worked example. Source: output of code/python/ik\_example.py, run on 24 December 2026.

How to read Figure 4:

1. **Error.** The pen is 50 mm too high, so the error is almost all in z: `0.45, 0.49, -50.00`. The small x and y parts are there because the paper is slightly tilted.
2. **Jacobian.** Each column is one joint. In row z, joint 3 has `-694.543` mm per radian, so turning joint 3 by 1° lowers the pen by about 12.1 mm. Joint 1 has `0.000`, because turning the base can’t move the pen up or down.
3. **Round 1.** The formula changes all six joints together, by up to 8.4°. The error falls from 50 mm to 2.38 mm. It isn’t zero because the Jacobian is only exact for tiny moves.
4. **Rounds 2 and 3.** The solver builds a new Jacobian each time. The error falls to 0.029 mm, then to 0.0000025 mm.
5. **Round 4.** The error is now below our limit of 0.000001 mm, so the solver stops.

The answer goes straight into the robot program:

![First rows of joint angles in Draw\_test\_trajectory.modx, with row 1 highlighted](images/fig5_rapid_row.png)

Figure 5. The same six angles are the first row of the RAPID file. Source: rapid/Draw\_test\_trajectory.modx, line 14.

### The two versions of our IK

|  | MATLAB, Problem 1 (`IK_gofa.m`) | Python, for the robot (`export_rapid.py`) |
| --- | --- | --- |
| Method | Damped least squares | Damped least squares |
| Robot model | DH table made from the URDF | ABB dimensions and directions |
| Pen angle | Free to spin about its own axis | Fully fixed: perpendicular to the paper, with the spin angle from the lab’s program |
| Output | `trajectory.csv` for simulation | RAPID file for the controller |

## Step 3: Simulate it in code first

We simulated the robot in our own code before using RobotStudio, so mistakes showed up early.

1. **MATLAB pipeline (`run_pipeline.m`).** It reads a path file, places it on the writing surface, solves IK for every point, and adds smooth moves from and back to home.
2. **Python simulator (`gofa_sim.py`).** It shows the full 3D robot model drawing the path. You can play, pause, and move the joints yourself. It uses the URDF model, so it is for viewing only.
3. **Python converter (`export_rapid.py`).** It makes the file for the real controller.

To open the simulator, run this in the project folder:

```
python code/python/gofa_sim.py
```

The converter works in this order:

1. Read the CSV with `read_path`.
2. Add points so they are at most 4 mm apart, with `resample`.
3. Find the paper: from `corners.csv` if we have it, otherwise from the 2024 guess.
4. Solve IK for each point.
5. Run the checks below.
6. Write the `.modx` file, only if every check passes.

| Check | Limit | Test trajectory result |
| --- | --- | --- |
| IK position error | - | 0.00000007 mm |
| Distance to a joint limit | At least 5° | 27.6° |
| Joint change between points | Up to 10° | 1.10° |
| Error between points | Under 0.3 mm | 0.048 mm |
| Joint speed | Under 100°/s | 9.8°/s |

![ABB table of the working range of each axis](images/fig6_joint_limits.png)

Figure 6. The joint limits we check against. Our robot is the 5/0.95 model, so axis 1 is ±180°. Source: ABB, Product manual - CRB 15000, 3HAC077389-001 Rev. P, page 52.

![Converter output with six PASS lines](images/fig7_checks.png)

Figure 7. The check results in the table, using the 2024 paper position. They will change slightly after calibration. Source: output of code/python/export\_rapid.py, run on 24 December 2026.

The converter also slows the drawing to one third of the CSV speed, so 5.6 s becomes 16.8 s.

## Step 4: Extract the pen tool from the 3D file

A teammate extracted the pen tool from the 3D file and saved it as `rmit tool.rslib`, a RobotStudio library. RobotStudio can then show the real tool on the robot.

We checked the file before using it:

| Check | Result |
| --- | --- |
| Size | 108.9 × 214.4 × 179.5 mm, the same as `end_effector.STL` in the course’s robot files |
| Origin | At the flange, so it mounts in the right place |
| Pen tip in the 3D shape | 0, 152.7, 98.5 mm |
| Pen tip in the lab’s `tPen` | 0, 152, 98.5 mm |

The two pen tips are 0.7 mm apart, so the shape and the code agree. We kept the lab’s value in the code.

The file holds only the shape. It does not store the pen-tip position, so we add that in RobotStudio in the next step.

- [ ] Teammate to add: which 3D file and software were used, and the export steps

## Step 5: Set up RobotStudio and load the tool

> **Screenshots for this step:** follow [RobotStudio setup, sections 0 to 5](robotstudio_setup.md#0-save-your-own-work-first).

### Create the robot

1. In **Add-Ins → Gallery**, install RobotWare for OmniCore **7.12.0**, the lab robot’s version. RobotWare 6 is for older controllers and doesn’t work with the GoFa.
2. Go to **File → New → Project** and tick **Include a Robot and Virtual Controller**.
3. Choose **CRB 15000 GoFa**, variant **5kg 0.95m**, RobotWare **7.12.0**, then **Create**.

### Load the tool

1. Go to **Home → Import Library** and open `rmit tool.rslib`.
2. In the **Layout** list, drag `rmit tool` onto the robot. Click **Yes** to move it to the flange.
3. Go to **Home → Other → Create Tooldata**. Name it `tPenView`, with position `0, 152, 98.5` and rotation `-90, 0, 0`. Click **Create**.

Without step 3, the drawn trace follows the flange instead of the pen tip.

**These tool numbers are given, not measured by us.** They are the lab's `tPen` from the robot backup of 27 August 2024 (`M1_Data_NoEdit.modx`, line 3). The rotation is stored there as the quaternion `0.707106781, -0.707106781, 0, 0`, which is -90° about X. `tPenView` is our copy with the same numbers. We have not checked them on the real pen.

### Add a platform (optional, only for the picture)

Go to **Modeling → Solid → Box** and enter:

| Field | Value |
| --- | --- |
| Corner Point (mm) | 28.27, 329.74, 348.30 |
| Orientation (deg) | 0.555, -0.517, 0.287 |
| Length, Width, Height (mm) | 337, 250, 20 |

## Step 6: Write the RAPID code

> **Loading these modules:** see [RobotStudio setup, section 6](robotstudio_setup.md#6-load-the-rapid-modules).

RAPID is ABB’s robot language. We have two programs: one measures the paper, the other draws on it.

| Word | Meaning |
| --- | --- |
| `MODULE` / `PROC` | A code file / a routine you can run |
| `PERS` | A value that is kept after the program stops |
| `MoveJ` | Move the joints freely to a position |
| `MoveL` | Move the pen in a straight line |
| `MoveAbsJ` | Move to exact joint angles |
| `v100` | 100 mm/s |
| `fine` / `z1` | Stop exactly at the point / pass within about 1 mm without stopping |

### Program 1: `CalibCorners.modx`

`CalibrateCorners` visits the four corners. At each one, the person lowers the pen with buttons until it touches the paper.

| Routine | What it does |
| --- | --- |
| `GoSafePoint` | Goes to 200 mm above the middle of the paper |
| `DoCorner` | Goes above one corner, asks before lowering, lifts afterwards |
| `JogCorner` | Down, Up, Step, X/Y and RECORD buttons |
| `RecordCorner` | Waits until the robot is still, then saves position and joint angles |
| `BuildSheet` | Calculates the paper’s centre and tilt, and warns if an edge is over 5 mm wrong |
| `SaveCsv` | Writes `corners.csv` |
| `VerifyCorners` | Goes to 5 mm above each corner so we can check |

The code refuses to go more than 15 mm below the guessed paper height, or more than 60 mm sideways. Speed is limited to 100 mm/s.

This is the part that records a corner:

```
WaitRob\InPos;
WaitTime 0.5;
ccCorner{n}:=CRobT(\Tool:=tCalPen\WObj:=wobj0);
ccJoint{n}:=CJointT();
```

### Program 2: `Draw_test_trajectory.modx`

Python writes this file, so we don’t edit it by hand. It holds 156 rows of joint angles (`nJoint`) and the time for each move (`nTime`).

1. Move high above the paper, then to just above the first point.
2. Lower the pen at 10 mm/s.
3. Go through every point in this loop:

```
FOR i FROM 2 TO 156 DO
    jt.robax:=[nJoint{i,1},nJoint{i,2},nJoint{i,3},
               nJoint{i,4},nJoint{i,5},nJoint{i,6}];
    IF i<156 THEN
        MoveAbsJ jt\NoEOffs,v100\T:=nTime{i},z1,tPen;
    ELSE
        MoveAbsJ jt\NoEOffs,v100\T:=nTime{i},fine,tPen;
    ENDIF
ENDFOR
```

4. Lift the pen and go back above the paper.

We send joint angles instead of pen positions because our own IK has already solved them. The controller doesn’t have to choose an arm pose.

## Step 7: Test in RobotStudio

> **Screenshots for running and saving:** see [RobotStudio setup, sections 7 and 8](robotstudio_setup.md#7-run-the-simulation).

All three programs loaded with no errors on RobotWare 7.12 and ran to the end.

### How to run it

1. In the **RAPID** tab, expand **RAPID → T\_ROB1** and check that the modules are listed. Double-click one to open its code.
2. Go to **Simulation → Simulation Setup**, click **T\_ROB1**, and set **Entry point** to `run_test_trajectory`.
3. Go to **Simulation → TCP Trace** and tick **Enable TCP Trace**.
4. Press **Play**. For a video, click **Record Simulation** first.

### Results

| Program | Result | Time |
| --- | --- | --- |
| `CalibrateCorners` | Touched 4 corners and saved the file. Positions match our own robot model within 0.001 mm | 82 s |
| `VerifyCorners` | Visited all 4 corners | about 95 s |
| `run_test_trajectory` | Within 0.23 mm of the ideal line and circle | 30 s |
| Same drawing, rebuilt from `corners.csv` | Within 0.23 mm | 30 s |
| `run_path` (our lemniscate) | Within 0.17 mm of the path | 72 s |

The fourth row tests the whole lab workflow: calibrate, save, convert, then draw.

In the picture, the white trace is the pen tip drawing the line, circle and line on the platform. The slanted lines are the pen moving down and back up.

![RobotStudio view of the GoFa with the pen tool, and the line and circle traced on the platform](images/robotstudio_drawing.jpg)

## Step 8: Run it on the real robot

> **Before you go:** check [RobotStudio setup, section 9](robotstudio_setup.md#9-build-the-drawing-from-cornerscsv) (export) and [section 10](robotstudio_setup.md#10-load-it-on-the-real-robot-not-verified) (USB and FlexPendant, not verified).

The calibration must come first, because the current drawing file still uses the 2024 paper position.

**Before the lab:** run everything in RobotStudio, and bring the project on a laptop with Python, a USB stick, A4 paper, tape, a ruler and a thin paper strip.

Run in this order. Do not skip ahead.

| Order | What to do or run | Go on only if |
|---|---|---|
| 1 | Show staff the code and the simulation | They approve it |
| 2 | Tape the paper down, take the pen cover off, and send the robot home | The paper can't move |
| 3 | Check the pen tip: touch one fixed point from a few different arm angles, with `tPen` active | The position on the pendant stays nearly the same |
| 4 | Load `CalibCorners.modx` and run `CalibrateCorners`, in manual mode at reduced speed, with one person on the E-stop. At each corner press **Go down**, use **X/Y** and **Down** until the pen just touches, then **RECORD** and **Keep** | All 4 corners are saved |
| 5 | Run `VerifyCorners` | The pen stops 5 mm above each corner |
| 6 | Copy the **lab robot's** `corners.csv` (not one made in RobotStudio) into the project folder and run command A | Every check says PASS and there are no corner warnings |
| 7 | Load the new `Draw_test_trajectory.modx`, check it in RobotStudio, show staff, then run `run_test_trajectory` | The pen follows the shape 20 mm above the paper |
| 8 | Ask staff how much press is safe, run command B, load the new file, show staff, then run it | The line is complete |
| 9 | Measure the drawing with a ruler and film it | Write down the errors in mm |

Command A, a dry run in the air:

```
python code/python/export_rapid.py test_trajectory.csv --corners corners.csv --press -20
```

Command B, on the paper:

```
python code/python/export_rapid.py test_trajectory.csv --corners corners.csv --press 0.5
```

If a check fails, no new file is written and the old `.modx` is still there. Do not load it by mistake.

### Why we touch four corners

The robot doesn’t know where the paper is, so we show it by touching each corner with the pen.

| Corner | Position on the paper, x, y (mm) |
| --- | --- |
| 1 | 0, 0 |
| 2 | 297, 0 |
| 3 | 297, 210 |
| 4 | 0, 210 |

Three points are enough to find the height and tilt of the paper. The fourth checks the others: the code warns us if an edge is more than 5 mm off or the points aren’t flat. The centre of the four corners becomes (0, 0) for the drawing.

If the pen or the paper moves after calibration, we must do all four corners again.

### How to find the touch point

The person at the pendant watches for the touch. Our code doesn’t sense it.

1. Use 5 mm steps only while there is clearly a big gap.
2. Change to 1 mm steps when the gap is about 10 mm.
3. Change to 0.2 mm steps for the last 2 mm.
4. Between steps, while the robot is still, slide a thin strip of paper under the pen. Keep fingers out from under it.
5. When the strip starts to drag, or the pen leaves a tiny dot, press **RECORD**.

Use the same light touch at every corner. If one is pressed harder, the robot will think the paper is tilted.

If the pen goes too far, press **Up** once or twice and come down again in 0.2 mm steps.

### Collision detection won’t find the paper

The GoFa has torque sensors in its joints and stops when it feels an unexpected force. This protects people and the robot. A light pen touch is probably too gentle to trigger it, and by the time the robot stops, the pen may already be bent.

Our code only refuses to go more than 15 mm below the guessed paper height. If the real table is higher than the guess, that limit won’t stop the pen from hitting it. One person should watch the pen at eye level, with a hand near the E-stop.

If the robot stops by itself, don’t press **Down** again. Call staff and move the pen up first.

### Pressing so the pen writes

We record the corners at a light touch, then add a small press when drawing. The converter’s `--press` setting is how far the pen goes below the touch point, in mm. It is 0 by default, which may leave gaps: in simulation, the pen rose up to 0.165 mm above the paper.

First, test in the air, 20 mm above the paper:

```
python code/python/export_rapid.py test_trajectory.csv --corners corners.csv --press -20
```

Then draw with a 0.5 mm press:

```
python code/python/export_rapid.py test_trajectory.csv --corners corners.csv --press 0.5
```

Each command writes a new `Draw_test_trajectory.modx`. Load it and show it to staff before running it. If the line has gaps, add 0.2 to 0.3 mm at a time. The converter won’t accept more than 2 mm.

**Ask staff before drawing:**

- [ ] Is the pen holder spring-loaded? With a rigid holder, even 0.5 mm could damage the tip or stop the robot.
- [ ] How much press is safe?
- [ ] How sensitive is collision detection set on this robot?

**Not proven yet:**

- The button presses. The virtual robot skips them, so they were only checked in our own emulator of the code.
- The real paper height, and how hard the pen presses.
- The line quality on real paper.
