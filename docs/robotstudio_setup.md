# RobotStudio setup, with screenshots

Beginner's guide for [gofa_guide.md](gofa_guide.md), Steps 5 to 8. Made with RobotStudio 2025 on the project PC, using a **virtual controller only** and a test project called `GoFaSetupTest`. In each picture, click or type what is inside the **red rectangle**.

Contents: [1. RobotWare](#1-check-robotware-7120) · [2. New project](#2-make-a-new-project) · [3. Tool](#3-load-the-pen-tool) · [4. Tooldata](#4-create-the-tooldata-tpenview) · [5. Platform](#5-platform-box-optional) · [6. RAPID](#6-load-the-rapid-modules) · [7. Run](#7-run-the-simulation) · [8. Saved files](#8-where-your-data-is-saved) · [9. Export](#9-build-the-drawing-from-cornerscsv) · [10. Real robot](#10-load-it-on-the-real-robot-not-verified)

## 0. Save your own work first

**1.** Open **File** and click **Save Project** to save the project you already have open.

![step 1](images/rs_01.png)

## 1. Check RobotWare 7.12.0

The gallery calls the package **RobotWare for OmniCore**.

**2.** Click the **Add-Ins** tab.

![step 2](images/rs_02.png)

**3.** Click **Gallery**.

![step 3](images/rs_03.png)

**4.** Click the **RobotWare for OmniCore** tile.

![step 4](images/rs_04.png)

**5.** Choose version **7.12.0**. If it says `(added)`, it is already installed.

![step 5](images/rs_05.png)

**6.** Not installed? This button says **Add**: click it. Here it says **Remove** because 7.12.0 is installed. Do **not** click Remove.

![step 6](images/rs_06.png)

## 2. Make a new project

**7.** Click **File**.

![step 7](images/rs_07.png)

**8.** Click **New**.

![step 8](images/rs_08.png)

**9.** Click **Project**.

![step 9](images/rs_09.png)

**10.** Type a **Name**, for example `GoFaSetupTest`.

![step 10](images/rs_10.png)

**11.** Make sure **Include a Robot and Virtual Controller** is ticked.

![step 11](images/rs_11.png)

**12.** **Robot Model**: CRB 15000 GoFa.

![step 12](images/rs_12.png)

**13.** **Variant**: CRB 15000 5kg 0.95m.

![step 13](images/rs_13.png)

**14.** **RobotWare**: 7.12.0. Leave Controller as C30.

![step 14](images/rs_14.png)

**15.** Click **Create** and wait until the status bar at the bottom right is green.

![step 15](images/rs_15.png)

## 3. Load the pen tool

**16.** Click the **Home** tab.

![step 16](images/rs_16.png)

**17.** Click **Import Library**.

![step 17](images/rs_17.png)

**18.** Click **Browse for Library...**

![step 18](images/rs_18.png)

**19.** Pick `rmit tool.rslib` in the project folder.

![step 19](images/rs_19.png)

**20.** Click **Open**.

![step 20](images/rs_20.png)

**21.** In **Layout**, drag `rmit tool` (lower box) onto the robot (upper box).

![step 21](images/rs_21.png)

**22.** Click **Yes**. The pen moves to the robot flange.

![step 22](images/rs_22.png)

## 4. Create the tooldata tPenView

These numbers come from the lab's 2024 robot backup (`tPen`). We have not measured them.

**23.** Click **Home > Other**.

![step 23](images/rs_23.png)

**24.** Click **Create Tooldata**.

![step 24](images/rs_24.png)

**25.** Set **Name** to `tPenView`.

![step 25](images/rs_25.png)

**26.** Click the **Position x, y, z** row, then the small arrow at its right end.

![step 26](images/rs_26.png)

**27.** In the middle box (Y) type `152`. Leave the top box (X) at 0.

![step 27](images/rs_27.png)

**28.** In the bottom box (Z) type `98.5`.

![step 28](images/rs_28.png)

**29.** Click **Accept**.

![step 29](images/rs_29.png)

**30.** Do the same on **Rotation rx, ry, rz**: click the row, then its arrow.

![step 30](images/rs_30.png)

**31.** In the top box (rx) type `-90`. Leave the others at 0.

![step 31](images/rs_31.png)

**32.** Click **Accept**.

![step 32](images/rs_32.png)

**33.** Click **Create**.

![step 33](images/rs_33.png)

## 5. Platform box (optional)

This box is only for the picture. It is based on the **2024 paper position**, so it is a guess.

**34.** Click the **Modeling** tab.

![step 34](images/rs_34.png)

**35.** Click **Solid**.

![step 35](images/rs_35.png)

**36.** Click **Box**.

![step 36](images/rs_36.png)

**37.** **Corner Point**: `28.27`, `329.74`, `348.30`.

![step 37](images/rs_37.png)

**38.** **Orientation**: `0.555`, `-0.517`, `0.287` (the boxes show them rounded).

![step 38](images/rs_38.png)

**39.** **Length**: `337`.

![step 39](images/rs_39.png)

**40.** **Width**: `250`.

![step 40](images/rs_40.png)

**41.** **Height**: `20`.

![step 41](images/rs_41.png)

**42.** Click **Create**, then **Close**.

![step 42](images/rs_42.png)

## 6. Load the RAPID modules

**43.** Click the **RAPID** tab.

![step 43](images/rs_43.png)

**44.** Expand **RAPID** (the small arrow).

![step 44](images/rs_44.png)

**45.** Right-click **T_ROB1**. (Expand it with its arrow to see the modules.)

![step 45](images/rs_45.png)

**46.** Click **Load Module...**

![step 46](images/rs_46.png)

**47.** Go to the `rapid` folder and select all three `.modx` files (hold Ctrl).

![step 47](images/rs_47.png)

**48.** Click **Open**.

![step 48](images/rs_48.png)

**49.** A **Synchronize to Station** window may appear. Click **Cancel**. The modules are already loaded (the Apply button stays grey).

![step 49](images/rs_49.png)

## 7. Run the simulation

Set the entry point for the program you want, then press Play.

**50.** Click the **Simulation** tab.

![step 50](images/rs_50.png)

**51.** Click **Simulation Setup**.

![step 51](images/rs_51.png)

**52.** Click **T_ROB1**.

![step 52](images/rs_52.png)

**53.** Open the **Entry point** list.

![step 53](images/rs_53.png)

**54.** First run: choose **CalibrateCorners**.

![step 54](images/rs_54.png)

**55.** To check the corners later: **VerifyCorners**.

![step 55](images/rs_55.png)

**56.** To draw the test shape: **run_test_trajectory**.

![step 56](images/rs_56.png)

**57.** To draw our own path: **run_path**.

![step 57](images/rs_57.png)

**58.** Click **Close**.

![step 58](images/rs_58.png)

**59.** Click **TCP Trace**.

![step 59](images/rs_59.png)

**60.** Tick **Enable TCP Trace**.

![step 60](images/rs_60.png)

**61.** For a video, click **Record Simulation** first.

![step 61](images/rs_61.png)

**62.** Click **Play**.

![step 62](images/rs_62.png)

In the virtual controller the calibration buttons are skipped automatically, and `CalibrateCorners` takes about 80 seconds. On this test project it ran to the end, and `run_test_trajectory` took about 30 seconds.

The Output window may warn that tooldata `tPen` or `tCalPen`, or work object `wCalGuess`, is "not found in station". The programs still ran. To see the drawn line, zoom or rotate the view so the platform is not hidden behind the robot. We did **not** confirm the trace was visible on this test project.

## 8. Where your data is saved

| What | Where |
| --- | --- |
| Project and station | `Documents\RobotStudio\Projects\<project name>` (save with Ctrl+S) |
| Recording (video) | `Videos` folder; the Output window shows the file name |
| `corners.csv` | The controller's HOME folder: `Documents\RobotStudio\Projects\<project name>\Virtual Controllers\CRB15000_5_95\HOME` |

**63.** After the run, the **Output** window shows where the video was saved.

![step 63](images/rs_63.png)

**64.** Click the **Controller** tab.

![step 64](images/rs_64.png)

**65.** Right-click **HOME**.

![step 65](images/rs_65.png)

**66.** Click **Open Folder**, then copy `corners.csv` from the window that opens.

![step 66](images/rs_66.png)

> **A `corners.csv` made in RobotStudio is for practice only. Never use it for the real robot.** If you copy it into the project folder, name it `corners_PRACTICE_ONLY.csv`.

## 9. Build the drawing from corners.csv

In VS Code, open a terminal in the project folder.

**With the real `corners.csv` from the lab robot** (this **replaces** `rapid/Draw_test_trajectory.modx`):

```powershell
python code/python/export_rapid.py test_trajectory.csv --corners corners.csv
```

**Practice** (writes to a temporary file, so nothing is replaced):

```powershell
python code/python/export_rapid.py test_trajectory.csv --corners corners_PRACTICE_ONLY.csv --out $env:TEMP\practice.modx
```

All six lines must say `PASS`. If one fails, no file is written and the old `.modx` is still there.

![converter output with six PASS lines](images/rs_67.png)

**Load the new module:** repeat pictures 45, 46 and 48 and pick only `Draw_test_trajectory.modx`. RobotStudio may ask to replace the module that is already loaded; we did not test that question. The top comments of the module say which `corners.csv` or paper position it was built from, so check them.

## 10. Load it on the real robot (not verified)

We have **not tested** this part, so there are no pictures. Ask the lab staff.

1. Copy the `.modx` files from `rapid/` to a USB stick.
2. Put the USB stick in the FlexPendant.
3. In the FlexPendant's code or program editor, choose to load a module into `T_ROB1`, and select the file on the USB stick.
4. Check the module's top comments before running.

For the order to run things in the lab, follow the table in [Step 8 of gofa_guide.md](gofa_guide.md#step-8-run-it-on-the-real-robot).
