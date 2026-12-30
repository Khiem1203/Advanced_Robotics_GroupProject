# Lab day: drawing on the real GoFa

Follow the parts in order. Do not skip ahead.

**Not tested on the real robot.** FlexPendant menu names may differ, so ask staff the first time.

## Safety

- Staff approve the code before anything runs.
- Use manual mode at reduced speed. One person keeps a hand near the E-stop.
- Take the pen cover off. Keep fingers away from under the pen.
- Do not edit the lab's own modules.
- If the robot stops by itself, do not press **Down** again. Call staff.

## Part A. Before the lab (on your laptop)

1. Run everything once in RobotStudio ([setup guide](robotstudio_setup.md)).
2. Copy `rapid/CalibCorners.modx` to a USB stick.
3. Pack: laptop with Python and the whole project folder, USB stick, A4 paper, tape, ruler, thin paper strip.

## Part B. Set up the robot

4. Show staff the code and the simulation.
5. Tape the paper down and send the robot home.
6. Check the pen tip: with `tPen` active, touch one fixed point from a few different arm angles. The position on the pendant should stay nearly the same. If not, stop and ask staff.

## Part C. Measure the paper

7. Copy `CalibCorners.modx` from the USB stick to the robot's **HOME** folder.
8. On the FlexPendant, load it into task **T_ROB1**.
9. Move the program pointer to `CalibrateCorners` and press Play.
10. At each of the 4 corners:
    - Press **Go down**.
    - Use **X/Y** and **Down** until the pen just touches the corner.
    - Change the step size with the **Step** button. It starts at **1 mm** and each press cycles 1 → 0.2 → 5 → 1 mm. It goes back to 1 mm at every new corner. Use 5 mm only for a big gap, and 0.2 mm for the last 2 mm. **Check the step shown on screen before pressing Down.**
    - Press **RECORD**, then **Keep**.
11. Run `VerifyCorners`. The pen should stop 5 mm above each corner. If not, repeat from step 9.

## Part D. Make the drawing file

12. Copy `corners.csv` from the robot's **HOME** folder to the USB stick.
13. Copy it into the project folder on the laptop, next to `test_trajectory.csv`.
14. Open a terminal in the project folder and make a **dry run** file (20 mm above the paper):

    ```
    python code/python/export_rapid.py test_trajectory.csv --corners corners.csv --press -20
    ```

15. Check that every line says **PASS** and there are no corner warnings. If a check fails, no new file is written and the old one is still there, so **do not load it**.

## Part E. Dry run in the air

16. Copy `rapid/Draw_test_trajectory.modx` to the USB stick, then to the robot's **HOME** folder.
17. Check the top of the file says `calibrated from corners.csv` and `Press: -20 mm`.
18. Load it into **T_ROB1**, move the program pointer to `run_test_trajectory`, show staff, then press Play and answer **Start**.
19. Watch: the pen should follow the shape 20 mm above the paper, inside the sheet.

## Part F. Draw on the paper

20. Ask staff how much press is safe (and whether the pen holder has a spring).
21. Make the file again with that value, for example 0.5 mm:

    ```
    python code/python/export_rapid.py test_trajectory.csv --corners corners.csv --press 0.5
    ```

22. Repeat steps 15 to 18 with the new file. The top should now say `Press: 0.5 mm`. **Load it again**, because the robot keeps the old copy until you do.
23. Film the drawing.
24. If the line has gaps, add 0.2 to 0.3 mm and repeat. The converter allows 2 mm at most.

## Part G. After drawing

25. Measure the drawing with a ruler and write down the errors in mm.
26. Keep `corners.csv`, the `.modx` you ran and the video for the report.

## The lemniscate (only after the test shape works)

It nearly fills the A4 sheet, so check its dry run carefully.

```
python code/python/export_rapid.py data/path.csv --corners corners.csv --press -20
```

This writes `rapid/Draw_path.modx`. Do parts E and F with it, using the routine `run_path`. You don't need to measure the corners again unless the paper or pen has moved.

## What moves where

| File | From | To | When |
|---|---|---|---|
| `CalibCorners.modx` | Laptop | Robot | Before measuring |
| `corners.csv` | Robot | Laptop | After measuring |
| `Draw_test_trajectory.modx` | Laptop | Robot | After every export |
