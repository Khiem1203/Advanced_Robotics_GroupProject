# Advanced Robotics (MANU2478) — Practical Assignment: Checkpoint Roadmap

Nguồn tham chiếu chính:
- Đề bài: `MANU2478_practical_assignment.pdf`
- Report template: `03_RMIT - Report template.docx`
- URDF robot: `extracted/gofa_urdf/gofa/gofa.urdf`
- Ví dụ mẫu (Mirobot): `extracted/04_example_control_mirobot/control_mirobot/`
- Tài liệu ABB: `extracted/01_PA_supporting_docs/PA_supporting_docs/problem2/`

---

## Checkpoint 0 — Chuẩn bị môi trường
**Làm gì:** Cài MATLAB (Robotics System Toolbox + Symbolic Math Toolbox) hoặc Python (numpy, scipy, roboticstoolbox-python, matplotlib). Cài RobotStudio. Tạo repo Git chung cho nhóm.
**Dùng gì:** `RVC3-MATLAB` (toolbox Peter Corke có sẵn) nếu dùng MATLAB — có sẵn `DHRobot`, `SerialLink`, `jtraj`, `mstraj`.
**Output:** Môi trường chạy được, repo có cấu trúc `/code`, `/data`, `/report`, `/rapid`, `/videos`.

---

## Checkpoint 1 — Forward Kinematics (Problem 1a, 2đ)
**Làm gì:**
1. Lấy `origin xyz/rpy` của từng joint trong `gofa.urdf` (joint1→joint7) → quy đổi sang bộ tham số DH chuẩn (a, alpha, d, theta_offset) cho 6 khớp + 1 offset end-effector cố định.
2. Viết hàm `DH_transform(a, alpha, d, theta)` (lấy nguyên mẫu từ `DH_transform.m`, chỉ đổi số liệu DH).
3. Nhân chuỗi T01·T12·...·T6_EF → T0_EF(q), giống cách làm trong `PA_Question1_1_2.mlx`.

**Dùng gì:** `gofa.urdf` (số liệu), `DH_transform.m` + `PA_Question1_1_2.mlx` (mẫu cách code), `gofa_5kg_robot.SLDPRT` (đối chiếu nếu URDF thiếu chi tiết).

**Verification (bắt buộc):** Dùng MATLAB `importrobot('gofa.urdf')` hoặc `rigidBodyTree` để lấy FK từ chính URDF, so sánh pose end-effector ở vài bộ góc khớp test với FK tự viết.

**Output:** Hàm `FK_gofa(q)` trả về pose 4x4, bảng DH params, bảng so sánh số (report).

---

## Checkpoint 2 — Differential Kinematics / Jacobian (Problem 1b, 2đ)
**Làm gì:**
1. Từ T0_EF(q) (symbolic), đạo hàm từng thành phần vị trí theo từng theta_i → Jacobian tuyến tính (3 hàng đầu); lấy trục z của từng khung T0_i → Jacobian góc (3 hàng sau) — giống `PA_Question1_1_2.mlx` phần "Jacobian matrix".
2. Viết thành hàm numeric `J = Jacobian_gofa(q)` (6x6).
3. Tìm cấu hình kỳ dị: `det(J)` hoặc `rank(J)` quét qua không gian khớp / nhận diện kỳ dị hình học (wrist, shoulder, elbow singularity).

**Dùng gì:** Symbolic Math Toolbox (MATLAB) hoặc `sympy` (Python), kết quả FK từ Checkpoint 1.

**Verification (bắt buộc):** So sánh Jacobian giải tích với Jacobian xấp xỉ số (finite-difference), hoặc dùng `geometricJacobian` của Robotics System Toolbox trên `rigidBodyTree`.

**Output:** Hàm Jacobian, danh sách/điều kiện cấu hình kỳ dị, bảng so sánh verification.

---

## Checkpoint 3 — Inverse Kinematics (Problem 1c, 3đ)
**Làm gì:**
1. Thử giải IK giải tích (geometric decoupling bằng wrist center). Nếu không tách gọn được, dùng numeric: Newton-Raphson / Damped Least Squares với Jacobian từ Checkpoint 2 (`q_{k+1} = q_k + J^+ (x_d - FK(q_k))`).
2. Thảo luận đa nghiệm (elbow up/down, wrist flip), chọn nghiệm gần cấu hình hiện tại, xử lý gần điểm kỳ dị bằng Damped Least Squares.

**Dùng gì:** Jacobian từ Checkpoint 2, FK từ Checkpoint 1.

**Verification (bắt buộc):** Round-trip test: FK(q) = x → IK(x) → FK(IK(x)) ≈ x, báo cáo sai số.

**Output:** Hàm `IK_gofa(pose)`, thảo luận đa nghiệm/kỳ dị, bảng round-trip error.

---

## Checkpoint 4 — Trajectory Simulation pipeline (Problem 1d, 3đ)
**Làm gì:**
1. **Writing surface**: định nghĩa mặt phẳng vẽ trong base frame robot (ước lượng ban đầu từ CAD/bản vẽ trạm, Figure 4 trong đề, và `RMIT Education Cell_Manual_Ver_A.pdf`).
2. **Path file**: sinh lemniscate parametric (x(t), y(t)), lưu `path.csv` cột `t, x, y`.
3. **Joint trajectory**: ánh xạ (x,y) → pose 3D (pen vuông góc mặt phẳng) → IK từng điểm (Checkpoint 3) → q(t) → làm mượt bằng `jtraj`/`mstraj.m` → nếu còn sai số pen-tip, dùng resolved-rate control (`e = x_d - FK(q)`, `dq = J^+ * e`).

**Dùng gì:** `mstraj.m`, `jtraj.m`, cách tạo path/offset giống `PA_Question1_3.mlx` (thay hershey bằng lemniscate).

**Reproducibility (bắt buộc):** Code phải chạy với bất kỳ file .csv cùng định dạng, không sửa code.

**Output:** `trajectory.csv`/`.mat` góc khớp theo thời gian, video mô phỏng, số liệu sai số tracking.

---

## Checkpoint 5 — Báo cáo Problem 1 (song song)
**Làm gì:** Viết phần Problem 1 vào report ngay khi xong (DH table, FK/Jacobian/IK verification, hình mô phỏng, sai số).
**Dùng gì:** `03_RMIT - Report template.docx` (giới hạn 6 trang tổng).

---

## Checkpoint 6 — Làm quen RAPID + Calibration (Problem 2a.1)
**Làm gì:**
1. Đọc cú pháp RAPID cơ bản (MoveJ, MoveL, WaitDI, robtarget) trong `Technical reference manual_RAPID_3HAC16581_1.pdf`.
2. Mở `15000-500800_BACKUP_2024-08-27_GOFA_working_version.zip` trong RobotStudio (Restore backup), xem code mẫu trong `RAPID/TASK2`, `RAPID/TASK3`.
3. Viết chương trình RAPID chạm lần lượt 4 góc bàn vẽ, ghi lại robtarget từng góc qua FlexPendant/RobotStudio.

**Dùng gì:** RobotStudio, FlexPendant, RAPID manual, backup station.
**Output:** 4 toạ độ góc đo thực tế, chương trình `Calibrate4Corners.mod`.

---

## Checkpoint 7 — Cập nhật mô hình + regenerate trajectory (Problem 2a.1 tiếp)
**Làm gì:** Từ 4 điểm đo được, tính lại phương trình mặt phẳng thực (normal vector + điểm gốc) → thay vào mặt phẳng ước lượng ở Checkpoint 4 → chạy lại pipeline để ra trajectory khớp mặt bàn thật.
**Dùng gì:** Code pipeline từ Checkpoint 4.
**Output:** `trajectory_calibrated.csv`.

---

## Checkpoint 8 — Verify RobotStudio (Problem 2a.2)
**Làm gì:** Viết RAPID đọc/chạy mảng q(t) (`MoveAbsJ` với jointtarget), chạy trong RobotStudio, so với mô phỏng MATLAB/Python.
**Dùng gì:** RobotStudio station (từ backup), `3HAC077389_PM_CRB_15000-en-manual.pdf`.
**Lưu ý:** Assessor phải duyệt code trước khi chạy robot thật — chuẩn bị sẵn để demo.
**Output:** Video RobotStudio khớp với MATLAB.

---

## Checkpoint 9 — Deploy robot thật (Problem 2a.3)
**Làm gì:** Sau khi duyệt, nạp RAPID lên controller thật tại Education Cell, chạy robot vẽ lemniscate, quay video.
**Dùng gì:** Trạm GoFa thật, `RMIT Education Cell_Manual_Ver_A.pdf` (an toàn vận hành).
**Output:** Video robot vẽ thật.

---

## Checkpoint 10 — Performance test với trajectory mới (Problem 2b, 8đ)
**Làm gì:** Nhận file .csv test mới (1 tuần trước hạn) → chạy nguyên pipeline không sửa code → RobotStudio → (nếu còn thời gian) robot thật. Quay video RobotStudio tối thiểu.
**Dùng gì:** Toàn bộ pipeline Checkpoint 1–9.
**Output:** Video kết quả test trajectory.

---

## Checkpoint 11 — Hoàn thiện báo cáo + README
**Làm gì:** Viết phần Problem 2 vào report, số liệu so sánh mô phỏng vs thực tế, viết `README.md` hướng dẫn chạy lại toàn bộ code (đề yêu cầu phải reproducible).
**Dùng gì:** Report template, toàn bộ code/data.
**Output:** Report PDF ≤6 trang, source code + RAPID + RobotStudio station + README.

---

## Checkpoint 12 — Chuẩn bị thuyết trình (Problem 3, 15đ)
**Làm gì:** Soạn slide kể câu chuyện pipeline (mô hình → mô phỏng → calibration → robot thật → test trajectory), có video demo, chia đều Q&A cho thành viên. Luyện đúng 15 phút (10 trình bày + 5 Q&A).
**Output:** Bộ slide + kịch bản trình bày.

---

### Gợi ý ưu tiên
Checkpoint 1→4 làm trước và kỹ nhất (không cần lab, chiếm điểm nền tảng). Checkpoint 6–9 phụ thuộc lịch đặt lab robot thật nên cần đăng ký sớm với RMIT.
