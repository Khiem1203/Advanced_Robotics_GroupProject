# Cách dùng repo này

Repo của nhóm cho MANU2478 Advanced Robotics practical assignment (GoFa drawing task).

## 1. Xem tiến độ đang ở đâu

Mở **`CHECKPOINTS.md`** trước tiên. Đó là roadmap 12 checkpoint của toàn bộ assignment (Problem 1, 2, 3), mỗi checkpoint ghi rõ "Làm gì / Dùng gì / Output". File này là nguồn tiến độ chính — đọc nó để biết đã làm tới đâu và bước tiếp theo là gì.

**Tình trạng hiện tại (tự kiểm tra bằng cách so Output trong `CHECKPOINTS.md` với các file bên dưới):**

| Checkpoint | Trạng thái | Nằm ở đâu |
|---|---|---|
| 0 — Môi trường | Xong | MATLAB + RobotStudio đã cài |
| 1 — Forward Kinematics | **Xong, đã verify** | `code/problem1/step1_reference_fk.m` → `step4_visualize.m` |
| 2 — Jacobian / kỳ dị | **Xong, đã verify** | `code/problem1/Jacobian_gofa.m`, `step5_verify_jacobian.m` |
| 3 — Inverse Kinematics | **Xong, đã verify** | `code/problem1/IK_gofa.m`, `step6_verify_ik.m` |
| 4 — Trajectory pipeline | **Xong** | `code/problem1/run_pipeline.m`, `writing_surface.m`, output trong `data/` |
| 5 — Viết report Problem 1 | Chưa làm | — |
| 6-9 — RAPID / RobotStudio / robot thật | Chưa làm | Cần lịch lab + RobotStudio (đã cài) |
| 10 — Performance test | Chưa làm | — |
| 11 — Report + README hoàn thiện | Chưa làm | — |
| 12 — Slide thuyết trình | Chưa làm | — |

> Lưu ý: bảng trên là ảnh chụp tại thời điểm viết file này. Khi làm thêm checkpoint mới, **cập nhật lại bảng này** cho đúng, đừng để nó lạc hậu so với `CHECKPOINTS.md`.

Ngoài ra còn có **`GoFa_Problem1_loi_giai.md`**: một lời giải tham khảo khác cho Problem 1, viết bằng Python (quy ước DH, IK giải tích khác với bản MATLAB trong `code/problem1`). Dùng để đối chiếu/kiểm tra chéo kết quả, không phải code chính đang chạy của nhóm.

## 2. Cấu trúc thư mục

```
Group project/
├── CHECKPOINTS.md                 <- đọc file này trước, luôn luôn
├── HowToUse.md                    <- file này
├── GoFa_Problem1_loi_giai.md      <- lời giải tham khảo (Python), để đối chiếu
├── MANU2478_practical_assignment.pdf   <- đề bài gốc
├── 03_RMIT - Report template.docx      <- template nộp report
│
├── extracted/                     <- toàn bộ tài liệu/material gốc, đã giải nén
│   ├── gofa_urdf/gofa/gofa.urdf        <- nguồn số liệu robot (DH, mesh, giới hạn khớp)
│   ├── 04_example_control_mirobot/     <- ví dụ mẫu môn học (Mirobot): DH_transform.m, jtraj.m, mstraj.m, 2 file .mlx mẫu
│   └── 01_PA_supporting_docs/          <- CAD robot, manual RAPID, manual RobotStudio, backup station GoFa, manual Education Cell
│
├── code/problem1/                 <- TOÀN BỘ code MATLAB cho Problem 1 (Checkpoint 1-4)
│   ├── step1_reference_fk.m            <- FK tham chiếu bằng importrobot (Checkpoint 1)
│   ├── step2_derive_dh.m               <- tự động suy ra bảng DH từ URDF -> gofa_dh_params.mat
│   ├── DH_transform_num.m, FK_gofa.m    <- hàm FK dùng xuyên suốt cả 4 checkpoint
│   ├── step3_verify_fk.m               <- verify FK vs importrobot (Checkpoint 1)
│   ├── step4_visualize.m               <- xuất config_zero/2/3.png (Checkpoint 1)
│   ├── Jacobian_gofa.m                 <- Jacobian hình học (Checkpoint 2)
│   ├── step5_verify_jacobian.m         <- verify vs finite-diff + geometricJacobian, quét kỳ dị (Checkpoint 2)
│   ├── IK_gofa.m                       <- IK số (damped least-squares) (Checkpoint 3)
│   ├── step6_verify_ik.m               <- round-trip test, đa nghiệm, test gần kỳ dị (Checkpoint 3)
│   ├── writing_surface.m               <- định nghĩa mặt phẳng vẽ (ước lượng ban đầu, SẼ SỬA ở Checkpoint 7)
│   ├── surface_point_to_pose.m         <- (x,y) trên mặt phẳng -> pose 4x4 bút
│   ├── step_export_path.m              <- export lemniscate có sẵn trong đề -> data/path.csv
│   ├── run_pipeline.m                  <- pipeline chính: path.csv -> trajectory.csv (Checkpoint 4)
│   ├── step8_visualize_trajectory.m    <- xuất trajectory_tracking.png + gofa_lemniscate.mp4
│   ├── jtraj.m, mstraj.m               <- copy từ ví dụ Mirobot, dùng cho đoạn lead-in/lead-out
│   └── gofa_dh_params.mat, *.png, *.mp4 <- kết quả đã chạy sẵn (không cần chạy lại nếu chỉ muốn xem)
│
├── data/                           <- input/output của pipeline Checkpoint 4
│   ├── path.csv                        <- lemniscate (t,x,y) lấy từ đề bài
│   └── trajectory.csv / .mat           <- quỹ đạo khớp q(t) tính ra
│
└── web_viewer/                     <- web app Three.js xem mô hình 3D robot (dự án phụ, đang phát triển tiếp)
    ├── src/main.js, robotModel.js, style.css
    └── index.html
```

## 3. Chạy lại code (MATLAB)

Toàn bộ code Problem 1 nằm trong `code/problem1/`. Chạy MATLAB (mở thư mục này làm working directory), theo đúng thứ tự Checkpoint nếu muốn chạy lại từ đầu:

```matlab
step1_reference_fk      % FK tham chiếu
step2_derive_dh          % suy DH -> gofa_dh_params.mat
step3_verify_fk          % verify FK (Checkpoint 1)
step4_visualize          % hình minh họa FK

step5_verify_jacobian    % Jacobian + quét kỳ dị (Checkpoint 2)

step6_verify_ik          % IK + round-trip + đa nghiệm (Checkpoint 3)

step_export_path         % xuất data/path.csv
run_pipeline('../../data/path.csv', '../../data');   % Checkpoint 4
step8_visualize_trajectory
```

Muốn chạy pipeline Checkpoint 4 với **một file path mới** (ví dụ Checkpoint 10 — performance test), không cần sửa code gì, chỉ cần:

```matlab
run_pipeline('duong/dan/toi/path_moi.csv', 'thu_muc_output');
```

File path mới phải có đúng 3 cột `t, x, y` (giây, mét, trong hệ toạ độ 2D cục bộ của mặt phẳng vẽ — xem mô tả trong `writing_surface.m`).

## 4. Web viewer (dự án phụ)

```bash
cd web_viewer
npm install
npm run dev
```

Mở `http://localhost:5173`. Đây là công cụ xem mô hình 3D GoFa tương tác (kéo slider khớp, chọn mặt phẳng tham chiếu XY/XZ/YZ) — không phải một phần bắt buộc của assignment, chỉ là công cụ hỗ trợ trực quan, phát triển song song.

## 5. Khi nào mở RobotStudio

Từ Checkpoint 6 trở đi (`CHECKPOINTS.md`). File backup station nằm ở:
`extracted/01_PA_supporting_docs/PA_supporting_docs/problem2/15000-500800_BACKUP_2024-08-27_GOFA_working_version.zip`
— mở bằng RobotStudio: *Import System > restore from backup*.
