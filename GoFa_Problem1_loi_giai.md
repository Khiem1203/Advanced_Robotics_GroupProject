# GoFa Practical Assessment, Problem 1: lời giải từng bước (trên URDF của thầy)

Tính trên file `gofa.urdf` thầy đưa. Mọi số trong tài liệu này do code trong thư mục sinh ra (`python verify.py` chạy lại được toàn bộ, kết quả nằm trong `results.json`).

## 0. Giả định cần bạn xác nhận (rất quan trọng)

| # | Giả định | Vì sao quan trọng | Cách xác nhận |
|---|---|---|---|
| 1 | Frame `end_effector` của URDF là **đầu bút**, và bút chỉ dọc **trục z** của frame này | Quyết định hướng cầm bút khi IK. Đổi trục: sửa `PEN_AXIS` trong `gofa_model.py` | Hỏi thầy / xem Cell manual / tooldata trong RobotStudio |
| 2 | Chiều dài bút thêm ngoài frame này = 0 (`PEN_EXTRA`) | Sai số chiều dài bút = sai nét vẽ | Đo bút thật, hoặc chạm 4 góc ở P2a rồi hiệu chỉnh |
| 3 | Mặt vẽ là mặt phẳng nằm ngang `z = 0.05 m`, tâm `x = 0.45 m` | Chỉ là **chỗ giữ chỗ**. Thay bằng 4 góc đo thật ở P2a (`plane_from_corners`) | RAPID chạm 4 góc |
| 4 | Dấu và góc 0 của khớp trong URDF giống ABB/RAPID | URDF này có trục khớp 2, 3, 5 hướng **−y**. Nếu RAPID quy ước ngược dấu thì robot chạy sai | So FK với RobotStudio ở vài cấu hình (đúng yêu cầu verify của đề) |

Ngoài ra: giới hạn khớp trong URDF này là cùng một khoảng cho cả 6 khớp: **−157.3° đến +160.0°** (−2.7453 đến 2.7925 rad). Code dùng đúng số này.

## 1. Checkpoint 1a: FK và DH (Lecture 3, và Lecture 2 cho ma trận biến đổi)

### Bước 1. Đọc hình học từ URDF
Mỗi `<joint>` có `origin xyz`, `rpy` (quy ước X-Y-Z fixed angles, Lecture 2) và `axis`. Nhân các `origin` dọc chuỗi ở q = 0, rồi xoay `axis` sang base frame (Lecture 2: chuỗi transform). Kết quả (base frame, q = 0):

| Khớp | Trục (base) | Một điểm trên trục |
|---|---|---|
| 1 | +z | (0, 0, 0.1865) |
| 2 | −y | (0, −0.086, 0.26302) |
| 3 | −y | (0, −0.085, 0.70702) |
| 4 | +x | (0.0970, −0.00002, 0.817) |
| 5 | −y | (0.47003, −0.00002, 0.817) |
| 6 | +x | (0.53841, −0.00002, 0.897) |

Trượt điểm dọc trục không đổi đường trục, nên khớp 1 và khớp 2 **cắt nhau** tại độ cao 0.26302 m (0.1865 + 0.07652).

### Bước 2. Gán frame theo luật DH (Lecture 3)
- z_i dọc trục khớp i; x_{i−1} dọc **đường vuông góc chung** giữa z_{i−1} và z_i (hai trục cắt nhau thì x = z_{i−1} × z_i); gốc frame ở chân đường vuông góc.
- Dùng **modified DH (Craig)**, đúng convention của khóa. Ma trận mỗi khớp (slide DH):

  T(i−1→i) = Rot_x(α_{i−1}) · Trans_x(a_{i−1}) · Rot_z(θ_i) · Trans_z(d_i)

### Bước 3. Đọc 4 tham số cho từng khớp
- a_{i−1}: khoảng cách giữa z_{i−1} và z_i dọc x_{i−1}
- α_{i−1}: góc từ z_{i−1} đến z_i quanh x_{i−1}
- d_i: dịch dọc z_i giữa hai chân đường vuông góc
- θ_i = q_i + offset (offset là góc giữa x_{i−1} và x_i khi q = 0)

Bảng DH nhận được (script `derive_dh.py` làm tự động, bảng chạy trong code ghi đủ chữ số):

| i | a_{i−1} [m] | α_{i−1} | d_i [m] | θ_i |
|---|---|---|---|---|
| 1 | 0 | 0 | 0.26302 | q1 |
| 2 | 0 | +90° | 0 | q2 + 90° |
| 3 | 0.44400 | 0 | 0.00002 | q3 |
| 4 | 0.10998 | +90° | 0.47003 | q4 + 180° |
| 5 | 0 | +90° | 0 | q5 + 180° |
| 6 | 0.08000 | +90° | 0 | q6 |

Chú ý: d3 = 2×10⁻⁵ m, d5 ≈ 3×10⁻⁷ m và các góc `1.5708` (thay vì π/2) là các số lẻ nhỏ có sẵn trong URDF. Code giữ nguyên chúng nên FK khớp URDF đến ~10⁻¹⁰ m. Khi viết report có thể làm tròn, nhưng khi đó sai số FK so với URDF sẽ lớn hơn (chưa đo).

Frame cuối: URDF thầy đặt `end_effector` lệch khỏi trục khớp 6. Hằng số chuyển từ frame DH 6 sang đầu bút (tính từ URDF ở q = 0):

- R = [[0, −1, 0], [0, 0, −1], [1, 0, 0]]
- p = (0, −0.1527, 0.19448) m

### Bước 4. FK
T_base→tip = T₀¹ T₁² T₂³ T₃⁴ T₄⁵ T₅⁶ · C_tool (nhân chuỗi, Lecture 2/3).
Ở q = 0, đầu bút nằm tại (0.6645, 0.1527, 0.8970) m.

### Bước 5. Verify (bắt buộc)
So FK-DH với (a) thư viện `yourdfpy` đọc URDF độc lập và (b) chuỗi transform URDF tự viết, trên 2000 cấu hình ngẫu nhiên trong giới hạn khớp:
- sai số vị trí lớn nhất **8.0×10⁻¹¹ m**, sai số hướng lớn nhất **2.9×10⁻¹¹ rad**.

## 2. Checkpoint 1b: Jacobian và điểm kỳ dị (Lecture 4–5)

### Bước 1. Column method (Lecture 5)
Với khớp quay i, cột i của J (trong base frame):

  J_i = [ z_i × (p_e − p_i) ; z_i ]

z_i, p_i là trục z và gốc của frame DH i (cột 3, cột 4 của T₀ⁱ), p_e là đầu bút. J là 6×6: 3 hàng trên là vận tốc dài, 3 hàng dưới là vận tốc góc.

### Bước 2. Verify
So với sai phân hữu hạn của FK (vị trí: (p(q+δ) − p(q−δ))/2δ; hướng: log của R(q+δ)R(q−δ)ᵀ): 500 cấu hình, sai khác lớn nhất **4.2×10⁻¹⁰**.

### Bước 3. Điểm kỳ dị
Kỳ dị khi det J = 0 (σ_min = 0, Lecture 5). Tìm bằng cực tiểu hóa σ_min trong giới hạn khớp từ 80 điểm đầu ngẫu nhiên, thu được 80 cấu hình kỳ dị. Phân loại theo hình học:

| Loại | Điều kiện | Số cấu hình (trên 80) |
|---|---|---|
| Khuỷu duỗi hoặc gập | cos Δ = ±1 (tam giác vai-khuỷu-cổ tay suy biến) | 41 |
| Vai | giao điểm J4/J5 nằm gần trục khớp 1 (< 2 cm) | 12 |
| Cổ tay kiểu q5 = 0 hoặc π | | **0** |
| Chưa phân loại | các họ kỳ dị do cổ tay lệch | 27 |

Nhận xét thẳng: GoFa có **cổ tay lệch** (trục J6 không đi qua giao điểm J4/J5) và đầu bút lệch khỏi trục J6, nên kỳ dị cổ tay kiểu sách giáo khoa (q5 = 0) **không xảy ra**. Phần "chưa phân loại" bạn nên nói rõ trong report là xác định bằng số (σ_min), chưa có công thức đóng. Bản đồ conditioning trên mặt bàn ở `fig_conditioning.png`; đường vẽ lemniscate đều có σ_min ≥ 0.27.

## 3. Checkpoint 1c: IK (Lecture 3 và 5)

Cổ tay lệch nên không tách được vị trí/hướng như cổ tay cầu. Cách làm bán giải tích, có kiểm chứng:

### Bước 1. Đổi từ pose đầu bút về frame 6
T₆ = T_tip · C_can⁻¹, lấy p6 (gốc frame 6) và R6 (cột 1 = trục khớp 6).

### Bước 2. Cổ tay: tìm q6 bằng tìm nghiệm 1 biến
Điểm giao J4/J5, ký hiệu p5, cách p6 một đoạn 0.08 m theo z5 (z5 ⟂ trục J6, góc quanh trục là q6):

  p5(q6) = p6 − 0.08·z5(q6)

### Bước 3. Vai và khuỷu: giải tích (Lecture 3, tay 2 khớp phẳng)
Với p5, đặt r = khoảng cách ngang (có dấu), h = z − 0.26302, l2 = 0.444, l3 = √(0.47003² + 0.10998²) = 0.48274, φ = atan2(0.10998, 0.47003):

  cos Δ = (r² + h² − l2² − l3²) / (2·l2·l3)
  q3 = Δ − 90° + φ, q2 = atan2(r, h) − atan2(l3 sin Δ, l2 + l3 cos Δ)

q1 = atan2(p5y, p5x) (hoặc + π). Hai nhánh q1 × hai dấu của Δ cho 4 cấu hình tay. (Công thức này viết cho các trục +y; URDF thầy có trục khớp 2, 3, 5 hướng −y nên q_URDF = −q cho ba khớp này.)

### Bước 4. Hướng cổ tay
R₃ᵀ·R₅ phải có dạng R_x(q4)·R_y(q5), nên phần tử M(1,2) = 0 là phương trình cho q6. Giải bằng quét + `brentq`. Rồi q4 = atan2(M32, M22), q5 = atan2(M13, M11).

### Bước 5. Làm mịn và lọc
Làm mịn bằng Newton/DLS với mô hình DH chính xác (Lecture 5), lọc theo giới hạn khớp, bỏ nghiệm trùng.

### Bước 6. Verify
300 pose ngẫu nhiên (từ q ngẫu nhiên → FK → IK):
- Số nghiệm mỗi pose: 1 đến 16 (trung bình 7.6), khớp lý thuyết tối đa 16 của robot 6R tổng quát.
- FK(IK) − T: sai số lớn nhất **9.5×10⁻¹³**.
- q gốc nằm trong tập nghiệm: 293/300 (7 trường hợp còn lại gần kỳ dị, σ_min rất nhỏ).
- IK số (DLS từ seed ngẫu nhiên) hội tụ 93/100, và **cả 93 nghiệm đều trùng một nghiệm giải tích**.

Thảo luận cần có trong report: nhiều nghiệm (nhánh vai trước/sau, khuỷu lên/xuống, cổ tay), nghiệm bị giới hạn khớp loại bớt, và gần kỳ dị thì DLS giảm bước (Lecture 5).

## 4. Checkpoint 1d: mô phỏng quỹ đạo

### Bước 1. Mặt vẽ
Mặt phẳng trong base frame: gốc O, hai vector đơn vị u, v, pháp tuyến n = u × v. Hiện dùng chỗ giữ chỗ: O = (0.45, 0, 0.05), u = x, v = y. Sau P2a: `plane_from_corners(4 góc đo)` fit mặt phẳng bằng SVD (pháp tuyến = vector kỳ dị nhỏ nhất).

### Bước 2. File path
Lemniscate (Bernoulli), s = 2πt/T, bán kính A = 0.08 m, T = 20 s, 50 Hz:

  x = A·cos s / (1 + sin² s), y = A·sin s·cos s / (1 + sin² s)

Lưu `lemniscate.csv` với cột `t, x, y` (s, m, m).

### Bước 3. Từ 2D sang 3D và hướng bút
P(t) = O + x(t)·u + y(t)·v. Bút vuông góc mặt: trục bút = −n. Góc quay quanh trục bút (roll) là **tự do**, nên quét 12 giá trị (mỗi 30°) × mọi nhánh IK ở điểm đầu, chọn tổ hợp khả thi có σ_min và lề giới hạn khớp tốt nhất. Kết quả: roll = 120°.

### Bước 4. Bám đường (Figure 3 của đề)
So sánh ba cách:
- **open**: q̇ = J⁺·v_d (không phản hồi)
- **clik**: q̇ = J⁺·(v_d + K·e), K = 20 (vòng kín: feedforward + phản hồi lỗi FK)
- **newton**: bước clik, rồi 3 vòng Newton/DLS sửa lỗi tại mỗi mẫu (đề xuất dùng)

Kết quả (sai số đầu bút so với đường mong muốn, mô hình nội bộ):

| Cách | RMS [m] | Max [m] |
|---|---|---|
| open | 7.3×10⁻⁵ | 1.3×10⁻⁴ |
| clik | 4.8×10⁻⁷ | 9.2×10⁻⁷ |
| newton | **4.9×10⁻¹⁴** | **1.5×10⁻¹³** |

Với newton: sai số hướng lớn nhất 7.8×10⁻¹² độ; sai số lệch khỏi mặt phẳng 3.6×10⁻¹⁴ m. Lý do chọn: open-loop trôi (~0.1 mm), phản hồi thuần chỉ giảm còn ~1 µm, thêm bước Newton mỗi mẫu đưa về mức số học.

Lưu ý quan trọng: robot nối các mẫu bằng nội suy tuyến tính trong không gian khớp, nên có sai số **giữa các mẫu**. Đo được: ở 50 Hz tối đa 9×10⁻⁸ m; nếu chỉ lấy mẫu 10 Hz thì 2.3×10⁻⁶ m. Hãy xuất quỹ đạo dày (≥ 50 Hz).

Kiểm tra giới hạn: tất cả khớp nằm trong [−157.3°, 160°] (q1 ≈ −24° đến −15°, q5 ≈ −114° đến −108°); tốc độ khớp lớn nhất 3.6°/s. Điểm bắt đầu (độ): q = (−17.1, −38.7, −18.1, 47.9, −113.6, 113.9). Cũng kiểm tra chéo: q bám vs nghiệm giải tích gần nhất tại 11 điểm dọc đường lệch nhau cỡ 10⁻¹¹ độ.

Đây là sai số **của mô hình**. Sai số thật trên robot sẽ lớn hơn và do mặt phẳng, chiều dài bút, dấu/góc 0 khớp (xem mục 0), nên phải đo ở P2a.

### Bước 5. Xuất file và tái lập
`joint_trajectory.csv`: cột `t, q1…q6` (rad), rồi `q1_deg…q6_deg`. Chạy với file path mới (định dạng `t,x,y` đúng như P2b), không sửa code:

```
python pipeline.py new_path.csv [plane.json] [joint_trajectory.csv]
```

## 5. Việc tiếp theo (Problem 2)
1. Xác nhận 4 giả định ở mục 0 (đặc biệt trục bút và dấu khớp 2, 3, 5).
2. Viết RAPID chạm 4 góc → `plane_from_corners` → chạy lại pipeline.
3. Xuất `jointtarget` (độ) cho `MoveAbsJ`, chạy RobotStudio trước rồi mới robot thật.

## 6. Danh sách file
`gofa_course.urdf` (URDF thầy), `urdf_tools.py` (đọc URDF, FK gốc), `derive_dh.py` (rút DH tự động), `gofa_model.py` (DH, FK, Jacobian), `ik.py` (IK), `pipeline.py` (path → quỹ đạo khớp), `verify.py` (chạy mọi kiểm tra), `results.json`, `fig_trajectory.png`, `fig_conditioning.png`, `lemniscate.csv`, `joint_trajectory.csv`.
