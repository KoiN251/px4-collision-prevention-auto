# Scope Collision Prevention theo cảm biến và máy bay

Tài liệu tra cứu: mỗi khi **đổi cảm biến hoặc khung máy bay**, điền hồ sơ mới vào đây, tính lại vận tốc tối đa và bổ sung cải tiến. Phạm vi: CP Auto "chỉ dừng" (stop-only), bảo vệ **phương ngang** (72 bin `obstacle_distance`), không bảo vệ trần / sàn.

- Script tính: `Tools/simulation/cp_stop/calibration/cp_scope_calc.py` (hồ sơ nằm trong `PROFILES`, giữ đồng bộ với file này).
- Kịch bản đo máy bay: `Tools/simulation/cp_stop/calibration/run_calibration.sh ACC:SPEED[:JERK] ...` (CP tắt, bay thẳng, ra lệnh Hold, phân tích ULog bằng `analyze_brake.py`).

## 1. Công thức

UAV thấy vật cản ở tầm hiệu dụng `R`, phải dừng trước `CP_DIST`:

```
R        = min(tầm datasheet × hệ số trừ hao, CP_RANGE, khoảng cách vật nhỏ nhất còn trúng ≥ 2 tia)
quỹ dừng = R − CP_DIST − k·σ
cần(v)   = v · t_trễ + d_phanh(v, a, jerk)
t_trễ    = chu kỳ quét + trễ xử lý cảm biến + trễ máy bay (đo)
a        = min(g·tan(góc nghiêng cảm biến chịu được), gia tốc phanh máy bay đạt được thật)
d_phanh  = v·√(v/j)                       nếu v ≤ a²/j   (S-curve tam giác, chưa chạm trần a)
         = v²/(2a) + v·a/(2j)             nếu ngược lại
v_max    = v lớn nhất với cần(v) ≤ quỹ dừng
v_scope  = 0,8 × v_max   → giới hạn MPC_XY_CRUISE / MPC_XY_VEL_MAX khi dùng CP
```

Khoảng cách theo độ phân giải: vật rộng `w` trúng ≥ 2 tia khi `d ≤ w / (2·bước góc)`.

## 2. Ràng buộc hình học của LiDAR 2D khi nghiêng

LiDAR 2D chỉ quét một mặt phẳng gắn với thân máy, nên góc nghiêng giới hạn trực tiếp khả năng thấy vật cản:

| Khi | Hiện tượng | Điều kiện để chấp nhận |
|---|---|---|
| Tăng tốc (chúi mũi góc θ) | Tia phía trước chạm đất ở `độ cao / tan θ` → vật cản giả | `độ cao / tan θ > R` (ngoài tầm thì bị `CP_RANGE` lọc) |
| Phanh (ngẩng mũi góc θ) | Tia phía trước nâng lên `d·tan θ` → lướt qua vật cản thấp | Vật cản phải cao hơn `độ cao bay + d·tan θ` |

Bay 5 m, R = 10 m: 15° → chạm đất ở 18,7 m (đạt); 20° → 13,7 m (đạt, sát); 30° → 8,7 m (**không đạt**: vật cản giả trong tầm).
Cảm biến 3D (Livox...) thay điều kiện này bằng FOV dọc.

## 3. Hồ sơ máy bay: x500 trong Gazebo (có LiDAR 2D 360°)

| Mục | Giá trị | Nguồn |
|---|---|---|
| Khối lượng | 2,064 kg thân + 0,37 kg LiDAR = 2,434 kg | model SDF |
| Lực đẩy tối đa, T/W | 4 × 8,55 N = 34,2 N, T/W = 1,43 | `motorConstant` × 1000² |
| Hover | **0,805** (thrust setpoint Z khi hover). Lực đẩy không tuyến tính theo ga: ω = 150 + 850·u (`SIM_GZ_EC_MIN/MAX`), T = k·ω² → tính ra 0,807. Không LiDAR: ~0,73. Airframe 4001 đặt `MPC_THR_HOVER` 0,60; bộ ước lượng kẹt ở trần 0,80 | **đo** 25/11/2026 |
| Nghiêng tối đa giữ độ cao | 45,7° (lực đẩy không phải giới hạn) | tính |
| Trễ: ra lệnh → bắt đầu phanh | 0,08–0,35 s (lớn nhất khi a nhỏ) | **đo** 22–25/11/2026 |
| Gia tốc phanh đỉnh đạt được | 5,1 m/s² (jerk 8); 4,4 (jerk 4); trần 5,66 không chạm dưới ~8 m/s | **đo** |
| Gia tốc phanh khi nhanh | vượt mức đặt +15–20 % ở 4–5 m/s (cản rotor) | **đo** |
| Góc nghiêng khi phanh | ≈ atan(a/g) | **đo** |

Số đo phanh (Hold từ vận tốc ổn định, CP tắt, mỗi cấu hình 1 lần):

| MPC_ACC_HOR | jerk | v (m/s) | Quãng dừng đo | Tính (không trễ) | a đỉnh | Nghiêng |
|---|---|---|---|---|---|---|
| 2 | 4 | 2 | 2,10 m | 1,5 | 1,91 | 10,1° |
| 2 | 4 | 4 | 6,38 | 5,0 | 2,39 | 11,2° |
| 3 | 4 | 3 | 2,96 | 2,6 | 2,95 | 15,6° |
| 3 | 4 | 5 | 7,12 | 6,0 | 3,45 | 16,6° |
| 5,66 | 4 | 3 | 2,84 | 2,6 | 3,32 | 17,8° |
| 5,66 | 4 | 5 | 5,89–5,93 | 5,6 | 4,40 | 22,5° |
| 5,66 | 6 | 5 | 5,07 | 4,6 | 4,96 | 25,3° |
| 5,66 | 8 | 5 | 4,62 | 3,9 | 5,09 | 26,3° |

Nhận xét: tăng jerk 4 → 8 chỉ rút quãng dừng ~22 % nhưng nghiêng thêm ~4°. Khuyến nghị jerk 4–6 khi dùng LiDAR 2D.
"Đặt 3 chỉ đạt 2,6 m/s²" **không tái hiện** trong Auto (đo được 3,1–3,3 khi tăng tốc).

## 4. Hồ sơ cảm biến

| Cảm biến | Loại | Tầm (datasheet) | Trừ hao | Bước góc | Tần số | Nhiễu σ | FOV | Ghi chú |
|---|---|---|---|---|---|---|---|---|
| `lidar_2d_360` (SITL) | 2D | 0,1–30 m | 1,0 (lý tưởng) | 0,25° (1440 tia) | 30 Hz | 1 mm | 360° ngang | Quá sạch so với thực tế |
| _(cảm biến thật — điền khi chọn)_ | | | | | | | | |

## 5. Scope đã chốt

| Cấu hình | R | CP_DIST | Nghiêng tối đa | t_trễ | v_max lý thuyết | **v_scope** | Kiểm chứng |
|---|---|---|---|---|---|---|---|
| x500 SITL + `lidar_2d_360`, bay ≥ 5 m | 10 m | 2 m | 15° | 0,38 s | 4,9 m/s | **4 m/s** (3,9) | M3: từ 5,09 m/s dừng cách tường 2,52 m (nghiêng tới 30°) |

Kiểm chứng 25/11/2026 (cruise 4 m/s, `CP_BRAKE_ANGLE` 15°, CP_DIST 2, CP_RANGE 10; clearance = tâm UAV tới mặt vật cản, nhỏ nhất cả chuyến):

| Kịch bản | Độ cao | Clearance nhỏ nhất | Nghiêng lớn nhất | Kết quả |
|---|---|---|---|---|
| M1 khối | 5 m | 2,47 m | 12,8° | Dừng, Hold lần 1 |
| M2 khối | 10 m | 2,48 | 13,2° | Dừng, Hold |
| M3 tường, chạy đà 20 m | 5 m | 2,65 | 14,3° | Dừng, Hold |
| M4 tường chéo 45° | 5 m | 2,52 | 15,0° | Dừng, Hold |
| M5 dọc tường bên 1,5 m | 5 m | 2,26 (góc tường) | 14,0° | **Dừng sai** (A3, chưa sửa) |
| M6 qua low_block | 5 m | — | 13,7° | Không dừng (đúng) |
| M7 mất LiDAR 3 s | 5 m | — | 14,4° | NO_DATA → Hold sau 2,1 s |
| M8 vào lại Mission | 5 m | 2,23 (lần phanh 2) | 12,9° | Phanh và Hold lại |
| M1 khối | 2,5 m | 2,51 | 12,9° | Dừng, không vật cản giả |
| M3 tường | 2,5 m | 2,61 | 14,0° | Dừng, không vật cản giả |

Không chuyến nào vào CRITICAL. Nghiêng ≤ 15° đúng giới hạn đặt.

Manual (Position mode, CP gốc upstream) — 26/11/2026, bay 5 m vào `single_block`, CP_DIST 2, CP_RANGE 10:

| Kịch bản | `CP_GUIDE_ANG` | Gần nhất | Dừng ở | Nghiêng lớn nhất | Kết quả |
|---|---|---|---|---|---|
| Đẩy stick 2 m/s | 30 (mặc định) | 3,25 m | — | 9,6° | Gần dừng ~3,7 m rồi **trượt vòng qua khối** |
| Đẩy stick 4 m/s | 30 | 2,62 | — | 15,9° | Còn 1,1 m/s ở 3 m, **trượt vòng qua khối** |
| Đẩy stick 2 m/s | 0 | 3,58 | 3,60 | 3,7° | Dừng |
| Đẩy stick 4 m/s | 0 | 2,04 | 2,73 | 9,3° | Dừng (vọt 0,7 m rồi lùi) |
| Thả stick ở 6 m, 4 m/s (đã chậm còn 2,9) | 30 | 3,61 | 3,80 | 11,0° | Dừng |
| Thả stick ở 3 m, 2 m/s (đã chậm còn 0,38) | 30 | 2,97 | 2,99 | 6,0° | Dừng |

Stop-only cần `CP_GUIDE_ANG` = 0: đã đặt trong airframe 4250 (26/11), máy thật cần đặt tham số này.

Sau khi tách thư viện `collision_stop` và sửa lỗi (26/11/2026, `CP_PATH_W` 0,8 m, `CP_BRAKE_ANGLE` 15°; `scenarios/fix_v4.out`, `fix_manual.out`):

| Kịch bản | Trước (25/11) | Sau |
|---|---|---|
| M1 / M2 / M8 | dừng 2,23–2,48 m | dừng 2,56–2,59 m, Hold lần 1 (M8: 2 lần) |
| M3 tường | 2,65 m; giảm tốc khi qua khối cách 8 m | 2,65 m; không giảm tốc khi qua khối |
| M4 chéo 45° | 2,52 m | 2,50 m |
| M5 dọc tường | **dừng sai** ở góc tường | **bay hết đường**, cách tường 1,56 m, không phanh |
| M6 / M7 | OK | OK (M7: Hold sau mất dữ liệu) |
| Bay 2,5 m (M1 / M3) | 2,51 / 2,61 m | 2,61 / 2,68 m |
| Manual đẩy stick 4 m/s | — | dừng 2,58 m (gần nhất 2,04 m), không vòng qua |
| Manual thả stick ở 6 m | 3,80 m | 3,76 m |

Nghiêng ≤ 15°, không CRITICAL ở mọi chuyến.

Điều kiện đi kèm: vật cản phải cắt qua mặt phẳng quét (cao hơn độ cao bay + 2,7 m ở 10 m khi phanh 15°); vật mảnh hơn 0,1 m có thể không thấy ở 10 m.

## 6. Quy trình khi đổi cảm biến / máy bay

1. Điền hàng mới ở mục 4 (từ datasheet + cách lắp: độ cao, góc lắp).
2. Nếu đổi khung: chạy `run_calibration.sh` (vd. `3:3 3:5 5.66:5`) để có trễ và gia tốc thật; cập nhật mục 3.
3. Chọn góc nghiêng cho phép theo mục 2 (2D) hoặc FOV dọc (3D).
4. Thêm hồ sơ vào `PROFILES` trong `cp_scope_calc.py`, chạy, ghi kết quả vào mục 5.
5. Kiểm chứng: bay thẳng vào tường ở `v_scope` với CP bật (`run_scenarios.sh M3:5:<v>`), xác nhận dừng ≥ CP_DIST.

## 7. Việc còn mở / cải tiến

- `MPC_THR_HOVER` của airframe 4250 nên đặt 0,80 (trần của tham số) hoặc giảm khối lượng LiDAR mô phỏng (0,37 kg là nặng) — chưa đổi.
- Chưa đo vọt lố độ cao và ga tối đa khi phanh với jerk cao.
- Đo trên máy thật: trễ, gia tốc phanh, nhiễu và tỉ lệ điểm "ma" (D6) của cảm biến thật.
- Lỗi A8: `v_safe` tính theo `brake_accel` (30°) — nên đồng bộ với góc nghiêng chốt ở mục 5 (vd. tính `v_safe` theo `normal_accel`).
- Cân nhắc bỏ qua scan khi nghiêng > ngưỡng (giảm vật cản giả khi nghiêng).
