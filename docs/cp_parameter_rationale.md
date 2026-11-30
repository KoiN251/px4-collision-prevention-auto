# Lý do chọn thông số Collision Prevention (stop-only)

Ngày lập: 27/11/2026. Nguồn: lịch sử trao đổi, code trên `feature/cp-stop-only`, `docs/cp_scope_profiles.md`, `docs/cp_issue_status.md`, các chuyến SITL.

Mọi số "đo" ở đây là **đo trong SITL** (x500 + `lidar_2d_360`). Chưa có số đo trên máy thật.

Cột **Căn cứ** cho biết con số từ đâu ra:

| Ký hiệu | Nghĩa |
|---|---|
| **Tính** | suy ra từ công thức |
| **Đo** | đo trong SITL |
| **Chọn** | người chủ dự án quyết định |
| **Ước** | ước lượng kỹ thuật, chưa có tính toán hay thử nghiệm để tối ưu |
| **PX4** | giữ mặc định upstream |

## 1. Bảng tổng hợp

| Thông số | Giá trị | Căn cứ | Mục |
|---|---|---|---|
| `CP_RANGE` | 10 m | Chọn + Tính + Đo | 3 |
| `CP_DIST` | 2 m (mặc định firmware −1 = tắt) | Chọn | 3 |
| `CP_BRAKE_ANGLE` | 15° | Tính + Đo | 4 |
| `CP_MAX_ANGLE` | 10° | Ước (giữ từ code cũ) | 4 |
| Vận tốc scope | 4 m/s | Tính + Đo | 5 |
| `CP_DELAY` | 0,4 s | PX4 + Đo | 6 |
| `MPC_JERK_AUTO` | 4 m/s³ | PX4 + Đo | 6 |
| Timeout dữ liệu | 250 ms | Chọn + Đo | 7 |
| `CP_PATH_W` | 0,8 m | Ước + Tính + Đo | 8 |
| Ngưỡng dừng / nhả | 0,2 / 0,5 m | Ước | 9 |
| `CP_RESUME_T` | 2 s | Chọn | 9 |
| Bật / tắt gia tốc phanh | 0,1 / 0,3 m/s | Ước + Đo | 9 |
| Hằng số phụ | xem bảng | Ước | 10 |
| `CP_GUIDE_ANG` | 0 (airframe 4250) | Đo | 11 |

## 2. Công thức dùng để tính

Gia tốc ngang từ góc nghiêng: `a = g·tan θ`

| θ | 10° | 15° | 20° | 30° | 45° |
|---|---|---|---|---|---|
| a (m/s²) | 1,73 | 2,63 | 3,57 | 5,66 | 9,81 |

Có **hai công thức quãng dừng khác nhau**, cần phân biệt:

**(A) Công thức scope** (`cp_scope_calc.py`, khớp số đo phanh trong 0,1–0,4 m khi đã tính trễ):

```
d = v·√(v/j)                 nếu v ≤ a²/j
d = v²/(2a) + v·a/(2j)       nếu v > a²/j
```

**(B) Công thức firmware** (`computeMaxSpeedFromDistance`, `StopLimiter` dùng khi bay):

```
d = v²/(2a) + 2·a·v/j
stopping_distance = khoảng cách dọc hướng bay − CP_DIST − v·(CP_DELAY + tuổi dữ liệu)
v_an_toàn = 0,5·(−b + √(b² + 8·a·stopping_distance)),  b = 4a²/j
```

(B) tính phần jerk là `2av/j`, (A) là `av/(2j)`, nên (B) bảo thủ hơn nhiều.

## 3. Tầm xét `CP_RANGE` = 10 m và khoảng giữ `CP_DIST` = 2 m

**`CP_RANGE`.** LiDAR mô phỏng xa 30 m nhưng cảm biến thật thường kém hơn. Đã cân nhắc 10 hoặc 12 m, chốt 10 m. Tham số chỉ lọc trong CP; `obstacle_distance` vẫn giữ 30 m để ghi log.

Tầm hiệu dụng = giá trị nhỏ nhất của:

- tầm cảm biến × hệ số trừ hao: 30 × 1,0 = 30 m;
- `CP_RANGE`: 10 m;
- tầm để vật rộng 0,1 m trúng ≥ 2 tia (bước 0,25°): `0,1 / (2 × 0,00436 rad)` = 11,5 m.

Kết quả: **R = 10 m**. Với cảm biến thật phải tính lại, nhất là hệ số trừ hao (0,7–0,8).

**`CP_DIST`.** 2 m là giá trị chọn để thử, không phải kết quả tính. Khoảng cách tính từ **tâm** UAV; với x500 (đầu cánh quạt ~0,39 m, mục 8) còn khoảng 1,6 m trống.

Quỹ để dừng: `R − CP_DIST − 3σ = 10 − 2 − 0,003 ≈ 8 m`.

## 4. Góc nghiêng: `CP_BRAKE_ANGLE` = 15°, `CP_MAX_ANGLE` = 10°

LiDAR 2D nghiêng theo thân. Bay cao 5 m:

| Nghiêng | Tia chúi chạm đất ở `5/tan θ` | Tia ngẩng nâng lên ở 10 m `10·tan θ` |
|---|---|---|
| 10° | 28,4 m | 1,76 m |
| **15°** | **18,7 m** (ngoài 10 m, đạt) | **2,68 m** |
| 20° | 13,7 m (sát) | 3,6 m |
| 30° | 8,7 m (**trong tầm → vật cản giả**) | 5,77 m |

Hệ quả của 15°: vật cản phải cao hơn độ cao bay + 2,7 m thì tia mới không lướt qua khi đang phanh ở 10 m.

Góc lớn hơn cũng không giúp firmware bay nhanh hơn. Vận tốc an toàn ở vật cản 10 m (công thức B, trễ 0,4 s, jerk 4):

| `CP_BRAKE_ANGLE` | 10° | **15°** | 20° | 30° (giá trị cũ) |
|---|---|---|---|---|
| v_an_toàn | 3,51 | **3,39** | 3,06 | 2,33 m/s |

Lý do: số hạng `2av/j` tăng theo `a`. Đổi 30° → 15° ngày 26/11.

Lưu ý:

- Góc này giới hạn gia tốc của quỹ đạo, không phải góc nghiêng thật. Bộ điều khiển vận tốc cộng thêm ~3° (đo 17,5° trước khi sửa A15; sau sửa ≤ 15,2°).
- `CP_MAX_ANGLE` 10° (1,73 m/s², dùng khi tăng tốc / bay thường) giữ từ code ban đầu, chưa có tính toán riêng.
- `kMaxCpTiltDeg` = 45° chỉ là chốt chặn cấu hình sai (`MPC_TILTMAX_AIR` cho đặt tới 89°).

## 5. Vận tốc scope 4 m/s

Theo công thức (A), với `t_trễ = 1/30 + 0,35 = 0,383 s`, jerk 4, quỹ 8 m:

| Nghiêng | 10° | **15°** | 20° | 30° |
|---|---|---|---|---|
| v_max | 4,32 | **4,88** | 5,16 | 5,24 m/s |
| × 0,8 | 3,46 | **3,90** | 4,12 | 4,19 m/s |

Chốt **4 m/s** (làm tròn từ 3,9) ở 15°.

Từ 15° lên 30° chỉ thêm 0,36 m/s v_max, đổi lại tia chạm đất trong tầm. Đó là lý do không dùng 30°.

**Khác biệt với firmware (nên biết).** Theo công thức (B), khoảng cách tối thiểu tới vật cản để chưa bị giới hạn vận tốc:

| v (m/s) | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| Firmware (B) | 3,9 | 6,2 | 8,9 | **11,9** | 15,3 m |
| Scope (A) | 2,9 | 4,2 | 5,9 | **7,9** | 10,3 m |

Vì 11,9 m > `CP_RANGE`, khi bay 4 m/s mà vật cản vừa lọt vào tầm 10 m, CP hạ ngay trần xuống ~3,4 m/s rồi giảm dần:

| Khoảng cách dọc (m) | 2,5 | 3 | 4 | 5 | 6 | 7 | 8 | 10 |
|---|---|---|---|---|---|---|---|---|
| v_an_toàn (m/s) | 0,28 | 0,55 | 1,05 | 1,50 | 1,92 | 2,32 | 2,69 | 3,39 |

Đây là phía an toàn. Firmware **không** tự ép `MPC_XY_CRUISE` ≤ 4 m/s; giới hạn scope phải đặt bằng tham số.

**Kiểm chứng:** 4 m/s, các lần dừng trước vật cản đều cách 2,32–2,61 m (tâm UAV), nghiêng ≤ 15,2°, không CRITICAL (bộ 25 kịch bản 27/11). Ngoại lệ ngoài scope: vật cản hiện ra đột ngột cách 5,4 m ở 4 m/s → dừng 0,86 m rồi trôi chạm khối (A20).

## 6. `CP_DELAY` = 0,4 s và `MPC_JERK_AUTO` = 4 m/s³

**Trễ.** Đo "ra lệnh → bắt đầu phanh": 0,08–0,35 s (lần đo khác 0,28–0,43 s tính tới 20 % gia tốc đỉnh). Giữ mặc định 0,4 s.

**Jerk.** Đo ở 5 m/s, a trần 5,66:

| Jerk | Quãng dừng đo | a đỉnh | Nghiêng |
|---|---|---|---|
| 4 | 5,9 m | 4,40 | 22,5° |
| 6 | 5,07 m | 4,96 | 25,3° |
| 8 | 4,62 m | 5,09 | 26,3° |

Jerk 8 rút ~22 % quãng dừng nhưng nghiêng thêm ~4°. Giữ 4. Mỗi cấu hình mới đo 1 lần.

**Hover.** Đo được 0,805; airframe vẫn đặt `MPC_THR_HOVER` 0,60 (**chưa đổi**).

## 7. Timeout dữ liệu 250 ms

Yêu cầu: rút từ 500 ms (upstream) xuống còn 5 chu kỳ. 5 chu kỳ × 50 ms = 250 ms, tức giả định LiDAR 20 Hz (LiDAR SITL chạy 30 Hz ≈ 7 chu kỳ).

Đo ở 4 m/s (M7):

| | 500 ms | 250 ms |
|---|---|---|
| Phát hiện mất sau | 504 ms | 252 ms (0,94 m) |
| Quãng phanh | — | 4,51 m |
| Tổng từ lúc mất | 6,45 m | **5,45 m** |

So với quỹ 8 m còn dư ~2,5 m.

Điều kiện: LiDAR **≥ ~10 Hz**. Ở 5 Hz (200 ms/bản tin) chỉ trễ một bản tin là dừng giả.

## 8. Hành lang `CP_PATH_W` = 0,8 m

Quá trình: đề xuất 1,5 m rồi ~0,6 m, cuối cùng đặt mặc định 0,8 m.

Hình học x500 (model SDF): rotor ở (±0,174; ±0,174) → tay đòn 0,246 m; cánh quạt trong model dài 0,279 m (bán kính 0,14 m) → **đầu cánh ≈ 0,39 m**. Biên còn lại: 0,8 − 0,39 ≈ 0,41 m.

Sai số do bin 5° (`d·sin 2,5°`):

| d (m) | 2 | 2,5 | 5 | 7 | 10 |
|---|---|---|---|---|---|
| Sai số ngang (m) | 0,09 | 0,11 | 0,22 | 0,31 | 0,44 |

Đo SITL: M9 (lệch 0,6 m) dừng; M5 (tường cách 1,5 m) bay qua; M10 (cách mặt khối 1,0 m) nằm đúng vùng sai số nên có thể dừng (A16, chấp nhận: thà dừng nhầm).

**Nón vùng mù** suy ra từ tham số này: `atan(0,8 / 2) + 2,5° = 24,3°`.

Quy tắc khi đổi khung: bán kính tới đầu cánh + ~0,4 m.

Thiết kế trước đó từng dự kiến nón ±45° kèm hành lang; code hiện tại **chỉ dùng hành lang**, không có nón ±45°.

## 9. Máy trạng thái

| Thông số | Giá trị | Lý do |
|---|---|---|
| `stop_margin` | 0,2 m | Dừng khi `stopping_distance` ≤ 0,2 m (đã trừ `CP_DIST` và trễ). Không đợi về đúng 0 |
| `resume_margin` | 0,5 m | Cao hơn ngưỡng dừng 0,3 m để nhiễu không gây dừng–đi liên tục |
| `CP_RESUME_T` | 2 s | Theo yêu cầu: "đứng, còn ở Mission, 2 s sau hết vật cản thì bay tiếp" |
| `brake_accel_enter_margin` | 0,1 m/s | Dùng gia tốc phanh khi vận tốc đã chạm trần (A8) |
| `brake_accel_exit_margin` | 0,3 m/s | Trễ để không bật/tắt liên tục; không dùng gia tốc phanh khi tăng tốc (A15: nghiêng 17,5° → 14,6°) |

Giá trị 0,2 / 0,5 / 0,1 / 0,3 là ước lượng; SITL cho kết quả tốt nhưng chưa thử các giá trị khác để so sánh.

`CP_STOP_VEL` (0,2 m/s) đã bỏ: trùng với lúc UAV giảm tốc tới waypoint gần vật cản, gây xin Hold nhầm.

## 10. Hằng số phụ

| Hằng | Giá trị | Mục đích | Căn cứ |
|---|---|---|---|
| `kMinTravelDirection` | 0,1 m hoặc m/s | Vector ngắn hơn thì hướng chủ yếu là nhiễu | Ước |
| `kMinDriftCheckSpeed` | 0,5 m/s | Trên mức này kiểm thêm hành lang theo vận tốc đo (A12) | Ước; M16 gió 2 N đạt |
| `kMinUnknownConeDistance` | 0,5 m | Tránh nón mù mở tới 90° khi `CP_DIST` = 0 | Ước |
| `kTooCloseStoppingDistance` | −1 m | Giá trị âm bất kỳ để đánh dấu critical (tia dưới tầm tối thiểu) | Quy ước |
| `kMaxCpTiltDeg` | 45° | Khớp `@max` của tham số CP | Quy ước |

## 11. Tham số Manual

`CP_GUIDE_ANG` = 0 trong airframe 4250. Đo với giá trị mặc định 30°: UAV trượt vòng qua khối, trái mục tiêu chỉ dừng. Với 0: dừng ở 2,73 m (4 m/s, gần nhất 2,04 m). Máy thật phải tự đặt.

Manual vẫn dùng CP upstream (công thức và giới hạn riêng), nên scope 4 m/s và các bảng ở mục 5 là cho **Auto**.

## 12. Việc cần làm trước khi tin các con số trên máy thật

1. Đo trễ, gia tốc phanh, góc nghiêng thật (`run_calibration.sh` hoặc bay đo).
2. Điền hồ sơ cảm biến thật (tầm, trừ hao, tần số ≥ 10 Hz, nhiễu, vùng mù) rồi chạy lại `cp_scope_calc.py`.
3. Đo bán kính khung thật để đặt `CP_PATH_W`.
4. Đặt `MPC_THR_HOVER` theo số đo.
5. Xem lại các giá trị "Ước" bằng log bay thật.

**Tài liệu cần cập nhật:** `docs/cp_scope_profiles.md` còn nhắc Hold, A3 "chưa sửa" ở bảng cũ và A8 với 30°; mô tả `CP_RANGE` trong firmware còn ví dụ 30° (2,3 m/s) dù mặc định nay là 15°.
