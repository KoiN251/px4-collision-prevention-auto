# Trạng thái lỗi Collision Prevention (stop-only)

Cập nhật 27/11/2026 (mục 9, 10). Bản trước: 26/11/2026 (sau khi tách thư viện `collision_stop`, xem `docs/collision_stop_module.md`), nhánh `feature/cp-stop-only`. Đối chiếu với code hiện tại, không chỉ với báo cáo.
Mã lỗi theo `docs/cp_report_tong_hop.md` (D = dữ liệu, M = Manual, A = Auto) và `CLAUDE.md` mục 4 (số #).

Trạng thái: **Đã sửa** · **Giảm nhẹ** (hậu quả nhỏ hơn nhưng gốc lỗi còn) · **Chưa sửa** · **Thiết kế** (giới hạn có chủ ý, cần ghi cho người vận hành).

## 1. Auto

| # | Vấn đề | Trạng thái | Ghi chú / bằng chứng |
|---|---|---|---|
| A1 (#1) | Latch không xả; dừng ở waypoint bị coi là dừng trước vật cản | **Đã sửa (bản 2)** | Bỏ latch và ngưỡng vận tốc: dừng chỉ khi quãng dừng ≤ 0,2 m / mất dữ liệu / mù hướng bay. Giảm tốc ở waypoint gần vật cản không gây dừng (gtest `slowingAtWaypointNeverStops`, SITL M12) |
| A2 (#2) | Mission/Hold/RTL chung task, `activate()` không chạy | Đã sửa | `_resetCollisionStop()` khi nav_state đổi (20/11) |
| A3 (#4) | Bin bên hông gây phanh, critical | **Đã sửa** | `StopLimiter` chỉ xét vật cản trong hành lang `CP_PATH_W` (0,8 m), khoảng cách tính dọc đường bay. SITL: M5 bay hết dọc `side_wall` (cách 1,56 m) không phanh; M3 không còn giảm tốc khi qua khối cách 8 m |
| A4 (#5, D2) | Bin ≤ `min_distance` bị bỏ | **Đã sửa (Auto)** | Bin quá gần ở nửa phía trước → critical. Manual (M1) chưa đổi |
| A5 (#3) | Xin POSCTL không chờ ack, cần RC | **Hết (bỏ đổi mode)** | 26/11 bản 2: không xin Hold/POSCTL nữa, UAV dừng và giữ vị trí ngay trong Mission, tự bay tiếp sau `CP_RESUME_T`. Nhánh Hold bị từ chối không còn tồn tại |
| A6 | CP chạy cả trong Hold → hai lệnh đổi mode | Đã sửa | CP Auto chỉ chạy trong `AUTO_MISSION` |
| A7 | Nhánh mất dữ liệu không reset latch | **Hết** | Không còn latch; mất dữ liệu → dừng trong Mission, có dữ liệu lại 2 s → bay tiếp (gtest + SITL M7) |
| A8 (#8) | Gia tốc nhảy bậc khi `braking_required` bật | **Đã sửa** | Smoother được dùng gia tốc phanh khi UAV chạm sát v_an_toàn (A15 tinh chỉnh). `CP_BRAKE_ANGLE` mặc định 15° |
| A9 | CP ghi đè gia tốc 1 g của phanh khẩn cấp | **Đã sửa** | Adapter bỏ qua giới hạn gia tốc khi `_is_emergency_braking_active` |
| A10 | `CP_AUTO_DIST` không dùng | **Đã sửa** | Đã xóa tham số |
| A11 | Góc phanh không theo `MPC_TILTMAX_AIR` | **Đã sửa** | Cả hai góc CP kẹp bởi `MPC_TILTMAX_AIR` |
| A12 (#6) | Hướng bay chỉ lấy từ setpoint | **Giảm nhẹ** | Xét thêm hành lang theo vận tốc đo (> 0,5 m/s), lấy kết quả chặt hơn. SITL gió ngang 2 N (roll ~5°, M16/M17, mục 10): dừng 2,45 m, dọc tường không dừng sai |
| A13 (#7) | Không xét bin "không biết" theo hướng bay | **Đã sửa** | Bin không biết trong nón ±atan(`CP_PATH_W`/`CP_DIST`)+2,5° → `unknown_ahead` → dừng như mất cảm biến (5 gtest StopLimiter + 1 BrakeStateMachine). SITL M13 (mục 10): dừng "blind ahead", bay tiếp sau 2 s, dừng trước khối 2,44–2,47 m |
| A14 | Hold, RTL, Takeoff, Land, Go-to không được bảo vệ | Thiết kế | Phạm vi thu hẹp còn Mission (20/11). Cần ghi vào tài liệu vận hành |
| #13 | Báo mất dữ liệu giả khi vào lại Auto | **Đã sửa** | `CollisionPrevention` mới dùng ngay scan đã có; không publish `obstacle_distance_fused` timestamp 0. SITL M8: không còn cảnh báo |
| #9 (M3) | `vel_comp_accel = INFINITY` × 0 → NaN (Manual) | **Đã sửa** | Kẹp về 0 khi không hữu hạn |
| — | UAV tự sang POSCTL lúc 98,20 s (log 02_04_17) | Không còn áp dụng | Không còn xin POSCTL |

## 2. Manual (CP gốc upstream)

| # | Vấn đề | Trạng thái | Ghi chú |
|---|---|---|---|
| M1 | Bin ≤ `min_distance` bị bỏ khi tính phanh | **Đã sửa 27/11** | Tia có trả về nhưng ≤ tầm tối thiểu (0) → phanh như vật cản ở 0 m; bin không có trả về (unknown, vùng chết) vẫn bỏ qua. 2 gtest, SITL MC (mục 10) |
| M2 | Thả stick thì CP không phanh, chỉ còn drag | Chưa sửa | SITL 26/11: chưa nguy hiểm vì CP đã hạ tốc từ ~9 m (thả ở 6 m dừng 3,80 m). Vật cản xuất hiện đột ngột (MSR, mục 10): chỉ drag, quãng dừng ~3,6 m từ 3,7 m/s, không phụ thuộc CP. Chưa sửa |
| M3 | NaN khi mọi bin ≤ `min_distance` | Chưa sửa | Hiếm với LiDAR 360° |
| M4 | Phanh theo vận tốc setpoint thay vì vận tốc đo | Chưa sửa | |
| M5 | Không giới hạn nghiêng riêng khi CP bật | Chưa sửa | SITL 4 m/s, guide 30: nghiêng 15,9° |
| M6 | Mất dữ liệu → Hold sau 5 s cả khi sát đất | Chưa sửa | |
| M7 | Bin setpoint dùng floor, chỗ khác dùng tâm | Chưa sửa | Lệch ≤ 5° |
| M8 | Guide (`CP_GUIDE_ANG`) đổi hướng bay | **Đã xử lý bằng cấu hình** | Airframe 4250: `CP_GUIDE_ANG` 0. Máy thật cần đặt tham số này |
| M9 | `best_cost = 9999` phụ thuộc đơn vị cm | Chưa sửa | |
| — | Manual dừng xa hơn Auto (3,6 m so với 2,5 m ở 2 m/s) | Ghi nhận | Không phải lỗi an toàn |

## 3. Xử lý dữ liệu cảm biến

| # | Vấn đề | Trạng thái | Ghi chú |
|---|---|---|---|
| D1 | `distance_sensor` ≤ `min_distance` bị bỏ, không ghi 0 | Chưa sửa | Chỉ ảnh hưởng cảm biến 1D |
| D3 | `_enterData()` chọn theo tầm thay vì khoảng cách nhỏ nhất | Chưa sửa | Khi có nhiều cảm biến chồng FOV |
| D4 | Nhánh LOCAL_NED/GLOBAL "tia sau thắng", không bù nghiêng | Chưa sửa | Chưa dùng frame này |
| D5 | Không lọc thân UAV (cánh quạt, chân) | Không cần (quyết định 26/11) | Thân nằm trong vùng chết của LiDAR (~0,5 m). **Điều kiện**: driver phải báo tia trong vùng chết là không có giá trị (unknown / bỏ), không ghi 0 — 0 = quá gần = dừng |
| D6 (#11) | Tia chạm đất khi nghiêng thành vật cản giả | Chưa sửa (giữ nguyên theo yêu cầu) | SITL: 0,5–6 % điểm "ma" ≤ 10 m, không gây dừng ở 2,5–10 m với nghiêng ≤ 15°. Thấy ~6 m lúc cất cánh (pha LOW) |
| D7 | `_obstacle_data_present` đúng chỉ với 1 bin | Chưa sửa | Liên quan M3 |
| D8 | Attitude lệch > 100 ms bỏ cả scan | Chưa sửa | Đúng về an toàn |
| D9 (#12) | GZBridge: step ≤ 0, NaN, lệch tâm bin | **Phần lớn đã sửa** | step ≤ 0 bị bỏ; từ 27/11: −inf / < tầm tối thiểu → 0, +inf → trống, NaN → unknown. Còn lệch tâm bin ~3° (chưa kiểm). Chỉ SITL |
| #10 | BODY_FRD "người sau thắng", tràn chỉ số khi increment < 5 | Đã sửa phần min | Đã có min-pooling (`CollisionPrevention.cpp:424`). Giới hạn chỉ số chưa kiểm lại |
| — | Không có tầm CP riêng | Đã sửa | `CP_RANGE` (20/11) |
| — | LiDAR SITL 270°, mù phía sau | Đã sửa | Model `lidar_2d_360` |

## 4. Phần cứng, cấu hình, công cụ

| Vấn đề | Trạng thái | Ghi chú |
|---|---|---|
| Flash 6X 99,88 % | Đã sửa | Target `px4_fmu-v6x_cpstop` (91,8 %) |
| `MPC_THR_HOVER` airframe 0,60, thực tế 0,805 | Chưa sửa | |
| Scope v 4 m/s chỉ có cho SITL | Chưa có | Cần đo trễ, phanh, nhiễu, D5, D6 trên máy thật |
| Vọt độ cao / ga khi phanh với jerk cao | Chưa đo | |
| Script gửi INT32 như float (làm hỏng `COM_RC_IN_MODE`, `NAV_DLL_ACT`) | Đã sửa | Tham số SITL đã khôi phục |
| QGC gửi stick 0 chặn kịch bản Manual | Đã xử lý | Quy trình: tắt QGC |
| Stick Manual bị expo/deadzone, bay lệch hướng | Đã sửa | `run_manual.py` |
| Gazebo 13.7 thiếu thư viện | Đã xử lý | `cmake .` + `ninja px4` |
| Kịch bản chưa có | **Đã có 27/11** (mục 10) | M13–M17, MS, MSR, ML, MU, MC. Còn thiếu: gió giật, vật cản động thật (người, xe) |

## 5. Phân loại theo kiểu lỗi có thể xảy ra

| Kiểu | Hậu quả | Lỗi liên quan (chưa sửa) | Mức |
|---|---|---|---|
| **K1. Không dừng / va chạm** (vật cản thật bị bỏ qua) | Đâm vật cản | M1/D1 (vật cản sát ở Manual / cảm biến 1D), M2 (vật xuất hiện đột ngột khi thả stick), A14 (mode không bảo vệ), D6 chiều ngóc mũi, A12 (đã giảm nhẹ) | Cao |
| **K2. Dừng sai** (vật cản giả hoặc không nằm trên đường bay) | Dừng giữa mission, giảm tốc vô cớ | D5 (tia chạm thân, nay thành critical do A4), D6 chiều chúi mũi | Trung bình (an toàn nhưng gây gián đoạn) |
| **K3. Kẹt trạng thái / đổi mode sai** | Đứng yên trong Mission (Auto không còn đổi mode); Manual: Hold nhầm | M6; Auto: đứng mãi trước vật cản tĩnh là hành vi thiết kế, cần thông báo GCS (đã có) | Trung bình |
| **K4. Trái mục tiêu stop-only** | UAV đổi hướng, vòng qua vật cản | M8: đã đặt `CP_GUIDE_ANG` 0 trong airframe 4250, máy thật cần đặt | Thấp |
| **K5. Số học** (NaN) | Setpoint hỏng, failsafe | D7 (M3/#9 đã sửa) | Thấp |
| **K6. Động học phanh** | Phanh giật, nghiêng quá mức làm LiDAR 2D mù | M5 (Manual) | Thấp |
| **K7. Cấu hình / thông số** | Ước lượng sai, gây hiểu lầm | `MPC_THR_HOVER`, scope chưa có cho máy thật, M7, M9 | Thấp |
| **K8. Chỉ SITL / công cụ** | Kết quả mô phỏng sai | D9, D4 | Thấp |

## 6. Rủi ro mới do thay đổi

- **Hành lang hẹp (`CP_PATH_W` 0,8 m)**: vật cản lệch > 0,8 m khỏi đường bay bị bỏ qua. Đường bay thực lệch khỏi đường setpoint (gió, cắt góc ở waypoint) được bù một phần bằng lần kiểm tra theo vận tốc đo (A12). Khi lên máy thật: đặt `CP_PATH_W` = bán kính UAV (đầu cánh quạt) + sai số bám đường.
- **Bin quá gần là critical (A4)**: nếu LiDAR thật trả về tia chạm chân / cánh quạt (D5) ở nửa phía trước, Auto sẽ không bay được. SITL không có bin nào như vậy. Cần lọc thân UAV (D5) trước khi bay thật.
- **Bin trống không còn giới hạn tốc độ**: trước đây "trống tới tầm tối đa" vẫn tính như vật cản ở tầm tối đa (30 m, gần như không giới hạn). Giờ tốc độ tối đa phải do `MPC_XY_CRUISE` / `MPC_XY_VEL_MAX` đảm bảo theo scope (`docs/cp_scope_profiles.md`).

## 7. Lỗi tìm khi review (26/11/2026, chi tiết `docs/collision_stop_review.md`)

| # | Lỗi | Trạng thái |
|---|---|---|
| R1 | Latch nhả reset yêu cầu Hold → Hold bị từ chối gửi lại mãi | Đã sửa + gtest |
| R2 | `min_distance` chưa có → khoảng cách giữ 655 m (code cũ) | Đã sửa + gtest |
| R3 | Như R2 cho bin "quá gần" (A4) | Đã sửa + gtest |
| R4 | Timestamp cảm biến đi trước FC → bin hết hạn giả (code cũ) | Đã sửa trong `SensorFusion` / `StopLimiter` + gtest; chỗ tương tự trong Manual (`_getVelocityCompensationAcceleration`) chưa sửa |

## 8. Thay đổi 26/11/2026 (bản 2): dừng trong Mission, không đổi mode

Theo yêu cầu: Auto chỉ dừng, ở lại Mission và giữ trạng thái; mất cảm biến, vật cản xuất hiện đột ngột hay mù hướng bay đều xử lý như nhau (ép vận tốc 0, giữ khoảng cách — không tiến thêm, không lùi). Hết nguyên nhân 2 s (`CP_RESUME_T`) thì Mission tự bay tiếp.

| Thay đổi | Lý do |
|---|---|
| Bỏ xin Hold (DO_SET_MODE, ack, gửi lại, Failed) và `CP_STOP_VEL` | Ngưỡng vận tốc 0,2 m/s trùng với lúc UAV giảm tốc tới waypoint đặt gần vật cản → Hold nhầm |
| Trạng thái mới Blocked / UnknownAhead / Stopped (msg `STATE_*` 4, 7, 8 đổi tên) | Dừng khi quãng dừng ≤ 0,2 m, nhả khi > 0,5 m liên tục 2 s |
| `unknown_ahead` trong `StopLimiter` | A13 |
| Tham số `CP_RESUME_T` (2 s) | thời gian đường phải trống trước khi bay tiếp |

Rủi ro mới / còn lại: QGC vẫn hiện "Mission" khi UAV đứng (đã có STATUSTEXT); vật cản tiến lại gần UAV đang đứng thì UAV không lùi; mất cảm biến vĩnh viễn → treo trong Mission tới khi người lái đổi mode hoặc failsafe pin (RTL không có CP).

SITL bản 2 (`Tools/simulation/cp_stop/scenarios/stopmission_v4.out`, 4 m/s trừ khi ghi khác):

| Kịch bản | Kết quả |
|---|---|
| M1 khối | dừng 2,50 m, ở lại Mission, trôi 0,11 m |
| M5 dọc tường | bay hết, không dừng |
| M7 mất LiDAR 3 s | dừng (NO_DATA) từ 3,9 m/s, có dữ liệu 2 s → bay tiếp, dừng trước khối 2,44 m; **nghiêng 17,5° khi tăng tốc lại** (A15 mới) |
| M8 đứng 10 s | đứng yên trong Mission, trôi 0,15 m |
| M9 lệch 0,6 m | dừng 2,45 m |
| M10 lệch 1,1 m (2 m/s) | bay qua |
| M11 dời khối sau 5 s | bay tiếp đúng 2,0 s sau khi đường trống, hết mission |
| M12 waypoint cách khối 2,6 m (2 và 4 m/s) | **không dừng**, mission hoàn thành |

A15 (**đã sửa 26/11**): ở trạng thái Limiting smoother được dùng gia tốc phanh cho cả lúc **tăng tốc** (do sửa A8) → khi bay tiếp, UAV tăng tốc ở góc 15°, cộng phần bù của bộ điều khiển vận tốc (`MPC_XY_VEL_P_ACC` × sai lệch vận tốc ~0,6 m/s) → setpoint 18,2°, nghiêng thật 17,5°. `CP_BRAKE_ANGLE` chỉ giới hạn quỹ đạo tham chiếu, không giới hạn góc nghiêng thật (giới hạn cứng duy nhất là `MPC_TILTMAX_AIR`). Sửa: gia tốc phanh chỉ bật khi v_dọc ≥ v_an_toàn − 0,1 m/s, tắt khi v_dọc < v_an_toàn − 0,3 m/s; sau khi bay tiếp luôn về gia tốc thường. 3 gtest mới. SITL (`scenarios/a15_v4.out`): M7 nghiêng 17,5° → **14,6°**; M1/M8/M9/M11/M3 dừng 2,42–2,62 m như trước, nghiêng ≤ 14,9°.

A16 (**chấp nhận, giữ nguyên logic** — quyết định 27/11/2026): **mép hành lang không chính xác vì bin 5°.** Lệch ngang tính theo **tâm bin**, nhưng điểm gần nhất (min-pooling) có thể nằm ở bất kỳ góc nào trong bin, sai số tới d·sin 2,5° (0,13 m ở 3 m, 0,22 m ở 5 m, 0,33 m ở 7,6 m, 0,44 m ở 10 m), **theo cả hai chiều**. Mép hành lang thực tế là `CP_PATH_W` ± (0,1–0,3) m. M10 (đường bay cách mặt khối 1,0 m, `CP_PATH_W` 0,8) nằm đúng vùng sai số: sau A15 dừng 4/4 lần (lệch ngang tính ra 0,73–0,79 m), kết quả đổi theo vài cm vị trí N. Lý do chấp nhận: sai lệch ~10 cm ở khoảng cách gần không đáng kể; dừng thừa an toàn hơn; bỏ sót chỉ xảy ra khi vật cản còn xa (sai số lớn), và khi tới gần sai số giảm nên vật cản thật trên đường bay vẫn bị bắt trước `CP_DIST`. Không sửa được triệt để nếu không đổi `ObstacleDistance.msg` / driver (góc chi tiết đã mất trước khi PX4 nhận). M10 vì vậy không còn là test "phải đi qua": kết quả dừng hay đi qua đều chấp nhận.


## 9. Thay đổi 27/11/2026

| # | Nội dung | Trạng thái |
|---|---|---|
| A17 | Mất LiDAR chỉ phát hiện sau 500 ms (bin hết hạn) → ở 4 m/s đi mù thêm ~2 m trước khi phanh, tổng 6,45 m từ lúc mất | **Đã sửa**: `kRangeStreamTimeoutUs` 250 ms (Manual + Auto). SITL M7 4 m/s: phát hiện sau 252 ms, tổng 5,45 m. **Điều kiện mới**: LiDAR ≥ ~10 Hz, nếu không sẽ dừng giả |
| A18 | Hành lang kéo dài qua waypoint: waypoint cách tường < `CP_DIST` → dừng trước waypoint, mission không xong | Thiết kế, chấp nhận (thà dừng nhầm còn hơn va chạm) |
| A19 | Vật cản tĩnh / mất cảm biến vĩnh viễn → đứng mãi trong Mission; PX4 không có timeout cho mission kẹt | Thiết kế, chấp nhận: người lái đổi mode hoặc failsafe (pin, datalink, RC, `COM_FLT_TIME_MAX`). RTL / Hold không có CP Auto |
| A16 | Mép hành lang ± 0,1–0,3 m do bin 5° | Chấp nhận (mục 8) |

Kiểm chứng: CP gtest 5/5 nhóm, `make tests` 150/150, SITL 25 kịch bản (`scenarios/full_1127.out`) + 5 kịch bản sau khi đổi timeout (`scenarios/tout250.out`) đều đúng kỳ vọng. Commit `744ddd5411`.

## 10. Kiểm chứng các trường hợp còn thiếu + sửa M1 (27/11/2026)

Thay đổi code:

- **M1** (`CollisionPrevention::_getVelocityCompensationAcceleration`): tia có trả về nhưng ≤ tầm tối thiểu của cảm biến (mã 0 hoặc ≤ `min_distance`) được phanh như vật cản ở 0 m. Bin **không có trả về** (unknown, ví dụ vật nằm trong vùng chết nên cảm biến không thấy) vẫn bỏ qua, đúng quyết định D5. Cùng quy tắc với Auto (A4). 2 gtest mới (`manualBrakesOnReturnInsideSensorMinimum` fail trên code cũ, `manualIgnoresUnknownBinForBraking`).
- **GZBridge (chỉ SITL, D9)**: mã hóa tia theo mục 5 của CLAUDE.md: −inf hoặc < tầm tối thiểu → 0, +inf → trống, NaN → unknown (trước đây mọi tia không hữu hạn đều thành trống). Thêm `SIM_GZ_LIDAR_F` = 2 (các sector ±30° phía trước thành unknown) và `SIM_GZ_LIDAR_MIN` (giả lập cảm biến có tầm tối thiểu lớn hơn, tia gần hơn → 0).
- Kịch bản: `run_scenario.py` M13–M17, `run_manual.py` MS / MSR / ML / MU / MC, gió ngang bằng `ApplyLinkWrench` (lực đặt lên `base_link`).

Kết quả SITL (`scenarios/verify_a.out` … `verify_e.out`; khoảng cách tính từ tâm UAV tới mặt khối):

| Kịch bản | Kết quả | Đánh giá |
|---|---|---|
| M13 vùng mù ±30° phía trước 3 s (4 và 2 m/s) | dừng "blind ahead" ngay, có dữ liệu lại 2 s → bay tiếp, dừng trước khối 2,44–2,47 m | Đúng (A13 kiểm chứng) |
| M14 khối tiến lại UAV đang đứng tới 1,25 m, tầm tối thiểu 1,5 m (bin = 0 suốt 8 s) | Blocked + critical, UAV xê dịch 0,09 m (ground truth), không lao về phía khối, không lùi | Đúng |
| M15 vật cản hiện ra đột ngột, 4 m/s, cách 8,1 m | dừng cách 2,66 m, nghiêng 14,4° | Đúng |
| M15, 2 m/s, cách 5,5 m | dừng cách 2,5 m | Đúng |
| M15, 4 m/s, cách **5,4 m** | phanh ngay (Braking rồi critical), đi thêm 4,6 m, dừng cách **0,86 m**; sau đó **vị trí thật trôi ~0,2 m/s về phía khối trong khi EKF báo đứng yên → cánh quạt chạm khối** sau ~1,5 s | **A20 mới**, xem dưới |
| M16 gió ngang 2 N (roll ~5°) bay vào khối 4 m/s | lệch ngang tối đa 0,72 m lúc gió bắt đầu, dừng 2,45 m | Đúng (A12) |
| M17 gió đẩy về phía `side_wall`, bay dọc tường 4 m/s | không dừng, cách tường gần nhất 1,56 m | Đúng |
| MP / MR 4 m/s (sau sửa M1) | gần nhất 2,02 m / dừng 2,63 m; thả stick ở 5,8 m → dừng 3,73 m | Như trước |
| MS vật cản hiện ra 5 m, giữ stick, 3,7 m/s | gần nhất 1,34 m rồi bị đẩy lùi 2 m, **nghiêng 23,9°** | Không chạm; nghiêng lớn (M5) |
| MSR vật cản hiện ra + thả stick (M2): 3,7 m/s cách 5 m / 8 m; 2 m/s cách 5 m | đi thêm 3,47 / 3,61 / 1,63 m, dừng cách 1,56 / 4,41 / 3,39 m | Không chạm; quãng dừng chỉ do drag (~3,6 m từ 3,7 m/s) |
| ML mất LiDAR khi đang giữ stick, 3,7 m/s | **trượt 8,2 m** mới dừng (cách khối 2,27 m, may), Hold sau 5,5 s | **M10 mới** |
| MU vùng mù phía trước khi giữ stick, 3,6 m/s | **trượt 8,2 m** | **M10 mới** |
| MC tầm tối thiểu 3 m (> `CP_DIST`), đẩy stick 2 / 4 m/s | dừng cách 4,40 / 4,11 m; ở 4 m/s có 14 scan bin phía trước = 0, gần nhất 3,11 m | Đúng (M1) |
| Hồi quy M1 / M5 / M7 / M12 4 m/s, M8 2 m/s | dừng 2,38–2,43 m; M5, M12 bay hết; M7 dừng mất dữ liệu rồi bay tiếp | Như trước |

Lỗi mới:

| # | Vấn đề | Trạng thái | Ghi chú |
|---|---|---|---|
| M10 | Manual: mất dữ liệu hoặc hướng stick là unknown → CP đặt gia tốc 0, nhưng stick vẫn đẩy nên drag của Position mode rất yếu → **trượt ~8 m từ 3,7 m/s** (thả stick chỉ 3,6 m) | Chưa sửa | Hướng sửa: thay gia tốc 0 bằng phanh chủ động −`MPC_XY_VEL_P_ACC`·v (giới hạn `MPC_ACC_HOR`) trong `CollisionPrevention`, không đụng `StickAccelerationXY`. Nguy hiểm thật: LiDAR mất ở < 9 m trước vật cản khi bay 4 m/s là đâm |
| A20 | Đứng sát vật cản (< `CP_DIST`) chỉ giữ vị trí theo EKF: sai lệch EKF sau phanh gấp (~0,2 m) làm UAV trôi tới chạm vật cản dù LiDAR thấy khoảng cách giảm | Chưa sửa (thiết kế "không lùi") | Chỉ xảy ra khi vật cản hiện ra trong quãng dừng (ngoài scope: cần ≥ ~7 m ở 4 m/s). Hướng xử lý: khi critical và khoảng cách đo giảm, cho phép đẩy lùi nhẹ; hoặc phanh khẩn cấp với gia tốc lớn hơn `CP_BRAKE_ANGLE` (đo được tới 5 m/s²) |
| M2 | Thả stick khi vật cản hiện ra đột ngột | Chưa sửa, rủi ro thấp | Quãng dừng ~3,6 m từ 3,7 m/s giống như không có CP; không chạm khi vật cản cách ≥ 5 m |

Kiểm chứng: CP gtest 5/5 nhóm (35 test CollisionPrevention), `make tests` 150/150, `px4_sitl_default` và `px4_fmu-v6x_cpstop` build OK (flash 92,01 %), astyle sạch.
