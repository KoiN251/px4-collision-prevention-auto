# Review thư viện `collision_stop` (26/11/2026)

Phạm vi: code mới / sửa trong `src/lib/collision_stop`, `src/lib/collision_prevention`, hook `FlightTaskAuto`, airframe 4250, kịch bản SITL. Cấu trúc: `docs/collision_stop_module.md`. Trạng thái lỗi D/M/A: `docs/cp_issue_status.md`.

## 1. Quy ước code PX4

Chuẩn: `docs/en/contribute/code.md` (Google C++ style + tab, 120 ký tự, `lowerCamelCase()` cho hàm, `_snake_case` cho thành viên private, `kConstant`, không số ma, ghi đơn vị).

| Mục | Trước review | Sau review |
|---|---|---|
| Hằng số | `BIN_COUNT`, `DISTANCE_UNKNOWN`, `FRAME_BODY_FRD`, `ACK_ACCEPTED`... | `kBinCount`, `kDistanceUnknown`, `kFrameBodyFrd`, `kAckAccepted`... |
| Namespace | `SensorFusion::`, `StopLimiter::` | `sensor_fusion::`, `stop_limiter::` |
| Hàm private | `math_radians()` (sai kiểu) | `degToRad()` |
| Số ma | `0.1f`, `0.5f`, `45.f`, `-1.f` trong adapter / limiter | `kMinTravelDirection`, `kMinDriftCheckSpeed`, `kMaxCpTiltDeg`, `kTooCloseStoppingDistance` |
| Code thừa | `ObstacleMap::binAngleBody()` không dùng | đã xóa |
| astyle | 5 file lệch format (phần lớn kế thừa từ nhánh `cp-lidar-optimization`) | `Tools/astyle/check_code_style.sh` sạch cho mọi file mới / sửa |
| Dòng > 120 ký tự | 1 dòng trong code mới | 0 (các dòng dài còn lại thuộc code upstream không sửa) |

Giữ nguyên có chủ ý: namespace `ObstacleMath` và `CollisionPrevention::BIN_COUNT/BIN_SIZE` (API upstream; đổi sẽ tăng xung đột khi rebase lên v1.18).

## 2. Lỗi tìm được khi review

| # | Lỗi | Hậu quả | Nguồn | Đã sửa | Test hồi quy |
|---|---|---|---|---|---|
| R1 | Latch nhả sau 1 s (sửa A1) cũng reset yêu cầu Hold | UAV đứng trước vật cản, Hold bị từ chối liên tục → gửi lại **mãi mãi**, không bao giờ vào nhánh "thất bại → giữ đứng yên" | Do lần sửa A1 trước đó | Chỉ làm mới yêu cầu Hold khi đường **trống** | `rejectedHoldInFrontOfObstacleFailsInsteadOfRetryingForever`, `clearPathAfterLatchStartsNewHoldCycle` |
| R2 | `min_distance` chưa có (UINT16_MAX) → khoảng cách giữ = 655 m | Mọi vật cản thành critical trong chu kỳ đầu nếu bản đồ có bin trước khi có header | Code cũ (`calculateSafeVelocity` gốc) | Bỏ qua tầm tối thiểu khi chưa biết | `uninitialisedMinimumIsNotTooClose` |
| R3 | Bin "quá gần" khi `min_distance` chưa có → mọi bin là critical | Như R2, phát sinh khi thêm A4 | Do sửa A4 | Cùng chỗ sửa R2 | cùng test |
| R4 | Timestamp cảm biến lệch lên trước đồng hồ FC → `now - ts` tràn số không dấu → bin bị coi là hết hạn ngay | Mất dữ liệu giả, dừng / xin Hold | Code cũ (`_updateObstacleData` gốc) | So sánh trước khi trừ | `refreshFutureTimestampNotStale`, `futureTimestampAddsNoDelay` |

Đã kiểm tra, không phải lỗi: thứ tự đọc ack với `updateHoldRequest` (ack chỉ nhận khi đang Pending); `math::min(NAN, v)` khi cruise của mission chưa đặt (trả về `v`, như code cũ); bảo vệ `increment ≤ 0` trước khi gọi scan khung GLOBAL.

## 3. Test

| Bộ test | Số case | Nội dung chính |
|---|---|---|
| `functional-CollisionPrevention` | 33 | API cũ + Manual (không đổi số, 1 case viết lại cho hành lang A3) |
| `unit-SensorFusion` (**mới**) | 14 | header, scan phẳng, min-pooling khi tia chồng 2 bin, giữ mã 0 / trống / không biết, độ phân giải không hỗ trợ, attitude lệch thời gian, bù nghiêng, hết hạn 500 ms, timestamp tương lai, `CP_RANGE`, hướng theo yaw, cảm biến 1 tia (D1), ưu tiên giữa cảm biến |
| `unit-StopLimiter` | 26 (+10) | hành lang (tường song song 1,5 m, 45° ở 1 m, 50° ở 3 m, khối lệch 8 m, mép hành lang), quá gần trước / sau, bin trống / không biết, đầu vào sai (NaN, jerk 0), tuổi dữ liệu, bay ngang độc lập heading, chọn vật cản chặt nhất, đang lùi xa |
| `unit-BrakeStateMachine` | 20 (+9) | latch, nhấp nháy < 1 s, mất dữ liệu < 1 s, cảnh báo giới hạn tần suất, Hold chấp nhận / từ chối / thất bại, ack lạc, inactive, R1 |
| `unit-ObstacleMath` | 7 | hình học (không đổi) |
| **Tổng CP** | **100** | pass |
| Toàn bộ `make tests` | 151 | 150 pass, 1 `antlr4_tests_NOT_BUILT` (placeholder môi trường, không liên quan) |

Kịch bản SITL mới (`scenarios/run_scenario.py`): **M9** đi song song khối, lệch 0,6 m so với mặt khối (phải dừng); **M10** lệch 1,1 m (phải đi qua). Hai kịch bản kiểm mép `CP_PATH_W` 0,8 m.

## 4. Kết quả SITL sau review (`scenarios/review_v4.out`)

| Kịch bản | Tốc độ | Kết quả | Khoảng cách |
|---|---|---|---|
| M1 khối | 4 m/s | dừng, Hold | 2,55 m |
| M5 dọc tường 1,5 m | 4 m/s | **bay hết đường**, không phanh | 1,57 m (bên hông) |
| M8 vào lại Mission | 4 m/s | phanh và Hold 2 lần | 2,60 m |
| M9 lệch 0,6 m | 2 m/s | dừng, Hold | 2,45 m (tới góc khối) |
| M9 lệch 0,6 m | 4 m/s | dừng, Hold | 2,62 m |
| M10 lệch 1,1 m | 2 m/s | **đi qua**, hết mission | 1,01 m (bên hông) |

Nghiêng ≤ 15°, không CRITICAL. Build `px4_sitl_default` và `px4_fmu-v6x_cpstop` (flash 92,02 %) sạch.

## 5. Đánh giá

**Đạt:**
- Logic Auto tách khỏi upstream: `FlightTaskAuto` chỉ còn hook ~25 dòng; lõi thuần C++ test được không cần SITL (100 case chạy < 0,1 s).
- Bước tách được kiểm chứng giữ nguyên hành vi trước khi sửa lỗi (SITL khớp mốc ±0,1 m).
- Lỗi dừng sai lớn nhất (A3) đã hết, có cả unit test và SITL (M5, M9, M10).
- Nhánh Hold bị từ chối (A5) giờ có test bao phủ đầy đủ, kể cả trường hợp R1.

**Hạn chế / rủi ro còn lại:**
1. **Hành lang dựa vào `CP_PATH_W`**: đặt nhỏ hơn bán kính thật của UAV + sai số bám đường thì có thể bỏ sót vật cản ở mép (M10 đi qua cách mặt khối 1,01 m tâm-mặt, tức ~0,6 m từ đầu cánh quạt x500). Máy thật cần đo lại.
2. **Bin quá gần = critical (A4)** chưa có lọc thân UAV (D5): LiDAR thật trúng chân / cánh quạt ở nửa trước sẽ chặn Auto.
3. **Vùng không biết (A13)** vẫn bị bỏ qua: cảm biến FOV hẹp (không phải 360°) bay vào vùng mù không bị giới hạn tốc độ.
4. **Manual** vẫn là CP upstream (M1, M2, M4–M7, M9 chưa sửa); chỉ đổi phần dữ liệu dùng chung và NaN.
5. **Nhánh Hold thất bại** đã có gtest nhưng chưa tái hiện trong SITL (cần cách làm commander từ chối Hold).
6. Lỗi R4 cho thấy code cũ còn giả định đồng hồ cảm biến ≤ đồng hồ FC ở các chỗ khác của Manual (`_getVelocityCompensationAcceleration` dùng `now - data_timestamps`); chưa sửa vì là code Manual upstream.

**Mức độ sẵn sàng:** đủ cho tiếp tục mô phỏng và review mã. **Chưa** sẵn sàng bay thật cho tới khi có D5 (lọc thân UAV), đo `CP_PATH_W` / trễ / nhiễu trên máy thật và đặt `CP_GUIDE_ANG = 0`.
