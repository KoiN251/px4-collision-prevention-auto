# CLAUDE.md — PX4 Collision Prevention (chỉ dừng khi gặp vật cản)

Ngôn ngữ làm việc: tiếng Việt (tên hàm, biến, comment code giữ tiếng Anh).

## 1. Mục tiêu

- UAV **chỉ dừng** khi gặp vật cản, ở **cả Manual và Auto**. Không né, không đổi hướng.
- **Không dùng VFH.** Code VFH đã bị xóa khỏi nhánh `feature/cp-stop-only` (commit 7c02383). Bản gốc còn trên `feature/cp-lidar-optimization` nếu cần tra lại.
- Nền: PX4 v1.17.0. Repo: `KoiN251/px4-collision-prevention-auto` (remote `koin` trong máy).
- Tài liệu thiết kế chính: `docs/collision_prevention_safety_layer_report.md`.

## 2. Nhánh

| Nhánh | Ghi chú |
|---|---|
| `feature/cp-stop-only` | **Nhánh làm việc hiện tại.** = `cp-lidar-optimization` bỏ toàn bộ VFH (thư viện, script, tài liệu, tham số `CP_AUTO_MODE` / `CP_VFH_MAX_VEL` / `CP_VFH_STOP_DIST`, `getObstacleMapBodyFrame()`). Không đổi hành vi dừng. |
| `feature/cp-lidar-optimization` | Có xử lý cảm biến tốt hơn (min-pooling, kiểm tra increment, bù nghiêng) nhưng còn lẫn code VFH. Giữ nguyên làm bản lưu. |
| `feature/collision-prevention-auto` | Nhánh sạch cũ (7404d59), chưa có phần xử lý LiDAR tối ưu. |

Quy tắc: không sửa code upstream ngoài các điểm "móc" (hook) tối thiểu. Mọi logic mới đặt trong thư mục riêng.

## 3. Hiện trạng code (so với PX4 v1.17.0)

> Mục này được phân tích trên nhánh sạch 7404d59. Nhánh `cp-stop-only` có thêm phần xử lý LiDAR từ `cp-lidar-optimization` (`ObstacleMath`, thay đổi trong `CollisionPrevention.cpp`, test bổ sung), nên số dòng và chi tiết có thể khác. Kiểm tra lại trước khi dựa vào.

Không sửa: `StickAccelerationXY.cpp`, commander, navigator, `motion_planning`, `ObstacleDistance.msg`.

### Đã thêm cho việc dừng

- `src/lib/collision_prevention/CollisionPrevention.{hpp,cpp}`
  - `update()` tách khỏi `modifySetpoint()` để Auto dùng được khi không có stick.
  - `calculateSafeVelocity()` + `SafeVelocityResult` (`valid`, `braking_required`, `critical`, `safe_velocity`...). Lõi của việc dừng ở Auto.
  - `obstacleDataPresent()`, `getClosestDistance()`, `getDistanceInDirection()`.
- `src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.{hpp,cpp}`
  - `_updateCollisionPreventionConstraints()` (khoảng dòng 859–988 trên 7404d59): hạ cruise/max vel của `PositionSmoothing`, nâng gia tốc phanh, ép vận tốc 0 khi `critical` hoặc mất dữ liệu, chuyển Hold sau 1 s mất dữ liệu, chuyển POSCTL khi dừng hẳn.
  - Cờ: `_collision_braking_active`, `_collision_posctl_requested`, `_collision_hold_requested` + 3 mốc thời gian.
  - Gọi hàm này ở khoảng dòng 182, trước `PositionSmoothing`.
- Tham số (`collisionprevention_params.c`): `CP_AUTO_EN` (0), `CP_MAX_ANGLE` (10°), `CP_BRAKE_ANGLE` (30°), `CP_STOP_VEL` (0,2 m/s).
- `GZBridge`: thêm `SIM_GZ_LIDAR_F` (ngừng publish `obstacle_distance` để mô phỏng mất LiDAR).
- Test: các test cho `calculateSafeVelocity` trong `CollisionPreventionTest.cpp`.

### Luồng Auto

```
safe_velocity = computeMaxSpeedFromDistance(jerk, brake_accel_xy, stopping_distance) / travel_projection
  stopping_distance = khoảng đo − max(min_distance, CP_DIST) − vận tốc đo × (CP_DELAY + tuổi dữ liệu)
→ setCruiseSpeed / setMaxVelocityXY (trần vận tốc)
→ setMaxAccelerationXY: normal_accel (CP_MAX_ANGLE) hoặc brake_accel (CP_BRAKE_ANGLE) khi braking_required / critical
→ critical hoặc mất dữ liệu: force_zero_velocity_setpoint
→ |v_xy| ≤ CP_STOP_VEL và đang phanh: gửi DO_SET_MODE sang POSCTL
```

Manual vẫn là CP gốc của upstream (chỉnh gia tốc setpoint từ stick).

## 4. Lỗi và rủi ro đã biết (chưa sửa)

1. **Latch `_collision_braking_active` không xả** khi `safe_velocity.valid`. Chỉ xả trong nhánh `!valid` (sau 1 s) hoặc `activate()`. Hậu quả: gửi POSCTL nhầm khi xe chậm lại mà không có vật cản chặn.
2. Nhánh **mất dữ liệu không reset latch**. Mission/Hold/RTL dùng chung `FlightTaskIndex::Auto` nên `activate()` không chạy khi chuyển qua nhau.
3. `_collision_posctl_requested = true` ngay cả khi lệnh POSCTL bị từ chối.
4. **Bin gần vuông góc** bị coi là nguy hiểm (chỉ bỏ khi `travel_projection ≤ ε`; chia cho cos nhỏ ra vận tốc rất thấp, bin sát bên hông làm `critical`). Dự kiến: chỉ xét nón ±45° quanh hướng bay, cộng hành lang ngang `CP_PATH_W` (~0,5–1,0 m).
5. Bin **≤ `min_distance` bị bỏ qua** (`continue`), đáng lẽ phải coi là `critical`.
6. Hướng bay lấy từ setpoint/waypoint, không phải hướng trôi thực tế.
7. Auto **không kiểm tra vùng UNKNOWN** theo hướng bay.
8. **Gia tốc nhảy bậc** 1,73 → 5,66 m/s²: `safe_velocity` luôn tính theo `brake_accel_xy`, nhưng smoother chỉ được dùng gia tốc đó sau khi `braking_required` bật.
9. `vel_comp_accel = INFINITY` (CollisionPrevention.cpp ~dòng 279) nhân 0 ra NaN.
10. Nhánh BODY_FRD trên nhánh sạch: vòng `j < 360/increment` không chặn 72 (đọc tràn nếu increment < 5), ghi kiểu "người sau thắng" thay vì lấy min. (Có thể đã được xử lý trong phần LiDAR tối ưu — cần kiểm tra.)
11. **Tia nghiêng chạm sàn/trần** (phần bù nghiêng từ `cp-lidar-optimization`): phép chiếu ngang biến thành vật cản giả. Cần kiểm tra trong SITL (tăng tốc rồi phanh trên nền phẳng).
12. GZBridge: chưa bảo vệ `step ≤ 0`, NaN chưa xử lý, sai lệch tâm bin ~3° với scan 360° (chưa kiểm chứng).

## 5. Quy ước dữ liệu `obstacle_distance`

- `0` = vật cản quá gần; `max_distance + 1` = trống; `UINT16_MAX` = không biết. Đơn vị cm.
- Dùng `BODY_FRD`, `angle_offset = 0`, `increment = 5`, 72 bin.
- Không đưa **không-biết** vào bản đồ dưới dạng "trống". Bin chỉ thành unknown khi hết hạn 500 ms (`RANGE_STREAM_TIMEOUT_US`).
- Không publish cùng một LiDAR qua cả `distance_sensor` và `obstacle_distance`.
- Mã hóa mong muốn ở lớp xử lý cảm biến: tia +inf hoặc ≥ max → trống; −inf hoặc < min → 0; NaN → unknown; còn lại → số đo.

## 6. Kiến trúc đề xuất (đang chuẩn bị làm)

Mục tiêu: giảm xung đột khi nâng phiên bản PX4 bằng cách đặt logic trong thư viện riêng, thuần C++, test được bằng gtest.

```
src/lib/collision_stop/
├── ObstacleMap.hpp              struct thuần: 72 bin, trạng thái, timestamp
├── SensorFusion.{hpp,cpp}       lidar / distance_sensor → ObstacleMap
├── StopLimiter.{hpp,cpp}        map + hướng bay + vận tốc → SafeVelocityResult (nón ±45° + hành lang)
├── BrakeStateMachine.{hpp,cpp}  latch, mất dữ liệu, Hold/POSCTL (thời gian truyền vào)
├── CollisionStopAuto.{hpp,cpp}  adapter cho FlightTaskAuto
├── CollisionStopManual.{hpp,cpp} adapter cho stick (giai đoạn sau)
└── test/
```

- Lớp 1–2 không include uORB, không gọi `hrt_absolute_time()`.
- Hook vào upstream: tối đa vài dòng mỗi nơi (`FlightTaskAuto`, CMake, có thể `src/lib/CMakeLists.txt`). Lưu hook dưới dạng patch series.
- **Không** làm module daemon riêng (thêm độ trễ, phải thêm msg, thêm kiểu lỗi "module không chạy").
- Lưu ý: upstream `main` (v1.18) đã đổi `CollisionPrevention` (tham số chuyển sang `collisionprevention_params.yaml`, có `ObstacleMath`) — sẽ xung đột khi rebase.

### Thứ tự làm

1. Dựng `ObstacleMap` + `StopLimiter`, chuyển nguyên `calculateSafeVelocity()` hiện có và các test cũ (hành vi không đổi).
2. Tách `BrakeStateMachine` và sửa latch (lỗi 1–3).
3. Thay ~120 dòng trong `FlightTaskAuto` bằng lời gọi `CollisionStopAuto`.
4. Thêm nón ±45° + hành lang vào `StopLimiter` (lỗi 4) và coi bin ≤ `min_distance` là `critical` (lỗi 5), thêm 5 test (tường 1,5 m bên phải không critical; vật cản phía trước 1,5 m critical; 46° ở 1,0 m critical; 50° ở 3,0 m bỏ qua; bay ngang độc lập heading).
5. Tách `SensorFusion` từ phần xử lý LiDAR hiện có.
6. Sau cùng mới xét đưa Manual về lib chung (hành vi sẽ khác upstream, cần chỉnh lại).

## 7. Cách làm việc

- Mọi thay đổi theo từng bước nhỏ, mỗi bước có test. Chạy test trước khi báo xong.
- Build / test: dùng lệnh PX4 chuẩn của repo (ví dụ `make px4_sitl_default`, gtest của lib). Ghi lại lệnh nào đã chạy được vào mục dưới.
- SITL: `make px4_sitl gz_x500` (cần Gazebo). Kịch bản kiểm tra cần có: bay thẳng vào tường (Auto), mất LiDAR (`SIM_GZ_LIDAR_F=1`), tăng tốc rồi phanh trên nền phẳng, bay ngang cạnh tường.
- Không tự commit hay push khi chưa được yêu cầu.
- Commit theo dạng `type(scope): mô tả`, tác giả `KoiN251 <KoiN251@users.noreply.github.com>`. Push cần người dùng đăng nhập GitHub (máy chưa có `gh` / SSH key).
- Kiểm tra trước khi tin: các số dòng trong file này lấy từ nhánh sạch 7404d59 tại thời điểm phân tích, có thể lệch sau khi sửa.

### Trạng thái kiểm chứng

- Chưa build, chưa chạy test, chưa chạy SITL (mọi phân tích đến giờ là đọc code và so diff với v1.17.0).
- `feature/cp-stop-only` (7c02383): chỉ xóa code VFH, chưa build lại.
