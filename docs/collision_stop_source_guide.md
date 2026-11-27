# Giải thích source CP Auto (stop-only, bản 2): đọc code theo một chu kỳ điều khiển

Cập nhật 27/11/2026, nhánh `feature/cp-stop-only` (chưa commit từ `bc7f1a12b1`).

File này giải thích **source chạy thế nào**: mỗi chu kỳ đi qua hàm nào, mỗi dòng quan trọng quyết định gì, và có ví dụ số. Muốn xem cấu trúc thư mục, tham số và danh sách test thì đọc [`collision_stop_module.md`](collision_stop_module.md). Trạng thái lỗi xem ở [`cp_issue_status.md`](cp_issue_status.md).

Số dòng ghi trong file này đúng với source ngày 27/11/2026. Sau khi sửa code, kiểm tra lại số dòng trước khi dùng.

---

## 1. Bức tranh chung

Logic CP Auto chạy **bên trong `FlightTaskAuto`**, mỗi chu kỳ của `flight_mode_manager` (khoảng 50 Hz). Nó không chạy như một module riêng. Nó cũng không đổi mode. Việc duy nhất nó làm là **chỉnh giới hạn của `PositionSmoothing`** trước khi smoother sinh quỹ đạo.

```
FlightTaskAuto::update()                                   (upstream, hook 1 dòng)
 └─ _updateCollisionStop(force_zero_velocity)              gom input từ task
     └─ CollisionStopAuto::update(in, smoothing, force_zero)   px4/  (adapter, có uORB)
         ├─ CollisionPrevention::update()                  nhập dữ liệu cảm biến
         │    ├─ _updateObstacleMap()
         │    │    ├─ distance_sensor  → sensor_fusion::addRangeReading()
         │    │    └─ obstacle_distance → sensor_fusion::addObstacleScan()   (bù nghiêng)
         │    └─ _updateObstacleData() → sensor_fusion::refresh()   (hết hạn, CP_RANGE, data_present)
         ├─ stop_limiter::calculateSafeVelocity(map, ...)  ×1 hoặc ×2 (hướng bay + hướng trôi)
         ├─ BrakeStateMachine::step(...)                   quyết định: dừng / bay tiếp / giới hạn
         └─ ghi vào smoother: setMaxAccelerationXY, setCruiseSpeed, setMaxVelocityXY
             và OR vào force_zero_velocity
 └─ _position_smoothing.generateSetpoints(..., force_zero_velocity, ...)   (upstream)
```

Có hai tầng tách bạch:

| Tầng | Thư mục | Có uORB / `hrt_absolute_time()`? | Test |
|---|---|---|---|
| core | `src/lib/collision_stop/core/` | Không. Thời gian và dữ liệu đều truyền vào | gtest thuần (`test/`) |
| px4 | `src/lib/collision_stop/px4/`, `src/lib/collision_prevention/` | Có | SITL |

Vì vậy mọi quyết định (dừng hay không, tốc độ bao nhiêu) đều nằm trong core và test được mà không cần SITL. Tầng px4 chỉ thu thập input và ghi output.

---

## 2. Hook trong upstream (`FlightTaskAuto`)

[FlightTaskAuto.cpp:174-175](../src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp#L174)

```cpp
bool force_zero_velocity_setpoint = should_wait_for_yaw_align || _is_emergency_braking_active;
_updateTrajConstraints();                          // upstream đặt giới hạn mặc định
_updateCollisionStop(force_zero_velocity_setpoint); // CP siết lại các giới hạn đó
_position_smoothing.generateSetpoints(...);
```

Thứ tự này quan trọng. `_updateTrajConstraints()` đặt cruise / vận tốc / gia tốc mặc định **mỗi chu kỳ**, sau đó CP chỉ **hạ** chúng xuống. CP không cần tự trả giá trị cũ, vì chu kỳ sau upstream đặt lại từ đầu.

[FlightTaskAuto.cpp:851-869](../src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp#L851): `_updateCollisionStop()` chỉ copy dữ liệu của task vào `CollisionStopAuto::Input`:

| Trường | Lấy từ | Dùng để |
|---|---|---|
| `nav_state` | `vehicle_status` | chỉ chạy trong `AUTO_MISSION`; reset khi đổi mode |
| `applicable_waypoint_type` | `_type` ∈ {position, velocity, loiter} | bỏ qua takeoff và land |
| `position`, `velocity` | ước lượng hiện tại | vận tốc đo dùng cho quãng trễ và hướng trôi |
| `position_setpoint` | `_target` (với waypoint position) | tính hướng bay khi không có velocity setpoint |
| `velocity_setpoint` | NaN với waypoint position; khác NaN với waypoint velocity | hướng bay ưu tiên |
| `mc_cruise_speed`, `xy_vel_max`, `acc_hor`, `jerk` | tham số MPC | trần và mô hình phanh |
| `emergency_braking` | `_is_emergency_braking_active` | không đè lên gia tốc phanh khẩn cấp 1 g của PX4 (A9) |

Chỗ hook thứ hai là `activate()` ([FlightTaskAuto.cpp:80](../src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp#L80)): `_collision_stop.reset()`.

---

## 3. Bước 1: nhập dữ liệu cảm biến → `ObstacleMap`

### 3.1 `ObstacleMap` lưu gì

[ObstacleMap.hpp](../src/lib/collision_stop/core/ObstacleMap.hpp): 72 bin × 5°, trong **body frame** (bin 0 = mũi máy bay, chiều kim đồng hồ nhìn từ trên xuống). Mỗi bin có:

| Mảng | Ý nghĩa |
|---|---|
| `distances[i]` (cm) | `0` = gần hơn mức tối thiểu của cảm biến; `≥ data_maxranges[i]` = trống; `UINT16_MAX` = không biết |
| `data_timestamps[i]` | lần cuối bin được ghi (theo thời gian cảm biến) |
| `data_maxranges[i]` | tầm xa của cảm biến đã ghi bin; dùng để nhận ra "trống" |
| `data_fov[i]` | bin có nằm trong FOV của một cảm biến nào đó |

Giá trị khởi tạo của mọi bin là `UINT16_MAX` (không biết). Map rỗng **không** được coi là trống.

`binDirection(i, yaw)` đổi bin sang vector đơn vị NED theo **tâm bin**. Mọi phép tính góc ở bước sau đều dùng tâm bin. Đây là nguồn gốc của A16: sai số tới ±2,5°.

### 3.2 `CollisionPrevention::update()`

[CollisionPrevention.cpp:92-108](../src/lib/collision_prevention/CollisionPrevention.cpp#L92)

1. Nếu có `vehicle_attitude` mới thì lưu quaternion, timestamp và yaw.
2. `_updateObstacleMap()` đưa dữ liệu mới vào map.
3. `_updateObstacleData()` cho bin hết hạn, áp `CP_RANGE`, tính `data_present`.

**Nhập `obstacle_distance` (LiDAR)** ([dòng 160-185](../src/lib/collision_prevention/CollisionPrevention.cpp#L160)):

- Chỉ nhận bản tin còn tươi (< 250 ms, `kRangeStreamTimeoutUs`) và có `increment > 0`.
- **Sửa #13:** lần gọi đầu tiên sau khi tạo object (mỗi lần đổi mode) dùng luôn bản tin cuối mà `SubscriptionData` đã copy trong constructor. Nếu không, map sẽ rỗng tới bản tin kế tiếp, CP tưởng mất dữ liệu và ép dừng 1–2 chu kỳ.
- Attitude chỉ dùng để bù nghiêng nếu lệch thời gian với bản tin ≤ 100 ms. Nếu lệch hơn, truyền quaternion 0 vào: phép chiếu báo không hợp lệ và số đo trong tầm bị bỏ (xem 3.3).
- `mergeHeader()` gộp timestamp (lấy max), `min_distance` (lấy min) và `max_distance` (lấy max) của mọi cảm biến.

### 3.3 `sensor_fusion::addBodyFrameScan()`: LiDAR vào bin

[SensorFusion.cpp:158-261](../src/lib/collision_stop/core/SensorFusion.cpp#L158)

Với từng tia `j` của bản tin:

1. **Bỏ tia unknown** (`UINT16_MAX`). Bin ứng với tia đó không được cập nhật, nên sau 250 ms bin tự thành unknown.
2. **Bù nghiêng.** [`ObstacleMath::project_ray_on_horizontal_plane()`](../src/lib/collision_stop/core/ObstacleMath.cpp#L57) quay tia (nằm ngang trong body) bằng attitude đầy đủ sang NED.
   - `horizontal_scale` = độ dài thành phần ngang của tia, tức cos góc nghiêng theo hướng tia.
   - Góc ngang mới = góc của thành phần ngang, trừ yaw.
   - Hàm này chạy cho cả tâm và hai mép của tia.
3. **Tia chiếu không hợp lệ** (attitude hỏng, hoặc quá cũ):
   - Tia có số đo trong tầm bị bỏ, vì không biết khoảng cách ngang.
   - Tia `0` (quá gần) và tia "trống" vẫn giữ.
4. **Khoảng cách ngang** = số đo × min(scale của tâm, mép dưới, mép trên). Lấy min để nghiêng về phía gần hơn (an toàn).
5. **Ghi vào mọi bin của map mà tia chồng lên** (`intervalsOverlap`, có xử lý vòng qua 0/360°). Trong cùng một bản tin, nhiều tia có thể rơi vào một bin; bin lấy **giá trị nhỏ nhất** (min-pooling). Ngoại lệ: một tia "trống" không đè lên một tia có số đo.
6. Cuối cùng, mỗi bin qua `enterData()` để quyết định có ghi đè giá trị cũ (của cảm biến khác) không.

**`enterData()`** ([dòng 60-85](../src/lib/collision_stop/core/SensorFusion.cpp#L60)), dùng khi có nhiều cảm biến:

| Số đo mới | Ghi khi |
|---|---|
| trong tầm | bin đang trống/unknown, **hoặc** bin đang có số đo từ cảm biến có tầm ≥ cảm biến mới |
| ngoài tầm (trống) | bin đang trống và cảm biến mới có tầm ≥ cảm biến cũ, **hoặc** bin đang có số đo từ **chính** cảm biến này (cùng tầm) |

Ý nghĩa: một cảm biến tầm ngắn báo "trống" không xóa được vật cản mà LiDAR tầm xa đã thấy.

`addRangeReading()` ([dòng 277-311](../src/lib/collision_stop/core/SensorFusion.cpp#L277)) làm việc tương tự cho `distance_sensor` (cảm biến 1 tia): ghi cùng một giá trị vào mọi bin trong FOV, có bù nghiêng theo hướng của cảm biến.

### 3.4 `sensor_fusion::refresh()`: hết hạn và `data_present`

[SensorFusion.cpp:313-349](../src/lib/collision_stop/core/SensorFusion.cpp#L313), chạy mỗi chu kỳ:

1. Bin nào không được ghi trong > 250 ms thì thành `UINT16_MAX` (unknown). Hằng `kRangeStreamTimeoutUs` trong [ObstacleMap.hpp](../src/lib/collision_stop/core/ObstacleMap.hpp), dùng chung cho Manual và Auto. Upstream là 500 ms; từ 27/11/2026 rút còn 250 ms (5 bản tin của LiDAR 20 Hz). **LiDAR phải ≥ ~10 Hz**: LiDAR 5 Hz (200 ms/bản tin) chỉ cần trễ 1 bản tin là CP báo mất dữ liệu và dừng giả.
2. **`CP_RANGE`:** bin có số đo thật xa hơn `CP_RANGE` (mặc định 10 m) được ghi lại thành "trống" (= `data_maxranges[i]`). LiDAR vẫn publish tới 30 m, nhưng CP chỉ quan tâm 10 m.
3. `data_present = true` nếu có **ít nhất một bin đã biết** (trống hoặc có số đo) **và** map vẫn tươi (bản tin mới nhất < 250 ms).

`data_present = false` nghĩa là mất toàn bộ cảm biến. Trường hợp mất một phần (một số bin unknown) được xử lý riêng bằng `unknown_ahead` ở bước 3.

---

## 4. Bước 2: adapter `CollisionStopAuto::update()`

[CollisionStopAuto.cpp:68-196](../src/lib/collision_stop/px4/CollisionStopAuto.cpp#L68)

**a. Reset khi đổi mode** ([dòng 72](../src/lib/collision_stop/px4/CollisionStopAuto.cpp#L72)). Mission, Hold và RTL dùng chung một `FlightTaskAuto`, nên `activate()` không chạy khi chuyển qua lại giữa chúng. Vì vậy adapter tự so sánh `nav_state` và reset state machine khi nó đổi.

**b. Khi nào CP chạy** ([dòng 93](../src/lib/collision_stop/px4/CollisionStopAuto.cpp#L93)):

```
active = CP_AUTO_EN > 0  &&  CP_DIST > 0  &&  nav_state == AUTO_MISSION  &&  waypoint ∈ {position, velocity, loiter}
```

Nếu `active = false`, state machine reset và smoother không bị đụng tới. Lý do inactive được ghi vào `collision_stop_status.inactive_reason`.

**c. Gia tốc từ góc nghiêng** ([dòng 96-100](../src/lib/collision_stop/px4/CollisionStopAuto.cpp#L96)):

```
normal_accel = min(MPC_ACC_HOR, tan(CP_MAX_ANGLE)·g)      10° → 1,73 m/s²
brake_accel  = max(normal_accel, tan(CP_BRAKE_ANGLE)·g)   15° → 2,63 m/s²
```

Cả hai góc đều bị chặn bởi `MPC_TILTMAX_AIR` (A11).

**d. Hướng bay** ([dòng 108-115](../src/lib/collision_stop/px4/CollisionStopAuto.cpp#L108)):

- Nếu có velocity setpoint dài hơn 0,1 m/s thì dùng nó (waypoint kiểu velocity).
- Nếu không, dùng `target − position` (waypoint kiểu position: hướng thẳng tới waypoint).
- Ngắn hơn 0,1 m thì `has_direction = false`, ví dụ khi đã tới waypoint.

**e. Gọi StopLimiter hai lần (A12)** ([dòng 117-148](../src/lib/collision_stop/px4/CollisionStopAuto.cpp#L117)):

- Lần 1 theo hướng bay.
- Nếu vận tốc đo > 0,5 m/s thì gọi lần 2 theo **hướng chuyển động thực** (gió, trôi, smoother cắt góc). Kết quả nào chặt hơn (`safe_velocity` nhỏ hơn) thì dùng. `critical` và `unknown_ahead` được OR từ cả hai lần.

**f. Gọi state machine, rồi ghi output vào smoother** ([dòng 151-167](../src/lib/collision_stop/px4/CollisionStopAuto.cpp#L151)):

```cpp
smoothing.setMaxAccelerationXY(out.use_brake_accel ? brake_accel_xy : normal_accel_xy); // trừ khi PX4 đang phanh khẩn cấp
if (PX4_ISFINITE(out.velocity_limit)) {
    smoothing.setCruiseSpeed(min(cruise, out.velocity_limit));
    smoothing.setMaxVelocityXY(min(MPC_XY_VEL_MAX, out.velocity_limit));
}
force_zero_velocity = force_zero_velocity || out.force_zero_velocity;
```

Lưu ý: khi CP đang chạy, gia tốc **luôn** bị giới hạn ở 10° hoặc 15°, kể cả khi đường trống. Bay Mission có CP bật vì vậy tăng tốc chậm hơn so với khi tắt CP.

**g. Thông báo và status:** `_reportEvents()` gửi STATUSTEXT khi dừng hoặc bay tiếp (≤ 50 ký tự). `_publishStatus()` publish `collision_stop_status` mỗi chu kỳ (chỉ để debug, không đưa ngược vào điều khiển).

---

## 5. Bước 3: `StopLimiter::calculateSafeVelocity()`

[StopLimiter.cpp:56-155](../src/lib/collision_stop/core/StopLimiter.cpp#L56). Đây là hàm thuần: input là map + hướng bay + vận tốc đo + mô hình phanh; output là `SafeVelocityResult`.

### 5.1 Chuẩn bị (trước vòng lặp)

- Input không hợp lệ (không có dữ liệu, hướng 0, jerk hoặc gia tốc ≤ 0) thì trả `valid = false` ngay.
- `keep = max(min_distance của cảm biến, CP_DIST)`. Nếu chưa biết `min_distance` (`UINT16_MAX`) thì coi là 0 (R2/R3).
- `velocity_along = max(0, v_đo · hướng_bay)`: phần vận tốc cần phải phanh.
- **Nón unknown** ([dòng 79-82](../src/lib/collision_stop/core/StopLimiter.cpp#L79)): nửa góc = atan(`CP_PATH_W` / max(keep, 0,5)) + 2,5°. Với 0,8 m và 2 m ra **≈ 24,3°**. Đây là góc mà hành lang rộng 0,8 m chiếm khi nhìn từ khoảng cách giữ.

### 5.2 Vòng lặp qua 72 bin: quyết định cho từng bin

| Thứ tự | Điều kiện | Xử lý | Dòng |
|---|---|---|---|
| 1 | bin = `UINT16_MAX` (unknown) | nếu nằm trong nón ±24° phía trước thì `unknown_ahead = true`; không giới hạn vận tốc | [88](../src/lib/collision_stop/core/StopLimiter.cpp#L88) |
| 2 | bin ≥ `data_maxranges` (trống, kể cả xa hơn `CP_RANGE`) | bỏ qua | [99](../src/lib/collision_stop/core/StopLimiter.cpp#L99) |
| 3 | bin ≤ `min_distance` (quá gần, A4/A5) | nếu ở nửa phía trước (cos > 0) thì quãng dừng = −1 → **critical**; nằm phía sau thì bỏ qua | [107](../src/lib/collision_stop/core/StopLimiter.cpp#L107) |
| 4 | bin có số đo bình thường | dọc = d·cosθ; ngang = d·sinθ. Bỏ qua nếu dọc ≤ 0 (phía sau) hoặc ngang > `CP_PATH_W` (ngoài hành lang, A3) | [118-125](../src/lib/collision_stop/core/StopLimiter.cpp#L118) |

θ là góc giữa hướng bay và **tâm bin**. Hành lang là dải rộng ±`CP_PATH_W` dọc theo đường bay, dài vô hạn về phía trước (không dừng ở waypoint).

Với mỗi bin còn lại:

```
delay_distance    = velocity_along × (CP_DELAY + tuổi_bin)                       dòng 130
stopping_distance = dọc − keep − delay_distance                                  dòng 132
max_velocity      = computeMaxSpeedFromDistance(jerk, brake_accel, stopping_distance)   (0 nếu ≤ 0)
```

`computeMaxSpeedFromDistance` ([TrajMath.hpp:61](../src/lib/mathlib/math/TrajMath.hpp#L61)) giải phương trình quãng phanh có tính thời gian tăng gia tốc theo jerk:

```
b = 4·a²/j ;  c = −2·a·s ;  v_max = (−b + √(b² − 4c)) / 2
```

Bin chặt nhất (`max_velocity` nhỏ nhất) được giữ làm kết quả: `safe_velocity`, `stopping_distance`, `critical = stopping_distance ≤ 0`, và `braking_required = velocity_along > max_velocity`.

### 5.3 Ví dụ số

Dùng giá trị mặc định: `CP_DIST` 2 m, `CP_DELAY` 0,4 s, tuổi bin 0,03 s, `MPC_JERK_AUTO` 4, phanh 15° (2,63 m/s²). Vật cản nằm thẳng phía trước.

| Khoảng cách | v đo | quãng trễ | stopping_distance | safe_velocity | Kết luận |
|---|---|---|---|---|---|
| 10 m | 4,0 m/s | 1,72 m | 6,28 m | 3,25 m/s | v > safe → **Braking** |
| 8 m | 3,0 | 1,29 | 4,71 | 2,60 | Braking |
| 5 m | 2,0 | 0,86 | 2,14 | 1,36 | Braking |
| 3 m | 1,0 | 0,43 | 0,57 | 0,41 | Braking |
| 2,5 m | 0,5 | 0,22 | 0,28 | 0,21 | sắp chạm ngưỡng dừng 0,2 m |

Đọc bảng: tốc độ cho phép giảm dần theo khoảng cách nên UAV chậm lại từ ~10 m. Lệnh "dừng" chỉ bật khi `stopping_distance ≤ 0,2 m`, lúc UAV đã chậm (~0,2–0,5 m/s). Vì vậy dừng êm và UAV dừng ở khoảng 2,4–2,6 m (SITL).

`CP_DELAY` 0,4 s khá bảo thủ: ở 4 m/s nó "ăn" mất 1,7 m. Đây là lý do tốc độ bắt đầu giảm từ xa.

---

## 6. Bước 4: `BrakeStateMachine::step()`

[BrakeStateMachine.cpp:77-183](../src/lib/collision_stop/core/BrakeStateMachine.cpp#L77). Input: `active`, `data_present`, `has_direction`, `safe_velocity`, `now`. Bộ nhớ giữ giữa các chu kỳ: `_stopped`, `_stop_reason`, `_clear_start`, `_brake_accel_active`, `_stop_count`.

### 6.1 Thứ tự ưu tiên trong một chu kỳ

```
1. !active                       → reset hết, state Inactive, không đụng smoother
2. có lý do dừng (_evaluateStopReason):
      !data_present              → NoData
      có hướng && sv.valid && (critical || stopping_distance ≤ 0,2)  → Obstacle (state Blocked)
      có hướng && unknown_ahead  → UnknownAhead
   → _stopped = true, ép vận tốc 0, trần 0, gia tốc phanh. stop_event nếu dừng mới hoặc đổi nguyên nhân.
3. đang _stopped (không còn lý do dừng nhưng chưa được đi):
      path_clear = !has_direction || !sv.valid || stopping_distance > 0,5
      path_clear liên tục ≥ CP_RESUME_T (2 s) → bay tiếp (resume_event), reset gia tốc phanh
      chưa đủ → state Stopped, vẫn ép 0
      không clear → reset đồng hồ về 0
4. !has_direction → NoDirection (không giới hạn)
5. !sv.valid      → Clear (không có vật cản trong hành lang; không giới hạn vận tốc, gia tốc 10°)
6. còn lại        → Limiting / Braking: trần vận tốc = safe_velocity, gia tốc phanh theo A15
```

Thứ tự này có hệ quả:

- **Mất dữ liệu được xét trước vật cản.** Khi không có dữ liệu thì không thể biết có vật cản hay không.
- Vật cản được xét trước unknown. Nếu đã biết có vật cản thì báo "obstacle ahead".
- Ngưỡng dừng 0,2 m và ngưỡng bay tiếp 0,5 m khác nhau (trễ, hysteresis), cộng với thời gian chờ 2 s. Nhờ vậy nhiễu cảm biến quanh ngưỡng không làm UAV dừng-đi liên tục.
- Trong lúc đang dừng, nếu UAV lật qua lại giữa Blocked và Stopped thì không gửi lại thông báo, vì `_stop_reason` được giữ.

### 6.2 Bảng output theo state

| State | Số | `force_zero_velocity` | `velocity_limit` | Gia tốc | Ý nghĩa |
|---|---|---|---|---|---|
| Inactive | 0 | – | – | không đụng | ngoài Mission / CP tắt |
| NoData | 1 | ✔ | 0 | phanh | mất toàn bộ cảm biến |
| NoDirection | 2 | – | ∞ | thường | không có hướng bay |
| Clear | 3 | – | ∞ | thường | hành lang trống |
| Stopped | 4 | ✔ | 0 | phanh | đã dừng, đang chờ đường trống 2 s |
| Limiting | 5 | – | safe_velocity | thường / phanh (A15) | có vật cản, chưa phải phanh |
| Braking | 6 | – | safe_velocity | thường / phanh (A15) | có vật cản, v đo > safe_velocity |
| Blocked | 7 | ✔ | 0 | phanh | vật cản trong ngưỡng 0,2 m |
| UnknownAhead | 8 | ✔ | 0 | phanh | mù trong nón phía trước |

### 6.3 Gia tốc phanh khi Limiting / Braking (A15)

[Dòng 172-180](../src/lib/collision_stop/core/BrakeStateMachine.cpp#L172):

```
margin = safe_velocity − velocity_along
margin ≤ 0,1 m/s → bật gia tốc phanh (15°)
margin > 0,3 m/s → tắt (về 10°)
khoảng giữa      → giữ nguyên (trễ)
```

Lý do: `PositionSmoothing` chỉ có **một** giới hạn gia tốc dùng chung cho tăng tốc và giảm tốc. Nếu luôn cho 15° thì sau khi bay tiếp UAV cũng tăng tốc ở 15°. Bộ điều khiển vận tốc cộng thêm khoảng 3° bám sai lệch, nên đã đo được 17,5° (M7). Giờ chỉ khi UAV chạm sát tốc độ cho phép (tức phải giảm tốc) mới được dùng 15°.

`CP_BRAKE_ANGLE` chỉ là giới hạn của **quỹ đạo**, không phải giới hạn cứng. Nghiêng thật có thể vượt nó vài độ. Giới hạn cứng duy nhất là `MPC_TILTMAX_AIR`.

---

## 7. Bước 5: output tác động thế nào

- **`force_zero_velocity = true`**: [PositionSmoothing.cpp:48-52](../src/lib/motion_planning/PositionSmoothing.cpp#L48) đặt velocity target = 0 thay cho vận tốc hướng waypoint. Quỹ đạo giảm về 0 theo jerk và gia tốc cho phép, sau đó vị trí setpoint đứng yên. UAV **giữ vị trí ngay trong Mission**; navigator vẫn giữ waypoint hiện tại.
- **Trần vận tốc** (`setCruiseSpeed` / `setMaxVelocityXY`): smoother không sinh quỹ đạo nhanh hơn trần. Khi trần giảm dần theo khoảng cách (bảng 5.3), UAV chậm dần.
- **Gia tốc** (`setMaxAccelerationXY`): quyết định độ dốc của việc tăng hoặc giảm tốc.
- Khi bay tiếp: hết `force_zero`, trần quay về `safe_velocity` (hoặc ∞ nếu đường trống), gia tốc 10°. Smoother tự đưa UAV tới waypoint đang dở.

CP **không** gửi `vehicle_command`, không đổi mode, không đụng navigator. QGC vẫn hiện "Mission" trong lúc UAV đứng yên. Dấu hiệu duy nhất là STATUSTEXT.

---

## 8. Ví dụ chạy theo thời gian (giống kịch bản SITL)

**M1: bay thẳng 4 m/s vào khối.**

```
cách khối ~10 m       Clear → Limiting → Braking     trần vận tốc giảm dần, A15 bật phanh 15°
cách ~2,7 m, v≈0,3    stopping_distance ≤ 0,2 → Blocked  "stopped, obstacle ahead"
đứng yên              Blocked/Stopped (stopping_distance ≈ 0,3–0,45 < 0,5)  → không bao giờ resume
                      mission không xong, UAV đứng ~2,4–2,5 m trước khối
```

**M11: dời khối 5 s sau khi dừng.** Đường trống → `!sv.valid` → path_clear; sau 2,0 s → `resume_event` "path clear, resuming" → Clear → bay hết mission.

**M7: tắt LiDAR 3 s khi đang bay.** Bản tin dừng → sau 250 ms map hết tươi → `data_present = false` → NoData, dừng ngay ("sensor data lost"). Có dữ liệu lại → đường trống 2 s → bay tiếp → sau đó dừng trước khối như M1.

**Đổi mode giữa chừng (Mission → Hold → Mission).** `nav_state` đổi → reset. Vào lại Mission → map có ngay bản tin cuối (#13) → nếu vật cản vẫn còn thì dừng lại ngay ở chu kỳ đầu.

---

## 9. Debug: đối chiếu `collision_stop_status` với code

Topic `collision_stop_status` ([msg/CollisionStopStatus.msg](../msg/CollisionStopStatus.msg)) được ghi mọi mẫu vào ULog.

| Trường | Lấy từ | Xem khi |
|---|---|---|
| `state`, `stopped`, `stop_reason`, `stop_count` | BrakeStateMachine | UAV dừng vì sao, bao nhiêu lần |
| `inactive_reason` | adapter (bước 4b) | CP không chạy (sai mode, sai loại waypoint, tham số) |
| `obstacle_data_present`, `no_data_duration` | `refresh()` | nghi mất cảm biến |
| `safe_velocity`, `stopping_distance`, `obstacle_distance`, `obstacle_direction` | StopLimiter, bin chặt nhất | dừng sai / dừng thừa: bin nào gây ra |
| `unknown_ahead` | StopLimiter (OR 2 lần) | dừng vì mù |
| `travel_direction`, `measured_velocity_parallel` | adapter | hướng bay có đúng không (A6) |
| `max_accel_xy`, `cruise_speed_limit`, `max_velocity_limit` | output đưa vào smoother | smoother bị giới hạn ra sao |
| `clear_duration` | BrakeStateMachine | đang đếm bao lâu trước khi bay tiếp |

Công cụ: `Tools/simulation/cp_stop/report/cp_flight_report.py` (HTML), `scenarios/summarize_run.py` (JSON), `scenarios/compare_runs.py` (so sánh hai lần chạy).

---

## 10. Giới hạn đã biết của logic hiện tại

| # | Hành vi | Hệ quả | Trạng thái |
|---|---|---|---|
| A16 | lệch ngang tính theo tâm bin 5° | mép hành lang thực tế `CP_PATH_W` ± 0,1–0,3 m | chấp nhận (27/11) |
| – | hành lang kéo dài qua waypoint | waypoint cuối cách tường < `CP_DIST` thì UAV dừng trước waypoint, mission không bao giờ xong | **chấp nhận (27/11)**: thà dừng nhầm còn hơn va chạm |
| – | mất LiDAR: chỉ phát hiện sau 250 ms (bin hết hạn), rồi mới phanh | SITL M7 4 m/s: phát hiện sau 252 ms (0,94 m), phanh thêm 4,51 m, tổng **5,45 m** từ lúc mất (500 ms cũ: 6,45 m). Dư ~2,5 m so với `CP_RANGE` − `CP_DIST` = 8 m | rút timeout 27/11; theo scope 4 m/s |
| – | vật cản tĩnh / mất cảm biến vĩnh viễn | UAV đứng yên trong Mission mãi. Thoát bằng: người lái đổi mode, hoặc failsafe của PX4 (pin yếu `COM_LOW_BAT_ACT`, mất datalink `NAV_DLL_ACT`, mất RC, `COM_FLT_TIME_MAX`). PX4 không có timeout riêng cho mission bị kẹt. **RTL / Hold không có CP Auto bảo vệ**: RTL leo lên `RTL_RETURN_ALT` rồi bay thẳng về, chỉ an toàn nhờ độ cao | chấp nhận (27/11): giao cho người lái / failsafe |
| – | CP bật thì gia tốc luôn ≤ 10° khi tăng tốc | bay Mission chậm hơn lúc tắt CP | theo thiết kế |
| A6 | hướng bay = hướng tới waypoint | smoother cắt góc thì hướng thật khác; giảm nhẹ bằng lần gọi theo hướng trôi (A12) | giảm nhẹ |
| D5 | không lọc tia chạm thân | giả định thân nằm trong vùng chết LiDAR và driver không ghi 0 | giả định |
| – | GZBridge ghi tia NaN/±inf thành trống | SITL chưa tái hiện được unknown / vật cản quá gần | chỉ test bằng gtest |
| – | Manual | vẫn là CP gốc của upstream (`CollisionPrevention::modifySetpoint`), chưa dùng core | bước 6 chưa làm |
