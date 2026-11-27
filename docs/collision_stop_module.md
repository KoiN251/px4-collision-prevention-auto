# Thư viện `collision_stop`: cấu trúc và cách hoạt động

Cập nhật 26/11/2026 (bản dừng trong Mission, không còn Hold), nhánh `feature/cp-stop-only`. Thay cho khoảng 300 dòng CP nằm trong `FlightTaskAuto` và phần xử lý cảm biến trong `CollisionPrevention`.

## 1. Cấu trúc

```
src/lib/collision_stop/
├── CMakeLists.txt              2 thư viện: collision_stop (lõi) và collision_stop_auto (adapter PX4)
├── collision_stop_params.c     tham số mới: CP_PATH_W, CP_RESUME_T
├── core/                       thuần C++: không uORB, không param, không hrt_absolute_time()
│   ├── ObstacleMap.hpp         bản đồ 72 bin × 5° (cm) + timestamp, tầm cảm biến, FOV của từng bin
│   ├── ObstacleMath.{hpp,cpp}  hình học (chiếu tia lên mặt phẳng ngang, góc bin) — chuyển từ collision_prevention
│   ├── SensorFusion.{hpp,cpp}  obstacle_distance / distance_sensor → ObstacleMap
│   ├── StopLimiter.{hpp,cpp}   bản đồ + hướng bay + vận tốc → vận tốc an toàn (SafeVelocityResult)
│   └── BrakeStateMachine.{hpp,cpp}  quyết định theo thời gian: dừng, giữ dừng, tự bay tiếp
├── px4/
│   └── CollisionStopAuto.{hpp,cpp}  adapter cho FlightTaskAuto
└── test/                       gtest: ObstacleMath (7), SensorFusion (14), StopLimiter (30), BrakeStateMachine (22)
```

Luồng mỗi chu kỳ của `FlightTaskAuto` (~50 Hz):

```
uORB obstacle_distance, distance_sensor, vehicle_attitude
   │  CollisionPrevention (lớp nhập dữ liệu, dùng chung với Manual)
   ▼
SensorFusion ──► ObstacleMap ──► StopLimiter ──► SafeVelocityResult
                                                    │
                                      BrakeStateMachine (dừng / bay tiếp sau CP_RESUME_T)
                                                    │
                     CollisionStopAuto: PositionSmoothing (gia tốc, cruise, vận tốc tối đa),
                     force_zero_velocity (vẫn ở Mission), thông báo mavlink, collision_stop_status
```

Manual vẫn dùng `CollisionPrevention::modifySetpoint()` của upstream, nhưng phần xử lý cảm biến bên trong đã gọi `SensorFusion` (phương án b): Manual và Auto dùng chung một cách xử lý dữ liệu, đã có test.

## 2. Từng phần

### `ObstacleMap` (core)
Struct thuần, cùng mã hóa với `obstacle_distance` (cm): `0` = gần hơn tầm tối thiểu, `≥ data_maxranges[i]` = trống, `UINT16_MAX` = không biết. Mỗi bin lưu thời điểm ghi và tầm của cảm biến đã ghi nó. Hàm `binDirection(i, yaw)` cho hướng bin trong NED.

### `SensorFusion` (core, namespace `collision_stop::sensor_fusion`)
Chuyển nguyên từ `CollisionPrevention`, không đổi thuật toán:
- `mergeHeader()`: cập nhật timestamp, tầm min/max của bản đồ.
- `addObstacleScan()`: scan BODY_FRD được chiếu lên mặt phẳng ngang bằng attitude đầy đủ, nhiều tia rơi vào một bin thì lấy giá trị nhỏ nhất (min-pooling). Attitude lệch > 100 ms: bỏ các tia có số đo thật.
- `addRangeReading()`: cảm biến 1 tia (distance_sensor).
- `enterData()`: ưu tiên giữa các cảm biến chồng FOV.
- `refresh()`: bin quá 250 ms (`kRangeStreamTimeoutUs`, upstream 500 ms) thành không biết; số đo thật xa hơn `CP_RANGE` thành trống; tính `data_present` và vật cản gần nhất.

Lớp nối với PX4 (`CollisionPrevention`) chỉ copy bản tin uORB sang struct thuần rồi gọi các hàm trên.

### `StopLimiter` (core, namespace `collision_stop::stop_limiter`)
Đầu vào: bản đồ, hướng bay, vận tốc đo, jerk, gia tốc phanh, `CP_DIST`, `CP_DELAY`, `CP_PATH_W`, yaw, thời điểm hiện tại.

Với mỗi bin:
1. Bỏ bin **trống** (không có số đo thật trong tầm, kể cả xa hơn `CP_RANGE`). Bin **không biết** không có khoảng cách nên không giới hạn tốc độ, nhưng nếu nằm trong **nón phía trước** (nửa góc `atan(CP_PATH_W / CP_DIST) + 2,5°` ≈ ±24° với 0,8 / 2 m) thì bật `unknown_ahead` (A13): hướng bay không được cảm biến nhìn thấy.
2. Bin **gần hơn tầm tối thiểu** của cảm biến ở nửa phía trước → **critical** (sửa A4).
3. Bin có số đo thật: tính khoảng cách **dọc đường bay** `d·cosθ` và **lệch ngang** `d·sinθ`. Chỉ xét nếu ở phía trước và lệch ngang ≤ `CP_PATH_W` (hành lang mà UAV sẽ quét qua, sửa A3).
4. `quãng dừng = dọc đường bay − CP_DIST − v_dọc × (CP_DELAY + tuổi dữ liệu)`; `v_an_toàn = computeMaxSpeedFromDistance(jerk, a_phanh, quãng dừng)`.
5. Lấy bin chặt nhất. `braking_required` khi vận tốc dọc đường bay > `v_an_toàn`; `critical` khi quãng dừng ≤ 0.

`valid = false` nghĩa là **không có vật cản thật trong hành lang**; `unknown_ahead` độc lập với `valid`.

### `BrakeStateMachine` (core)
Từ 26/11/2026 (bản 2): **không đổi mode**. Gặp vật cản, mất dữ liệu hay mù hướng bay thì UAV dừng **ngay trong Mission**, giữ vị trí, và **tự bay tiếp** khi đường trống liên tục `CP_RESUME_T` (2 s). Không còn ngưỡng vận tốc "đã dừng" (`CP_STOP_VEL`), nên giảm tốc khi tới waypoint gần vật cản không bao giờ gây dừng.

| Trạng thái | Khi nào | Lệnh cho smoother |
|---|---|---|
| Inactive | CP tắt, không phải Mission, waypoint takeoff/land | không đụng tới (xóa trạng thái dừng) |
| NoData | mất dữ liệu | **dừng** |
| NoDirection | không có hướng bay | không đụng tới |
| Clear | không có vật cản trong hành lang | gia tốc thường |
| Stopped | nguyên nhân dừng đã hết, đang đếm `CP_RESUME_T` | **giữ dừng** |
| Limiting | có vật cản trong hành lang | trần vận tốc = v_an_toàn; gia tốc phanh chỉ khi v_dọc ≥ v_an_toàn − 0,1 (tắt dưới − 0,3), còn lại gia tốc thường (A15) |
| Braking | vượt v_an_toàn | trần vận tốc, gia tốc phanh |
| Blocked | quãng dừng ≤ 0,2 m (gồm critical / vật cản xuất hiện đột ngột) | **dừng** |
| UnknownAhead | bin không biết trong nón phía trước | **dừng** |

- **Dừng** = `force_zero_velocity` + trần vận tốc 0 + gia tốc phanh. Smoother đưa vận tốc mục tiêu về 0 theo jerk, rồi giữ nguyên vị trí setpoint → UAV đứng tại chỗ (không trôi theo gió), mode vẫn là Mission.
- **Bay tiếp** khi: có dữ liệu, không có vật cản / mù trong hướng bay, và vật cản (nếu còn) có quãng dừng > 0,5 m (trễ 0,3 m so với ngưỡng dừng 0,2 m, chống dừng–đi liên tục do nhiễu), liên tục `CP_RESUME_T`. Vật cản quay lại thì đếm lại từ đầu.
- Vật cản tĩnh: dừng xong, quãng dừng nằm giữa 0,2 và 0,5 m → đứng mãi trong Mission tới khi người lái đổi mode. **Không lùi** (giữ khoảng cách = không tiến thêm).
- Thông báo mavlink một lần mỗi lần dừng / đổi nguyên nhân ("Collision Prevention: stopped, obstacle ahead / sensor data lost / blind ahead") và khi bay tiếp ("Collision Prevention: path clear, resuming"), mỗi câu ≤ 50 ký tự (một STATUSTEXT).
- Reset khi `nav_state` đổi hoặc CP không áp dụng.

### `CollisionStopAuto` (px4)
Adapter duy nhất `FlightTaskAuto` gọi:
- Reset khi `nav_state` đổi (Mission/Hold/RTL dùng chung task).
- Gia tốc thường = `min(MPC_ACC_HOR, tan(CP_MAX_ANGLE)·g)`, gia tốc phanh = `tan(CP_BRAKE_ANGLE)·g`; cả hai góc bị kẹp bởi `MPC_TILTMAX_AIR` (A11).
- Gọi `StopLimiter` hai lần: theo hướng setpoint và theo **hướng vận tốc đo** khi > 0,5 m/s, lấy kết quả chặt hơn (A12: trôi ngang, cắt góc).
- Khi PX4 đang phanh khẩn cấp (1 g), CP không ghi đè giới hạn gia tốc (A9).
- Gộp `unknown_ahead` của cả hai lần gọi.
- Thông báo dừng / bay tiếp qua mavlink, publish `collision_stop_status` (trường `stopped`, `stop_reason`, `stop_count`, `unknown_ahead`; đã bỏ các trường Hold).

### Hook trong upstream
| File | Thay đổi |
|---|---|
| `FlightTaskAuto.hpp` | 1 include, 1 member, 1 khai báo hàm |
| `FlightTaskAuto.cpp` | `reset()` trong `activate()`, 1 lời gọi trong `update()`, hàm `_updateCollisionStop()` ~20 dòng điền Input |
| `tasks/Auto/CMakeLists.txt` | link `collision_stop_auto` |
| `src/lib/CMakeLists.txt` | `add_subdirectory(collision_stop)` |
| `collision_prevention/*` | lớp nhập dữ liệu gọi `SensorFusion` / `StopLimiter` |

`FlightTaskAuto` không còn chứa logic CP nào (trước: ~310 dòng).

## 3. Tham số

| Param | Mặc định | Dùng ở | Ghi chú |
|---|---|---|---|
| `CP_DIST` | −1 (tắt) | M + A | khoảng cách dừng |
| `CP_RANGE` | 10 m | M + A | số đo xa hơn = trống |
| `CP_DELAY` | 0,4 s | M + A | |
| `CP_GUIDE_ANG` | 30° (airframe 4250: **0**) | M | 0 = không vòng qua vật cản |
| `CP_GO_NO_DATA` | 0 | M | |
| `CP_AUTO_EN` | 0 | A | |
| `CP_MAX_ANGLE` | 10° | A | gia tốc khi không có vật cản |
| `CP_BRAKE_ANGLE` | **15°** (trước 30°) | A | gia tốc phanh và tính v_an_toàn |
| ~~`CP_STOP_VEL`~~ | — | — | **đã bỏ** (không còn xét vận tốc để chuyển Hold) |
| `CP_RESUME_T` | **2 s (mới)** | A | đường trống bao lâu thì Mission bay tiếp |
| `CP_PATH_W` | **0,8 m (mới)** | A | nửa bề rộng hành lang |
| ~~`CP_AUTO_DIST`~~ | — | — | **đã bỏ** (A10, không được dùng) |

## 4. Kiểm chứng

- Build: `make px4_sitl_default`, `make px4_fmu-v6x_cpstop` (flash ~92,0 %).
- Test: `make tests TESTFILTER=CollisionPrevention`, sau đó trong `build/px4_sitl_test`: `ctest -R "CollisionPrevention|SensorFusion|StopLimiter|BrakeStateMachine|ObstacleMath"` → 33 + 14 + 30 + 22 + 7 = 106 pass.
- SITL: `SCENARIO_ARGS="--cp-brake-angle 15" Tools/simulation/cp_stop/scenarios/run_scenarios.sh M1:5:4 ...`, so sánh bằng `scenarios/compare_runs.py <mốc>.out <mới>.out`. Kết quả trong `docs/cp_scope_profiles.md` và `docs/cp_issue_status.md`. Kịch bản bản 2: M11 (dời khối bằng `gz service .../set_pose` để kiểm tra bay tiếp), M12 (waypoint cách khối 2,6 m, không được dừng).

## 5. Quy ước đặt tên (theo `docs/en/contribute/code.md` của PX4, Google C++ style)

| Quy định | Áp dụng trong `collision_stop` |
|---|---|
| Hàm / phương thức `lowerCamelCase()` | `calculateSafeVelocity`, `addObstacleScan`, `stopReason`, ... |
| Thành viên private `_snake_case` | `_braking_latched`, `_hold_request`, `_state_machine`, ... |
| Hằng số `kCamelCase` | `kBinCount`, `kBinSize`, `kDistanceUnknown`, `kRangeStreamTimeoutUs`, `kFrameBodyFrd`, `kAckAccepted`, `kMinDriftCheckSpeed`, ... |
| Namespace viết thường | `collision_stop`, `collision_stop::sensor_fusion`, `collision_stop::stop_limiter` |
| Không "số ma" | ngưỡng có tên (`kMinTravelDirection`, `kMinDriftCheckSpeed`, `kMaxCpTiltDeg`, `kTooCloseStoppingDistance`) hoặc nằm trong `BrakeStateMachine::Config` |
| Đơn vị trong chú thích | `[m]`, `[m/s]`, `[us]`, `[deg]` ở khai báo |
| Tab, dòng ≤ 120 ký tự, astyle | `Tools/astyle/check_code_style.sh` sạch cho mọi file mới / sửa |
| File `.cpp`, tên file theo lớp | `BrakeStateMachine.cpp`, ... |

Giữ nguyên tên cũ có lý do: `ObstacleMath` (namespace CamelCase, code upstream chuyển sang, giữ để rebase lên v1.18 ít xung đột) và `CollisionPrevention::BIN_COUNT` / `BIN_SIZE` (API upstream, test cũ dùng).
