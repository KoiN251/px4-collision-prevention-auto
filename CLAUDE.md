# CLAUDE.md — PX4 Collision Prevention (chỉ dừng khi gặp vật cản)

Ngôn ngữ làm việc: tiếng Việt (tên hàm, biến, comment code giữ tiếng Anh).

## 1. Mục tiêu

- UAV **chỉ dừng** khi gặp vật cản, ở **cả Manual và Auto**. Không né, không đổi hướng.
- **Không dùng VFH.** Code VFH đã bị xóa khỏi nhánh `feature/cp-stop-only` (commit 7c02383). Bản gốc còn trên `feature/cp-lidar-optimization` nếu cần tra lại.
- Nền: PX4 v1.17.0. Repo: `KoiN251/px4-collision-prevention-auto` (remote `koin` trong máy).
- Tài liệu:
  - `docs/cp_report_tong_hop.md` (+ hình trong `docs/cp_report_media/`): **báo cáo tổng hợp mới nhất (19/11/2026)** — xử lý dữ liệu, Manual, Auto, khuyết điểm (D*, M*, A*) và đề xuất. Chuyển từ file .docx; đọc file này trước khi sửa code.
  - `docs/collision_prevention_safety_layer_report.md`: tài liệu thiết kế stop-only cũ.
  - `docs/collision_stop_module.md`: **cấu trúc thư viện `src/lib/collision_stop`** (từ 26/11/2026), từng phần, hook upstream, tham số.
  - `docs/collision_stop_source_guide.md`: **giải thích source theo một chu kỳ điều khiển (27/11/2026)**: hook → nhập dữ liệu → StopLimiter (ví dụ số) → BrakeStateMachine (thứ tự ưu tiên, bảng state) → smoother, đối chiếu `collision_stop_status`, giới hạn đã biết.
  - `docs/collision_stop_review.md`: **review 26/11/2026**: quy ước tên PX4, lỗi R1–R4 tìm khi review, danh sách test, đánh giá mức sẵn sàng.
  - `docs/cp_issue_status.md`: **bảng trạng thái mọi lỗi (D*, M*, A*, #) đã sửa / chưa sửa + phân loại K1–K8**. Cập nhật khi sửa lỗi.
  - `docs/cp_scope_profiles.md`: **scope CP theo cảm biến + máy bay** (công thức v_max, hồ sơ x500 đo được, ràng buộc nghiêng của LiDAR 2D, quy trình khi đổi cảm biến). Tính bằng `Tools/simulation/cp_stop/calibration/cp_scope_calc.py`. **Đổi cảm biến / khung → cập nhật file này.**
- CP Auto (từ 20/11/2026) **chỉ chạy trong `AUTO_MISSION`** (Hold, RTL, Takeoff, Land không chạy). Trong Mission, item takeoff (type TAKEOFF) và đoạn hạ thẳng của land (type LAND) bị bỏ qua; đoạn bay ngang tới điểm land (navigator đổi thành WAYPOINT) vẫn được bảo vệ. "Go to location" của QGC chạy trong Hold nên **không** được bảo vệ.
- **Hành vi Auto từ 26/11/2026 (bản 2): không đổi mode.** Vật cản trong `CP_DIST` (quãng dừng ≤ 0,2 m), mất dữ liệu, hay bin unknown trong hướng bay → ép vận tốc 0, giữ vị trí **ngay trong Mission**; đường trống (quãng dừng > 0,5 m) liên tục `CP_RESUME_T` (2 s) → Mission tự bay tiếp. Không lùi. Đã bỏ Hold và `CP_STOP_VEL`. Tia chạm thân: không lọc (D5), giả định thân nằm trong vùng chết LiDAR và driver không ghi 0 cho vùng đó.
- Mục tiêu hiện tại: (1) refactor CP thành module tách rời dùng chung cho Manual và `FlightTaskAuto`, xử lý sensor tách riêng (mục 6); (2) viết báo cáo workflow Manual stop; (3) đọc source để hỗ trợ phát triển tiếp.

### Môi trường

- Ubuntu 24, Claude Code (VS Code / Claude Desktop). Source: `~/PX4-Autopilot`, lib CP: `src/lib/collision_prevention`.
- Phần cứng: Pixhawk 6X. Build firmware bằng target `px4_fmu-v6x_cpstop` (bản gọn, xem "Trạng thái kiểm chứng"); `px4_fmu-v6x_default` gần đầy flash.

## 2. Nhánh

| Nhánh | Ghi chú |
|---|---|
| `feature/cp-stop-only` | **Nhánh làm việc hiện tại.** = `cp-lidar-optimization` bỏ toàn bộ VFH (thư viện, script, tài liệu, tham số `CP_AUTO_MODE` / `CP_VFH_MAX_VEL` / `CP_VFH_STOP_DIST`, `getObstacleMapBodyFrame()`). Không đổi hành vi dừng. |
| `feature/cp-lidar-optimization` | Có xử lý cảm biến tốt hơn (min-pooling, kiểm tra increment, bù nghiêng) nhưng còn lẫn code VFH. Giữ nguyên làm bản lưu. |
| `feature/collision-prevention-auto` | Nhánh sạch cũ (7404d59), chưa có phần xử lý LiDAR tối ưu. |

Quy tắc: không sửa code upstream ngoài các điểm "móc" (hook) tối thiểu. Mọi logic mới đặt trong thư mục riêng.

## 3. Hiện trạng code (so với PX4 v1.17.0)

> **Từ 26/11/2026 logic Auto đã chuyển sang `src/lib/collision_stop` (xem `docs/collision_stop_module.md`).** `FlightTaskAuto` chỉ còn hook (~25 dòng); các cờ / hàm `_updateCollisionPreventionConstraints()` mô tả dưới đây là lịch sử. `CollisionPrevention` còn là lớp nhập dữ liệu (dùng `SensorFusion`) và CP Manual của upstream.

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

### Luồng Manual stop (mô tả của người dùng, review code 18/11/2026; chi tiết ở mục 5 của báo cáo tổng hợp)

Đọc accel setpoint từ stick. Nếu CP active thì đọc các bin (bin có giá trị = có vật cản):

1. **Xoay setpoint sang body frame** để khớp với các bin.
2. **Guide** (`CP_GUIDE_ANG`): khi user muốn trượt qua vật cản (vd. lệch 30°), xét 13 bin; cost mỗi bin = trung bình 3 bin kề, dựa trên độ lệch so với hướng mong muốn, khoảng cách trung bình và khoảng cách của chính bin. Chỉ đổi bin nếu cost tốt hơn. Sau đó tách setpoint thành thành phần hướng về vật cản và thành phần ngang, scale từng phần ra hướng cuối. (Đây là guide gốc của upstream, **không phải VFH**.)
3. **Stopping accel**: tính accel dừng cho mọi bin, lấy max. Accel cuối = setpoint đã guide trừ stopping accel dọc theo hướng của nó.

Xử lý sensor: mỗi khi có dữ liệu mới, đưa vào bin nếu thỏa điều kiện (`_enterData()`).
Điểm yếu chính (theo báo cáo): khi thả stick chỉ còn drag của Position mode, CP không chủ động phanh.

## 4. Lỗi và rủi ro đã biết

> Trạng thái mới nhất của từng lỗi: `docs/cp_issue_status.md`. Ngày 26/11/2026 đã sửa 1, 4, 5 (Auto), 8, 9, 13 và A9–A11; 6 giảm nhẹ. Danh sách dưới giữ để tra lịch sử.

1. **Latch `_collision_braking_active` không xả** khi `safe_velocity.valid`. Chỉ xả trong nhánh `!valid` (sau 1 s) hoặc `activate()`. Hậu quả: gửi POSCTL nhầm khi xe chậm lại mà không có vật cản chặn.
2. ~~Nhánh **mất dữ liệu không reset latch**.~~ **Đã sửa 20/11/2026**: reset toàn bộ latch/timer/yêu cầu Hold mỗi khi `nav_state` đổi (`_resetCollisionStop()`). Mission/Hold/RTL dùng chung `FlightTaskIndex::Auto` nên `activate()` không chạy khi chuyển qua nhau.
3. ~~`_collision_posctl_requested = true` ngay cả khi lệnh POSCTL bị từ chối.~~ **Đã sửa 20/11/2026**: sau khi dừng / mất dữ liệu > 1 s, CP xin **Hold** (không cần RC) thay vì POSCTL, chờ `vehicle_command_ack`; bị từ chối hoặc không có ack thì gửi lại mỗi 1 s, tối đa 3 lần; thất bại thì báo critical và ép vận tốc 0 trong Mission. Đã thấy ACCEPTED trong SITL; **nhánh gửi lại / thất bại chưa được kiểm chứng trong SITL**.
4. **Bin gần vuông góc** bị coi là nguy hiểm (chỉ bỏ khi `travel_projection ≤ ε`; chia cho cos nhỏ ra vận tốc rất thấp, bin sát bên hông làm `critical`). Dự kiến: chỉ xét nón ±45° quanh hướng bay, cộng hành lang ngang `CP_PATH_W` (~0,5–1,0 m).
5. Bin **≤ `min_distance` bị bỏ qua** (`continue`), đáng lẽ phải coi là `critical`.
6. Hướng bay lấy từ setpoint/waypoint, không phải hướng trôi thực tế.
7. Auto **không kiểm tra vùng UNKNOWN** theo hướng bay.
8. **Gia tốc nhảy bậc** 1,73 → 5,66 m/s²: `safe_velocity` luôn tính theo `brake_accel_xy`, nhưng smoother chỉ được dùng gia tốc đó sau khi `braking_required` bật.
9. `vel_comp_accel = INFINITY` (CollisionPrevention.cpp ~dòng 279) nhân 0 ra NaN.
10. Nhánh BODY_FRD trên nhánh sạch: vòng `j < 360/increment` không chặn 72 (đọc tràn nếu increment < 5), ghi kiểu "người sau thắng" thay vì lấy min. (Có thể đã được xử lý trong phần LiDAR tối ưu — cần kiểm tra.)
11. **Tia nghiêng chạm sàn/trần** (phần bù nghiêng từ `cp-lidar-optimization`): phép chiếu ngang biến thành vật cản giả. Cần kiểm tra trong SITL (tăng tốc rồi phanh trên nền phẳng).
13. **Báo "distance sensor data lost" giả khi vào lại Auto** (thấy trong SITL 20/11/2026, log `02_04_17.ulg`: cảnh báo 20 ms sau "Executing Mission", LiDAR thô không hề gián đoạn). Đổi mode tạo lại `FlightTaskAuto` → `CollisionPrevention` mới, map rỗng; `SubscriptionData` đã `copy()` bản tin cuối trong constructor nên `update()` trả false tới bản tin LiDAR kế tiếp (~33 ms) → 1–2 chu kỳ `!obstacleDataPresent()` → ép vận tốc 0 + cảnh báo. Không tới mức Hold (cần 1 s). `obstacle_distance_fused` cũng bị publish vài bản timestamp 0. Hướng sửa (để sau): khi CP mới khởi tạo, nạp ngay bản tin `obstacle_distance` hiện có nếu còn tươi, hoặc cho một khoảng ân hạn ngắn trước khi coi là mất dữ liệu.
    - Cùng log, lúc 98,20 s UAV tự chuyển sang POSCTL: chưa rõ là dừng đúng trước vật cản hay do lỗi 1 (latch). Cần kiểm tra khoảng cách tới vật cản tại thời điểm đó.
12. GZBridge: chưa bảo vệ `step ≤ 0`, NaN chưa xử lý, sai lệch tâm bin ~3° với scan 360° (chưa kiểm chứng).

## 5. Quy ước dữ liệu `obstacle_distance`

- `0` = vật cản quá gần; `max_distance + 1` = trống; `UINT16_MAX` = không biết. Đơn vị cm.
- Dùng `BODY_FRD`, `angle_offset = 0`, `increment = 5`, 72 bin.
- Không đưa **không-biết** vào bản đồ dưới dạng "trống". Bin chỉ thành unknown khi hết hạn **250 ms** (`collision_stop::kRangeStreamTimeoutUs`, upstream 500 ms; đổi 27/11/2026). Cần LiDAR ≥ ~10 Hz.
- Không publish cùng một LiDAR qua cả `distance_sensor` và `obstacle_distance`.
- Mã hóa mong muốn ở lớp xử lý cảm biến: tia +inf hoặc ≥ max → trống; −inf hoặc < min → 0; NaN → unknown; còn lại → số đo.

## 6. Kiến trúc (đã làm 26/11/2026, bước 1–5; bước 6 Manual chưa)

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

- 2026-11-20: `make px4_fmu-v6x_default` build sạch OK trên `feature/cp-stop-only` (exit 0, chỉ 1 warning Kconfig `ARCH_CHIP_UNSET` có sẵn từ upstream). **FLASH đã dùng 99,88 % (1963784 / 1966080 B, còn ~2,2 KB)** → thêm code (vd. `collision_stop`) cho 6X có thể tràn flash, cần bỏ bớt module trong `boards/px4/fmu-v6x/default.px4board`.
  - Đã thêm biến thể `boards/px4/fmu-v6x/cpstop.px4board` (bỏ FW/VTOL/airspeed, camera, MSP OSD, landing target). `make px4_fmu-v6x_cpstop` build OK, **FLASH 91,82 % (1805244 B, còn ~157 KB)**. Dùng target này cho 6X.
  - Trong sandbox của Claude Code, CMake không ghi được `.vscode/launch.json` → phải chạy build ngoài sandbox.
- 2026-11-20: thêm mô phỏng LiDAR 360° trong `Tools/simulation/cp_stop/` (model `lidar_2d_360`, `x500_lidar_2d_360`, world `cp_obstacle_course` = `vfh_obstacle_course` cũ, giữ nguyên hình học). Model mặc định `x500_lidar_2d` chỉ quét 270° (±135°), mù 90° phía sau.
  - File nằm ngoài submodule; `Tools/simulation/cp_stop/install.sh` tạo symlink vào `Tools/simulation/gz/{models,worlds}` (chạy lại sau mỗi lần update submodule, rồi reconfigure cmake).
  - Hook upstream: airframe mới `4250_gz_x500_lidar_2d_360` + 1 dòng trong `ROMFS/.../airframes/CMakeLists.txt`.
  - Đã chạy headless `PX4_GZ_MODEL_POSE="13,0,0.2,0,0,0" HEADLESS=1 make px4_sitl gz_x500_lidar_2d_360_cp_obstacle_course` (ngoài sandbox): `obstacle_distance` đủ 72 bin, không bin unknown, `angle_offset = -180`; bin sau thấy khối ở 1,61 m, bin trước thấy tường ở 18,37 m — khớp hình học.
- 2026-11-20: **debug theo pha**.
  - Topic mới `collision_stop_status` (`msg/CollisionStopStatus.msg`): FlightTaskAuto publish mỗi chu kỳ (~50 Hz) trạng thái P3 (state, lý do inactive, kết quả `calculateSafeVelocity`, giới hạn đưa cho smoother, 3 latch, số lần xin POSCTL/Hold). Logger ghi mọi mẫu. Hook: 1 dòng `msg/CMakeLists.txt`, 1 dòng `logged_topics.cpp`, FlightTaskAuto chỉ **thêm** dòng (không đổi điều khiển).
  - Tool HTML: `python3 Tools/simulation/cp_stop/report/cp_flight_report.py --latest 1 --out-dir Tools/simulation/cp_stop/report/out` (hoặc truyền file `.ulg`; `--spawn x,y` nếu dùng `PX4_GZ_MODEL_POSE`; `--world` nếu không phải `cp_obstacle_course`). Một file HTML tự chứa, không cần mạng: bảng sự kiện bấm được, 3D world + quỹ đạo + điểm LiDAR, panel P1–P5.
  - `make tests TESTFILTER=CollisionPrevention`: 31/31 pass; `unit-ObstacleMath` 7/7 pass.
  - SITL Auto bay thẳng vào `single_block` (CP_DIST 2, cruise 4 m/s, pymavlink): dừng cách khối ~2,0–2,7 m. **Xác nhận lỗi A5**: CP xin POSCTL → `TEMPORARILY_REJECTED` (không có RC), UAV đứng yên giữa mission. Mất LiDAR 3 s (`SIM_GZ_LIDAR_F`): bắt được gap, CP xin Hold (ACCEPTED), sau đó latch vẫn bật khi đang Hold (A6/A7).
  - Điểm LiDAR "ma" không nằm trên vật cản nào (~11 % số điểm, 4–30 m) xuất hiện khi UAV nghiêng (tilt trung vị 3,9° so với 0,2° toàn chuyến) → nhiều khả năng tia chạm đất (D6). Chưa đủ gần để gây dừng ở 2,5 m, cần kiểm tra khi bay thấp / phanh mạnh.
- 2026-11-20 (sau sửa lỗi 2, 3): build OK, 31/31 test pass. SITL: bay vào khối → Hold ACCEPTED ngay lần 1 (không RC); quay lại Mission → CP phanh lại và xin Hold lần nữa (latch đã được reset); mất LiDAR 3 s → NO_DATA → Hold ACCEPTED sau 1 s. Báo cáo: `Tools/simulation/cp_stop/report/out/`.
- 2026-11-20: tham số mới **`CP_RANGE`** (mặc định 10 m, 3–30 m): bin có số đo thật xa hơn CP_RANGE được coi là trống (Manual + Auto), lọc trong `_updateObstacleData()`; `obstacle_distance` vẫn giữ tầm 30 m. 33/33 test pass (thêm 2 test CP_RANGE). Với CP_DIST 2 m, `MPC_JERK_AUTO` 4: tốc độ còn dừng kịp ≈ 2,3 m/s (10 m, phanh 30°) — góc phanh lớn cho tốc độ an toàn **thấp hơn** vì `computeMaxSpeedFromDistance` trừ thời gian tăng gia tốc theo jerk (liên quan A8).
- World `cp_obstacle_course.sdf` làm lại (bản cũ: `~/vfh_obstacle_course.sdf`): vật cản cao 20 m, 3 làn (A: y=0, B: y=30, C: chéo 45°), thêm `low_block` (3 m) và `side_wall` (cách làn 1,5 m), không có gì trong 15 m quanh gốc.
- Kịch bản tự động: `Tools/simulation/cp_stop/scenarios/run_scenarios.sh [M1:5:2 ...]` (MISSION:ALT:SPEED, mặc định M1–M8) → mỗi mission một SITL mới, báo cáo `Tools/simulation/cp_stop/report/out/<ngày>/<mission>_alt<A>_v<S>.html`. Script tự đặt rồi trả lại CP_DIST/CP_RANGE/CP_AUTO_EN/MPC_XY_CRUISE.
- Kết quả chạy M1–M8 (20/11/2026, CP_DIST 2, CP_RANGE 10, cruise 2 m/s trừ khi ghi khác), báo cáo trong `report/out/2026-11-20/`:
  - M1 (5 m) / M2 (10 m) / M8: phanh từ ~8,8 m, dừng cách khối ~2,6 m, Hold ACCEPTED lần 1; M8 quay lại Mission → phanh và Hold lại (OK). Mất ~7,4 s để dừng từ 2 m/s (A8).
  - M3 5 m/s: dừng được từ 5,09 m/s trong 3,8 s, cách tường 2,52 m, không critical (gia tốc thực tối đa 3,8 m/s²) — bảng tốc độ an toàn lý thuyết (2,3 m/s) là bảo thủ. **Nhưng** lúc bay ngang qua `single_block` cách ~8 m (không nằm trên đường bay) CP vẫn BRAKING, tốc độ 4,97 → 3,48 m/s (A3/A4: bin lệch hướng vẫn bị xét).
  - M4 (chéo 45°): dừng cách tường ~2,5 m (OK).
  - M5: **dừng sai** ở đầu `side_wall` (E=48), dù đường bay cách tường 1,5 m — xác nhận A3.
  - M6: bay qua `low_block` (3 m) ở 5 m không phanh (OK); cú phanh ở E=41,6 do góc `side_wall` phía trước, đã rút điểm cuối M6 về E=38.
  - M7: tắt LiDAR 3 s → NO_DATA → Hold sau ~2 s (OK).
  - Điểm LiDAR "ma" ≤ 10 m: 0,5–6 % số điểm, không gây critical ở 5 m hay 10 m (D6 chưa thấy ảnh hưởng ở các kịch bản này).
- Báo cáo HTML có thêm **pha bay** (chỉ trong báo cáo, không đổi firmware): GROUND (land detector báo đã đáp) / LOW (chưa đáp nhưng cao < 0,5 m so với điểm cất cánh) / AIR (≥ 0,5 m). Dải màu dưới mỗi đồ thị, sự kiện chuyển pha, thẻ "Lên ≥ 0,5 m / xuống", điểm LiDAR quét khi < 0,5 m tô xám và mặc định ẩn trong 3D. Giá trị ~6 m lúc 18,2–18,4 s ở M1 rơi đúng vào pha LOW (15,3–19,2 s): tia chạm đất khi UAV chúi ~3° lúc rời đất (LiDAR cao ~0,30 m).
- Chưa chạy kịch bản Manual.
- `feature/cp-stop-only` (7c02383): chỉ xóa code VFH, chưa build lại.
- 2026-11-22/25: đo phanh x500 SITL (`Tools/simulation/cp_stop/calibration/run_calibration.sh ACC:SPEED[:JERK]`, CP tắt, Hold từ vận tốc ổn định). Trễ 0,08–0,35 s, a đỉnh ≤ 5,1 m/s², jerk 4→8 rút quãng dừng ~22 %, nghiêng +4°. **Scope chốt: R 10 m, CP_DIST 2 m, nghiêng ≤ 15° → v_scope 4 m/s.** Chi tiết: `docs/cp_scope_profiles.md`.
- 2026-11-25: **lỗi script kịch bản**: `set_param` gửi tham số INT32 như float → PX4 nhận 1 thành 1065353216 (đã làm hỏng `COM_RC_IN_MODE`, `NAV_DLL_ACT` trong `parameters.bson` của SITL; đã sửa về 1 và 2, script đã mã hóa đúng). Kết quả cũ vẫn đúng (`CP_AUTO_EN`, `SIM_GZ_LIDAR_F` chỉ cần ≠ 0). Hover thật x500 có LiDAR = 0,805 (không phải 0,70).
- 2026-11-25: kiểm chứng scope 4 m/s (`SCENARIO_ARGS="--cp-brake-angle 15" run_scenarios.sh M1:5:4 ...`): mọi lần dừng trước vật cản đều ≥ 2,23 m (tâm UAV), nghiêng ≤ 15°, không CRITICAL; bay 2,5 m không vật cản giả. M5 vẫn dừng sai (A3). Bảng chi tiết trong `docs/cp_scope_profiles.md`. `scenarios/summarize_run.py` in tóm tắt JSON sau mỗi chuyến.
- Kịch bản Manual: `run_scenarios.sh MP:5:4` (đẩy stick tới khi dừng) / `MR:5:4:6` (thả stick ở 6 m). **Cần tắt QGroundControl**: QGC gửi stick 0 qua cổng GCS chính và PX4 ưu tiên nguồn đó.
- 2026-11-26: **chạy Manual lần đầu** (Position mode, CP gốc upstream, CP_DIST 2, CP_RANGE 10, bay 5 m vào `single_block`). Script `run_manual.py` bù expo 0,6 + `MAN_DEADZONE` của stick và lái theo yaw (bám đường N = 0). Báo cáo trong `report/out/2026-11-26/`, log `scenarios/manual_v1.out`, `manual_guide0.out`.
  - Giảm tốc bắt đầu ~9 m (đúng CP_RANGE). Với `CP_GUIDE_ANG` 30 (mặc định): đẩy stick liên tục thì UAV **trượt sang bên và vòng qua khối** (2 m/s: đứng ~3,7 m rồi trượt; 4 m/s: còn 1,1 m/s ở 3 m, gần nhất 2,62 m) — trái mục tiêu stop-only.
  - `CP_GUIDE_ANG` 0: dừng hẳn. 2 m/s → 3,58 m (nghiêng 3,7°); 4 m/s → gần nhất 2,04 m rồi lùi về 2,73 m (nghiêng 9,3°).
  - Thả stick (M2): ở 6 m (đang 2,9 m/s) dừng 3,80 m; ở 3 m (đã chậm còn 0,38 m/s) dừng 2,99 m. CP đã hạ tốc trước khi thả nên drag là đủ — M2 chưa gây nguy hiểm trong cấu hình này.
  - Đề xuất (chưa làm): đặt `CP_GUIDE_ANG` 0 cho stop-only; Manual dừng xa (~3,6 m) hơn Auto (~2,5 m) với CP_DIST 2.
- 2026-11-26: **tách thư viện `collision_stop`** (core thuần C++ + adapter `CollisionStopAuto`, `CollisionPrevention` dùng `SensorFusion`). Bước 1 giữ nguyên hành vi: SITL M1/M3/M5/M7/M8 4 m/s khớp mốc 25/11 trong ±0,1 m. Bước 2 sửa lỗi (A1, A3, A4, A8–A11, A12 giảm nhẹ, #9, #13), tham số mới `CP_PATH_W` 0,8 m, `CP_BRAKE_ANGLE` mặc định 15°, xóa `CP_AUTO_DIST`, airframe 4250 đặt `CP_GUIDE_ANG` 0.
  - Test: 33 (CollisionPrevention) + 16 (StopLimiter) + 11 (BrakeStateMachine) + 7 (ObstacleMath) pass. Lệnh: `make tests TESTFILTER=CollisionPrevention` rồi `cd build/px4_sitl_test && ctest -R "CollisionPrevention|StopLimiter|BrakeStateMachine|ObstacleMath"`.
  - Build: `px4_sitl_default` OK, `px4_fmu-v6x_cpstop` OK.
  - SITL Manual (`scenarios/fix_manual.out`, `CP_GUIDE_ANG` 0 từ airframe): đẩy stick 4 m/s dừng 2,58 m (gần nhất 2,04 m), thả stick ở 6 m dừng 3,76 m. Flash 6X 92,02 %.
  - SITL Auto 4 m/s sau sửa (`scenarios/fix_v4.out`, so bằng `scenarios/compare_runs.py auto_v4.out fix_v4.out`): dừng trước vật cản 2,50–2,68 m, nghiêng ≤ 15°, không CRITICAL; **M5 bay hết dọc `side_wall` không phanh** (A3 hết); M3 không còn giảm tốc khi qua khối cách 8 m; không còn cảnh báo mất dữ liệu giả khi vào lại Mission (#13).
- 2026-11-26 (review): đổi tên theo chuẩn PX4 (`kConstant`, namespace `sensor_fusion` / `stop_limiter`), astyle sạch; sửa R1 (Hold bị từ chối gửi lại mãi sau khi latch nhả), R2/R3 (`min_distance` chưa có → 655 m), R4 (timestamp cảm biến đi trước FC). Test CP: 100 pass (33 + 14 SensorFusion mới + 26 + 20 + 7); toàn bộ `make tests` 150/151 (antlr4 placeholder). Kịch bản SITL mới M9 (lệch 0,6 m → dừng) / M10 (lệch 1,1 m → đi qua) đều đúng; M1/M5/M8 vẫn đúng (`scenarios/review_v4.out`).
- 2026-11-23: Gazebo được nâng lên 13.7.0 → phải `cmake .` + `ninja px4` lại trong `build/px4_sitl_default` (lỗi thiếu `libgz-transport13.so.13.6.0`).
- 2026-11-26 (bản 2, dừng trong Mission): bỏ Hold / `CP_STOP_VEL`, thêm `CP_RESUME_T`, A13 (`unknown_ahead`). Test CP 103 pass (33 + 14 + 30 + 19 + 7). Build SITL + 6X OK (flash ~92,0 %). SITL (`scenarios/stopmission_v4.out`): M1/M8/M9 dừng 2,44–2,50 m, vẫn Mission, trôi khi đứng ≤ 0,15 m (M8 đứng 10 s); M5/M10 bay qua; M7 mất LiDAR → dừng, có dữ liệu lại 2 s → bay tiếp rồi dừng trước khối; M11 dời khối (gz `set_pose`) → bay tiếp đúng 2,0 s sau, hết mission; M12 waypoint cách khối 2,6 m → không dừng. Không có lần chuyển Hold nào trong Mission. Phát hiện: sau khi bay tiếp ở trạng thái Limiting, UAV **tăng tốc** bằng gia tốc phanh (A8) → nghiêng 17,5° (M7), chưa sửa. GZBridge ghi tia NaN/±inf thành trống nên SITL chưa tái hiện được A13 / vật cản quá gần.
- 2026-11-26 (A15): gia tốc phanh chỉ dùng khi đang giảm tốc (v_dọc ≥ v_an_toàn − 0,1, trễ 0,3 m/s). Lý do nghiêng 17,5°: `CP_BRAKE_ANGLE` chỉ giới hạn quỹ đạo của smoother, bộ điều khiển vận tốc cộng thêm ~3° khi UAV chậm hơn quỹ đạo. Test CP 106 pass (BrakeStateMachine 22). SITL `scenarios/a15_v4.out`: M7 nghiêng 14,6°, các lần dừng 2,42–2,62 m. **A16 mới**: M10 (cách mặt khối 1,0 m) giờ dừng 4/4 lần do lệch ngang tính theo tâm bin 5° (sai số tới d·sin 2,5°), sát ngưỡng `CP_PATH_W` 0,8 (`scenarios/a15_m10.out`). **27/11/2026: chấp nhận A16, giữ nguyên logic** (dừng thừa an toàn hơn; mép hành lang thực tế `CP_PATH_W` ± 0,1–0,3 m). M10 dừng hay đi qua đều chấp nhận.

- 2026-11-27 (chạy lại toàn bộ): CP gtest 5/5 nhóm, `make tests` 150/150, build SITL + 6X `cpstop` OK. SITL 25 kịch bản (`scenarios/full_1127.out`: M1–M12 ở 2 và 4 m/s, MP, MR) đều đúng kỳ vọng: dừng trước vật cản 2,32–2,61 m (tâm UAV), trôi khi đứng ≤ 0,23 m, nghiêng ≤ 15,2°, không CRITICAL, không lần nào dừng-đi lặp lại (mỗi lần chỉ 1 stop, trừ M7 = 2 như dự kiến), không Hold giữa mission; M5/M6/M12 bay hết, M11 bay tiếp 2,3 s sau khi dời khối; M10 dừng (A16, chấp nhận). Manual: MP gần nhất 2,05 m / dừng 2,62 m, MR dừng 3,79 m. Rà soát code không thấy lỗi cần sửa; ghi nhận: mất LiDAR ở 4 m/s → phát hiện sau 500 ms + quãng phanh ≈ 4,9 m, tổng ~7 m từ lúc mất (dư ~1 m so với CP_RANGE − CP_DIST = 8 m, vượt 4 m/s sẽ thiếu); hành lang kéo dài qua waypoint; vật cản tĩnh / mất cảm biến vĩnh viễn → đứng mãi. Giải thích source: `docs/collision_stop_source_guide.md`.
- 2026-11-27 (timeout 250 ms): `kRangeStreamTimeoutUs` 500 → 250 ms (bin hết hạn + map hết tươi, Manual và Auto). Sửa 2 test upstream `testPurgeOldData` / `testNoRangeData` để tính theo hằng thay vì gắn 500 ms. CP gtest 5/5, `make tests` 150/150, build SITL + 6X OK (flash 92,01 %). SITL `scenarios/tout250.out`: M7 4 m/s phát hiện mất LiDAR sau 252 ms (trước 504 ms), tổng quãng từ lúc mất tới khi dừng 5,45 m (trước 6,45 m); M7 2 m/s, M1, M8, M5 vẫn đúng, không dừng giả. Chấp nhận: hành lang qua waypoint (thà dừng nhầm), kẹt vì vật cản tĩnh / mất cảm biến giao cho người lái hoặc failsafe (RTL / Hold không có CP Auto).
- 2026-11-27 (kiểm chứng phần còn thiếu, `docs/cp_issue_status.md` mục 10): sửa **M1** (Manual phanh trên tia ≤ tầm tối thiểu, bỏ qua bin unknown); GZBridge mã hóa −inf/< min → 0, NaN → unknown, thêm `SIM_GZ_LIDAR_F` = 2 (±30° phía trước unknown) và `SIM_GZ_LIDAR_MIN`; kịch bản mới M13–M17 (Auto: vùng mù, khối tiến lại, vật cản đột ngột, gió ngang qua `ApplyLinkWrench`) và MS/MSR/ML/MU/MC (Manual). `make tests` 150/150, build SITL + 6X OK. Kết quả: A13, A12 (gió 2 N), M14, M1 đúng; **lỗi mới M10** (Manual mất dữ liệu / unknown khi giữ stick → trượt ~8 m từ 3,7 m/s) và **A20** (vật cản hiện ra trong quãng dừng ở 4 m/s → dừng 0,86 m rồi trôi EKF chạm khối). M2 (thả stick + vật cản đột ngột): quãng dừng ~3,6 m, không chạm ở ≥ 5 m.
