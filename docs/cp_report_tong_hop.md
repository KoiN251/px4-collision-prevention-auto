# Báo cáo tổng hợp PX4 Collision Prevention — Xử lý dữ liệu, Manual, Auto

Nov 19, 2026 · @nhut

## Tóm tắt

Báo cáo phân tích lớp Collision Prevention (CP) trên PX4 v1.17.0 theo hướng **chỉ dừng trước vật cản**, gồm ba khối: xử lý dữ liệu cảm biến, CP Manual (Position) và CP Auto (Mission). Với mỗi khối, báo cáo mô tả luồng xử lý và điều kiện hoạt động theo mã nguồn hiện tại, giữ nguyên các khuyết điểm đã xác định, sau đó đưa ra phương án sửa đổi.

Trong giai đoạn hiện tại, dữ liệu đầu vào là LiDAR 2D mô phỏng trong Gazebo. **Kết quả của khối xử lý dữ liệu hiện có được chấp nhận cho giai đoạn mô phỏng**; các biện pháp cho dữ liệu thực tế (vùng chết của thân UAV, nhiễu mặt đất, nhiễu cảm biến, nhiều nguồn dữ liệu) được trình bày dưới dạng đề xuất ở mục 4.

Các kết luận chính:

| Khối | Nhận định | Đề xuất chính |
|---|---|---|
| Xử lý dữ liệu | Đủ dùng cho mô phỏng; chưa xử lý vùng chết của thân, mặt đất giả và nhiễu theo thời gian | Kiến trúc nhiều lớp theo trạng thái tia; lọc bất đối xứng "nhận nhanh, nhả chậm" |
| Manual | Bảo vệ khi stick còn đẩy về vật cản; khi thả stick chỉ còn drag của Position mode, CP không phanh | Nhánh chỉ phanh khi thả stick; phanh tối đa trong vùng CP_DIST; giới hạn nghiêng theo hướng vận tốc |
| Auto | Dừng đúng khi gặp vật cản; các cờ trạng thái sau khi dừng có thể kẹt và gửi lệnh đổi mode nhầm | Máy trạng thái dừng → Hold; chọn bin theo nón + hành lang; ramp góc phanh theo khoảng cách |

Mọi nhận định mới trong báo cáo được rút ra từ phân tích mã nguồn và tính toán; các đề xuất chưa được kiểm chứng bằng SITL hoặc bay thử.

## 1. Tổng quan

Collision Prevention (CP) trong dự án này có một nhiệm vụ duy nhất: **UAV giảm tốc và dừng trước vật cản**, ở cả Manual (Position) và Auto (Mission). CP không né, không tự đổi hướng bay, không lập đường đi mới. Báo cáo này gộp hai báo cáo trước (CP Manual, 17/09/2026 và CP Auto, 13/09/2026), đối chiếu lại với source hiện tại và bổ sung các phân tích mới.

**Cơ sở mã nguồn:** PX4 v1.17.0, repo KoiN251/px4-collision-prevention-auto, nhánh đang checkout trên máy phát triển là feature/cp-stop-only. Số dòng code trong báo cáo lấy từ nhánh này.

**Trạng thái kiểm chứng:** các nhận xét về lỗi và đề xuất trong báo cáo được rút ra từ việc đọc code. Phần test đã chạy trước đây (27 functional test CP, 6 unit test ObstacleMath, mô phỏng Gazebo gz_x500_lidar_2d) là theo báo cáo cũ; các đề xuất mới **chưa** được build, test hay bay thử.

### 1.1 Mục tiêu và phạm vi

| Chế độ | Hành vi mong muốn | Ghi chú |
|---|---|---|
| Manual (Position) | Giảm gia tốc hướng về vật cản, phanh khi vận tốc vượt khả năng dừng | Giữ CP gốc của PX4 |
| Auto (Mission, Loiter) | Giới hạn vận tốc, phanh, dừng, sau đó chuyển Hold | Phần mở rộng của dự án |
| Mất dữ liệu cảm biến | Dừng, cảnh báo, chuyển Hold | Manual sau 5 s, Auto sau 1 s |
| RTL | CP không can thiệp | RTL chỉ do người dùng kích hoạt, không tự kích hoạt |
| Né vật cản (VFH) | Không làm | src/lib/vfh_avoidance/ là code thừa, không phát triển tiếp |

### 1.2 Vị trí của CP trong kiến trúc PX4

CP là **bộ lọc an toàn trên setpoint** ở tầng Flight Task, trước khi trajectory_setpoint đi xuống mc_pos_control. Các tầng dưới (mc_pos_control, mc_att_control, mc_rate_control, control_allocator, EKF2) không bị sửa. CP không tính lực đẩy hay góc nghiêng trực tiếp; góc nghiêng cuối cùng vẫn bị MPC_TILTMAX_AIR chặn trong mc_pos_control.

CP có ba khối, mỗi khối là một phần lớn của báo cáo:

- **Xử lý dữ liệu cảm biến** (Phần 1): gộp distance_sensor và obstacle_distance thành bản đồ 72 bin quanh thân máy.

- **CP Manual** (Phần 2): sửa vector gia tốc sinh ra từ stick trong StickAccelerationXY.

- **CP Auto** (Phần 3): tính vận tốc an toàn, giới hạn PositionSmoothing trong FlightTaskAuto.

![](cp_report_media/image1.png)

kiến trúc tổng thể · hai đường Manual và Auto

Hai đường Manual và Auto dùng chung bản đồ 72 bin; CP chỉ sửa setpoint trước khi nó tới mc_pos_control, và Auto còn gửi lệnh đổi mode qua Commander.

## 2. Cấu trúc source và tham số

So với PX4 v1.17.0, logic CP nằm trong một thư viện và một flight task; StickAccelerationXY (Manual) là code upstream, chỉ gọi sang CP.

### 2.1 Các file và hàm quyết định flow

| File | Hàm | Dòng | Vai trò |
|---|---|---|---|
| src/lib/collision_prevention/CollisionPrevention.cpp | update() | 101–117 | Cập nhật attitude, bản đồ, trạng thái dữ liệu |
| ″ | _updateObstacleMap() | 202–253 | Đọc cảm biến, ghi vào bin |
| ″ | _addObstacleSensorData() | 331–532 | LiDAR quét (obstacle_distance) → bin |
| ″ | _addDistanceSensorData() | 595–633 | Cảm biến đơn (distance_sensor) → bin |
| ″ | _enterData() | 534–564 | Luật ưu tiên khi ghi vào bin |
| ″ | _updateObstacleData() | 255–283 | Hết hạn bin, _obstacle_data_present, vật cản gần nhất |
| ″ | modifySetpoint() | 84–99 | Cửa vào của Manual |
| ″ | _calculateConstrainedSetpoint() | 285–328 | Flow Manual |
| ″ | _transformSetpoint(), _adaptSetpointDirection() | 583–678 | Xoay setpoint về bin, guide |
| ″ | _constrainAccelerationSetpoint(), _getScale() | 698–733 | Tách và scale thành phần |
| ″ | _getVelocityCompensationAcceleration() | 735–783 | Gia tốc phanh Manual |
| ″ | calculateSafeVelocity() | 130–201 | Vận tốc an toàn cho Auto |
| src/lib/collision_prevention/ObstacleMath.cpp | project_ray_on_horizontal_plane() | 57–81 | Chiếu tia nghiêng về mặt phẳng ngang |
| src/modules/flight_mode_manager/tasks/Utility/StickAccelerationXY.cpp | generateSetpoints() | 115–141 | Gọi CP, sau đó drag, jerk, tilt |
| src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp | update() | 180–192 | Gọi CP trước PositionSmoothing |
| ″ | _updateTrajConstraints() | 787–799 | Đặt lại giới hạn mission mỗi chu kỳ |
| ″ | _updateCollisionPreventionConstraints() | 859–983 | Flow Auto |
| src/modules/simulation/gz_bridge/GZBridge.cpp | laserScanCallback() | — | SIM_GZ_LIDAR_F giả lập mất LiDAR |

### 2.2 Tham số CP

| Tham số | Mặc định | Dùng ở | Ý nghĩa |
|---|---|---|---|
| CP_DIST | −1 m (test 2 m) | Manual + Auto | Khoảng cách cần giữ, tính từ cảm biến; > 0 mới bật CP |
| CP_DELAY | 0,4 s | Manual + Auto | Trễ cảm biến + bộ điều khiển |
| CP_GUIDE_ANG | 30° | Manual | Góc tìm hướng thay thế |
| CP_GO_NO_DATA | 0 | Manual | Cho đi vào vùng ngoài FOV hay không |
| CP_AUTO_EN | 0 | Auto | Bật CP cho Auto |
| CP_AUTO_DIST | 6 m | **Không dùng** | Định nghĩa trong params nhưng không có code đọc (xem 3.4) |
| CP_MAX_ANGLE | 10° | Auto | Nghiêng khi bay bình thường, = 1,73 m/s² |
| CP_BRAKE_ANGLE | 30° | Auto | Nghiêng khi phanh, = 5,66 m/s² |
| CP_STOP_VEL | 0,2 m/s | Auto | Ngưỡng xác nhận đã dừng |
| SIM_GZ_LIDAR_F | 0 | SITL | 1 = ngừng publish obstacle_distance |

### 2.3 Tham số PX4 ảnh hưởng tới CP

| Tham số | Mặc định | Ảnh hưởng |
|---|---|---|
| MPC_TILTMAX_AIR | 45° | Giới hạn nghiêng tuyệt đối cho Position và Auto |
| MPC_TILTMAX_LND | 12° | Chỉ trong ramp cất cánh, không phụ thuộc độ cao |
| MPC_MAN_TILT_MAX | 35° | Chỉ Stabilized/Altitude, CP không chạy ở các mode này |
| MPC_ACC_HOR | 3 m/s² (≈17°) | Gia tốc stick (tối đa 2×) và gia tốc phanh CP Manual dùng để tính |
| MPC_JERK_MAX | 8 m/s³ | Jerk trong CP Manual |
| MPC_JERK_AUTO | 4 m/s³ | Jerk trong CP Auto |
| MPC_XY_VEL_P_ACC | — | Hệ số P biến sai số vận tốc thành gia tốc phanh Manual |
| MPC_VEL_MANUAL | 10 m/s | Tốc độ tối đa Position, dùng trong _getScale() |
| MPC_XY_CRUISE / MPC_XY_VEL_MAX | 5 / 12 m/s | Tốc độ mission và trần vận tốc Auto |

Quy tắc nhất quán cần giữ: gia tốc CP dùng để tính quãng phanh phải nhỏ hơn khả năng phanh thật, tức MPC_ACC_HOR ≤ g·tan(MPC_TILTMAX_AIR) cho Manual và CP_BRAKE_ANGLE ≤ MPC_TILTMAX_AIR − biên cho Auto.

## 3. Phần 1 — Xử lý dữ liệu cảm biến

Mọi quyết định của CP đều đọc từ **một bản đồ 72 bin** trong body frame (_obstacle_map_body_frame). Mỗi chu kỳ, update() xoay attitude mới nhất, gộp dữ liệu từ mọi cảm biến vào bản đồ, xóa bin hết hạn, rồi publish obstacle_distance_fused. Cả Manual và Auto dùng chung bản đồ này.

### 3.1 Quy ước dữ liệu

| Giá trị bin (cm) | Ý nghĩa |
|---|---|
| 0 hoặc ≤ min_distance | Vật cản quá gần, dưới tầm đo tối thiểu |
| min_distance < d < max_distance | Số đo thật |
| ≥ max_distance (thường max + 1) | Trống trong tầm đo |
| UINT16_MAX (65535) | Không biết (chưa có dữ liệu hoặc hết hạn) |

Bản đồ có 72 bin, mỗi bin 5° (BIN_SIZE = 360/72). Bin i có **tâm** tại i·5° (0° là mũi UAV, tăng theo chiều kim đồng hồ) và phủ từ i·5 − 2,5° đến i·5 + 2,5°. Mỗi bin còn lưu ba mảng phụ: _data_timestamps[i], _data_maxranges[i] (tầm của cảm biến đã ghi bin) và _data_fov[i] (bin nằm trong FOV của ít nhất một cảm biến).

### 3.2 Nguồn 1: distance_sensor (cảm biến đơn)

Điều kiện nhận (dòng 210–212): dữ liệu mới hơn 500 ms **và** hướng cảm biến không phải lên hay xuống. CP đọc mọi instance qua SubscriptionMultiArray, nên nhiều cảm biến cùng đóng góp vào một bản đồ.

Cách xử lý trong _addDistanceSensorData():

- Kẹp số đo ở max_distance. Số đo −1 với signal_quality = 0 được coi là "trống" (= max_distance).

- **Bỏ số đo ≤ min_distance** — bin không được cập nhật.

- Tính dải bin phủ FOV ngang: round((yaw_sensor ± h_fov/2) / 5).

- Nếu là số đo thật (< max), chiếu về mặt phẳng ngang theo attitude.

- Với mỗi bin trong FOV: ghi nếu _enterData() cho phép.

// CollisionPrevention.cpp:606-631if (distance_reading > distance_sensor.min_distance) {    ...    for (int bin = lower_bound; bin <= upper_bound; ++bin) {        int wrapped_bin = ObstacleMath::wrap_bin(bin, BIN_COUNT);        if (_enterData(wrapped_bin, distance_sensor.max_distance, distance_reading)) {            _obstacle_map_body_frame.distances[wrapped_bin] = static_cast<uint16_t>(100.0f * distance_reading + 0.5f);            _data_timestamps[wrapped_bin] = _obstacle_map_body_frame.timestamp;            _data_maxranges[wrapped_bin] = sensor_range;            _data_fov[wrapped_bin] = 1;        }    }}

### 3.3 Nguồn 2: obstacle_distance (LiDAR quét)

Điều kiện nhận (dòng 231): message mới hơn 500 ms **và** increment > 0. Attitude dùng để chiếu phải lệch thời gian ≤ 100 ms so với scan; nếu không, CP truyền quaternion 0 để báo "không chiếu được" (dòng 240–247).

Nhánh BODY_FRD (dòng 379–524), nhánh mà dự án dùng:

- Kiểm tra increment hợp lệ và 360/increment là số nguyên ≤ 72. Không hợp lệ thì báo lỗi và bỏ cả scan.

- Với mỗi tia j khác UINT16_MAX: chiếu tâm, cạnh dưới, cạnh trên của tia lên mặt phẳng ngang bằng attitude đầy đủ (roll, pitch, yaw).

- Không chiếu được: giữ các giá trị đặc biệt (0, trống), bỏ số đo thật.

- Số đo thật được nhân với hệ số chiếu nhỏ nhất trong ba điểm (bảo thủ).

- Tia phủ bin nào thì đề cử giá trị cho bin đó; nhiều tia cùng một bin thì **lấy giá trị nhỏ nhất**, và "trống" không được đè lên vật cản (add_projected_candidate, dòng 403–416).

- Cuối cùng mỗi bin có ứng viên đi qua _enterData().

Nhánh LOCAL_NED/GLOBAL (dòng 338–377) là code cũ của upstream: kiểm tra chồng góc bằng bốn điều kiện, không chiếu nghiêng, tia sau ghi đè tia trước.

**Toán chiếu ngang.** Tia LiDAR nằm ngang trong body frame, r_b = (cos φ, sin φ, 0). Sau khi xoay bằng attitude q, r_w = q · r_b. Hệ số chiếu là độ dài phần ngang của tia:

d_{ngang} = d_{do} \cdot \left\| (r_{w,x},\ r_{w,y}) \right\| = d_{do} \cdot \cos e

với e là góc chúc (hoặc ngẩng) của tia. Vì cos e ≤ 1, khoảng cách ngang luôn **nhỏ hơn hoặc bằng** khoảng cách đo. Ví dụ tia đo 5 m, chúc 15°: 5 × cos 15° ≈ 4,83 m.

### 3.4 Luật ghi vào bin: _enterData()

Một số đo mới được ghi đè bin khi thỏa một trong bốn trường hợp (dòng 537–561):

| Số đo mới | Bin hiện tại | Điều kiện thêm | Ghi? |
|---|---|---|---|
| Trong tầm | Trong tầm | Tầm cảm biến mới ≤ tầm cảm biến cũ | Có |
| Trong tầm | Ngoài tầm (trống) | — | Có |
| Ngoài tầm | Ngoài tầm | Tầm mới ≥ tầm cũ | Có |
| Ngoài tầm | Trong tầm | Cùng tầm (cùng cảm biến) | Có |

Luật này chọn theo **trạng thái và tầm cảm biến**, không chọn theo khoảng cách nhỏ nhất. Hai cảm biến cùng tầm, cùng phủ một bin thì cảm biến xử lý sau thắng.

### 3.5 Hết hạn và trạng thái "có dữ liệu"

// CollisionPrevention.cpp:261-282if (getTime() - _data_timestamps[i] > RANGE_STREAM_TIMEOUT_US) {   // 500 ms    _obstacle_map_body_frame.distances[i] = UINT16_MAX;            // bin thành "không biết"}if (bin_distance < UINT16_MAX && (getTime() - _obstacle_map_body_frame.timestamp) < RANGE_STREAM_TIMEOUT_US) {    _obstacle_data_present = true;}if (bin_distance * 0.01f < _closest_dist) { _closest_dist = ...; _closest_dist_dir = bin_direction; }

- Một bin không được cập nhật quá 500 ms thì thành UINT16_MAX.

- _obstacle_data_present = true khi **chỉ cần một bin** khác UINT16_MAX và bản đồ còn mới. Cờ này quyết định Manual/Auto đi vào nhánh "có dữ liệu" hay "mất dữ liệu".

- _closest_dist và hướng của nó lấy trên **cả 72 bin**, kể cả bin 0.

![](cp_report_media/image2.png)

luồng xử lý dữ liệu · hai nguồn vào một bản đồ

Ô màu cảnh báo là nơi số đo bị bỏ; nhánh "≤ min_distance" chính là khuyết điểm D1 ở mục 4.

## 4. Khuyết điểm và đề xuất — Xử lý dữ liệu

Vấn đề lớn nhất của phần dữ liệu không nằm trong một dòng code mà trong **hai hiện tượng vật lý chưa được xử lý**: tia LiDAR chạm cánh quạt của chính UAV, và tia chạm mặt đất khi UAV nghiêng. Cả hai tạo vật cản giả ngay trong vùng phanh.

**Phạm vi áp dụng.** Trong giai đoạn mô phỏng với LiDAR 2D của Gazebo, kết quả của khối xử lý dữ liệu hiện tại được chấp nhận và không sửa đổi. Các khuyết điểm D1–D9 và đề xuất 1–5 dưới đây nhắm tới dữ liệu thực tế, sẽ được triển khai khi chuyển sang cảm biến thật hoặc dữ liệu từ máy tính nhúng.

### 4.1 Khuyết điểm hiện tại (giữ nguyên source)

| # | Khuyết điểm | Vị trí | Hậu quả |
|---|---|---|---|
| D1 | Số đo distance_sensor ≤ min_distance bị bỏ, không ghi 0 | _addDistanceSensorData() dòng 607 | Bin giữ giá trị xa cũ tới 500 ms, sau đó thành "không biết". UAV tin vật cản còn xa đúng lúc nó sát nhất |
| D2 | Bin ≤ min_distance bị bỏ qua ở các hàm tính toán phía sau | Xem 6.1 và 8.1 | Không phanh theo hướng vật cản quá gần |
| D3 | _enterData() chọn theo tầm cảm biến, không theo khoảng cách nhỏ nhất | Dòng 534–564 | Hai cảm biến cùng tầm chồng FOV: cảm biến sau thắng, có thể đè mất vật cản gần hơn |
| D4 | Nhánh LOCAL_NED/GLOBAL ghi đè kiểu "tia sau thắng", không chiếu nghiêng | Dòng 338–377 | Chỉ ảnh hưởng nếu sau này dùng frame này |
| D5 | Không có lọc thân UAV (cánh quạt, chân, anten) | Toàn bộ lớp dữ liệu | Tia chạm cánh quạt (< 0,5 m) thành vật cản. Nếu tránh bằng cách đặt min_distance = 2 m thì mọi vật cản thật 0,5–2 m bị bỏ (D2) |
| D6 | Không có lọc mặt đất khi nghiêng | _addObstacleSensorData() | Tia chúc xuống chạm đất, chiếu ngang thành vật cản giả (bảng 4.2) |
| D7 | _obstacle_data_present đúng chỉ với một bin | Dòng 273–276 | Mọi bin có dữ liệu đều ≤ min_distance thì Manual ra NaN (xem 6.1) |
| D8 | Attitude lệch > 100 ms thì bỏ toàn bộ số đo thật của scan | Dòng 240–247, 475–481 | Đúng về an toàn, nhưng attitude trễ kéo dài sẽ làm bin hết hạn |
| D9 | GZBridge chưa chặn step ≤ 0, NaN; tâm bin có thể lệch ~3° (chưa kiểm chứng) | GZBridge.cpp | Chỉ ảnh hưởng SITL |

### 4.2 Phân tích: mặt đất giả khi nghiêng (D6)

Tia nằm ngang trong body frame. Khi UAV chúc mũi góc θ ở độ cao h (độ cao của LiDAR), tia theo hướng nghiêng chạm đất tại:

d_{do} = \frac{h}{\sin\theta}, \qquad d_{ngang} = \frac{h}{\tan\theta}

Tia lệch góc φ khỏi hướng nghiêng chúc ít hơn: d = h / (sin θ · cos φ), nên mặt đất hiện lên như **một vòng cung vật cản giả** phía trước, gần nhất ở giữa.

| Góc nghiêng | h = 1 m (vào bản đồ) | h = 2 m | h = 3 m |
|---|---|---|---|
| 10° | 5,67 m | 11,3 m | 17,0 m |
| 15° | 3,73 m | 7,5 m | 11,2 m |
| 20° | 2,75 m | 5,5 m | 8,2 m |
| 30° | 1,73 m | 3,5 m | 5,2 m |

Với CP_DIST = 2 m, ở 1 m và nghiêng 15–20° mặt đất giả nằm trong vùng phanh. Khi tăng tốc, UAV chúc mũi, thấy mặt đất phía trước, CP phanh; khi phanh UAV ngửa ra sau, tia trước ngẩng lên, vật cản giả mất, UAV lại tăng tốc. Kết quả là **dao động**. Người dùng ArduPilot đã gặp đúng hiện tượng này khi bay thấp khoảng 1,5 m (thảo luận).

Khi phanh về phía trước, chỉ các tia **phía sau** chúc xuống; vì chỉ hướng đang tiến tới mới cần phanh, các tia này ít ảnh hưởng. Đây là cơ sở cho phương án lọc theo từng tia ở 4.4.

### 4.3 Đề xuất 1 — Tách hai ngưỡng và lọc thân UAV (D1, D2, D5)

Hai khái niệm đang bị lẫn: **tầm đo tối thiểu** (dưới mức này không tin số đo, khoảng 0,5 m = thân + cánh quạt) và **khoảng cách an toàn** CP_DIST (ví dụ 2 m). Tài liệu PX4 cũng lưu ý CP_DIST tính từ cảm biến, không tính từ mép cánh quạt (PX4 docs).

- **Phương án A (khuyến nghị):** gửi obstacle_distance.min_distance = 50 cm, giữ CP_DIST = 2 m. Số đo 0,5–2 m là số đo thật, đi vào nhánh stop_distance < 0 sẵn có: phanh tối đa và đẩy setpoint ngược lại. Không phải sửa thêm logic Manual.

- **Phương án B (không khuyến nghị):** kẹp số đo 0,5–2 m thành 2 m. Phanh vẫn xảy ra (stop_distance = 2 − 2 − delay < 0), nhưng _getScale() ra 0 thay vì âm nên setpoint chỉ bị chặn, không bị đẩy ra xa; vật cản 0,6 m và 1,9 m bị coi như nhau; _closest_dist báo sai; đổi CP_DIST phải đổi cả ngưỡng kẹp.

Lọc thân UAV, làm ở lớp driver hoặc node ROS 2 trước khi publish:

- **Theo bán kính:** bỏ điểm có r < R_thân. Nhóm MRS dùng R_uav = 0,395 m = khung 0,275 m + cánh quạt 0,12 m (arXiv 2302.01883). Nên đo thực tế và cộng 5–10 cm.

- **Theo góc (nên có):** cánh quạt chỉ che một số góc cố định. ArduPilot dùng PRXx_IGN_ANGx + PRXx_IGN_WIDx, tối đa 6 vùng (ArduPilot).

- **Gán trạng thái:** < 0,5 m trong vùng cánh quạt → bỏ; < 0,5 m ngoài vùng cánh quạt → ghi 0 (vật thật rất gần).

- **Lọc nhiễu do cánh quạt quay:** lấy min/median theo vài chu kỳ, hoặc lọc theo cường độ phản xạ như đội DARPA SubT (arXiv 2206.08185).

- Trong _addDistanceSensorData(): số đo ≤ min_distance ghi 0 thay vì bỏ (sửa D1).

Quy ước mã hóa mong muốn ở lớp cảm biến: tia +inf hoặc ≥ max → trống; −inf hoặc < min (ngoài vùng thân) → 0; NaN → không biết; còn lại → số đo. Không publish cùng một LiDAR qua cả hai topic.

### 4.4 Đề xuất 2 — Lọc mặt đất (D6)

| Phương án | Cách làm | Ưu | Nhược |
|---|---|---|---|
| A. Chặn theo nghiêng của UAV | Bỏ cả scan khi nghiêng > 15–20° | Đơn giản | Bỏ dữ liệu đúng lúc phanh mạnh (30°), sau 500 ms rơi vào nhánh mất dữ liệu; ở 1 m và 15° vẫn còn mặt đất giả ở 3,7 m |
| **B. Chặn theo góc chúc của từng tia** (khuyến nghị) | Bỏ tia có góc chúc xuống > ngưỡng, dùng r_w đã tính trong project_ray_on_horizontal_plane() | Khi phanh, tia phía trước ngẩng lên nên vẫn dùng được; không cần biết h | Khi tăng tốc mạnh, tia phía trước bị bỏ |
| C. So sánh với điểm chạm đất | d_ground = h / sin(e); số đo ≥ 0,9·d_ground → mặt đất, ghi "trống tới d_ground" | Giữ dữ liệu ở mọi góc nghiêng | Cần h chính xác (cảm biến đo xuống hoặc dist_bottom); sai 10 cm ở 0,3 m là sai 33% |

ArduPilot có PRX_IGN_GND, so sánh số đo với cảm biến đo xuống để nhận ra mặt đất, tương tự phương án C. Nên kết hợp B (luôn bật) với C (khi có h tin cậy), cộng giới hạn góc nghiêng khi tăng tốc (xem 6.2 và 8.3).

### 4.5 Đề xuất 3 — Chế độ bay thấp khi cất và hạ cánh

Ở sát đất, nghiêng 3–5° do gió đã đủ tạo mặt đất giả ở 3–6 m, và h khó đo đúng. ArduPilot giải quyết bằng ngưỡng độ cao AVOID_ALT_MIN/PRX_ALT_MIN (thảo luận). Đề xuất ba tham số mới: CP_LOW_ALT = 2 m, CP_LOW_RANGE = 3 m, CP_LOW_TILT = 5°.

Điều kiện để mặt đất giả nằm ngoài tầm cắt R:

h \ge R \cdot \tan\theta_{max} \quad\Rightarrow\quad R = 3\,\text{m}: \ \theta = 5^\circ \to h \ge 0{,}26\,\text{m}; \quad \theta = 10^\circ \to h \ge 0{,}53\,\text{m}

Vì vậy chọn 5° và tắt hẳn CP dưới khoảng 0,3 m.

nếu landed hoặc h < 0,3 m:    CP tắt (không chặn stick, không Hold)ngược lại nếu h < CP_LOW_ALT (chế độ thấp):    với mỗi tia:        góc chúc = asin(r_w.z)            // NED: z dương là xuống        góc chúc > CP_LOW_TILT  → bỏ tia        số đo  > CP_LOW_RANGE  → ghi "trống"        còn lại                 → ghi số đo (chiếu ngang)    tắt nhánh mất dữ liệu / Holdngược lại:    CP bình thường (có lọc mặt đất theo 4.4)

- Hysteresis: vào chế độ thấp dưới 1,8 m, ra trên 2,2 m.

- Độ cao lấy từ dist_bottom nếu hợp lệ, không thì dùng độ cao so với điểm cất cánh.

- Tầm 3 m chỉ đủ cho tốc độ thấp: với CP_DIST = 2 m còn 1 m để phanh, tốc độ an toàn khoảng 1–1,5 m/s.

- Ghi chú cho người dùng (tài liệu + QGC): "Collision Prevention bị giới hạn dưới 2 m: chỉ phát hiện vật cản trong 3 m và không chặn khi mất dữ liệu. Hãy cất cánh lên trên 2 m trước khi bay ngang gần vật cản."

### 4.6 Đề xuất 4 — Kiến trúc xử lý dữ liệu nhiều nguồn (D3, D4)

Mục tiêu là thêm nguồn dữ liệu mới (distance sensor, dữ liệu vật cản từ máy tính nhúng) mà không sửa các bộ lọc. Nguyên tắc: mọi nguồn được đổi về cùng một dạng **tia (ray)** càng sớm càng tốt; các bộ lọc chỉ làm việc trên tia.

| Lớp | Nhiệm vụ | Ghi chú |
|---|---|---|
| 0. Nguồn | LiDAR 2D (obstacle_distance), distance_sensor, máy tính nhúng (MAVLink OBSTACLE_DISTANCE) | Không sửa driver |
| 1. Adapter | Mỗi nguồn → danh sách Ray (đơn vị m, góc body, timestamp) | Thêm nguồn mới = thêm một adapter |
| 2. Phân loại tia | Hợp lệ? → thân UAV? → mặt đất? → chế độ bay thấp? Gán trạng thái | Đề xuất 1–3 nằm ở lớp này |
| 3. Gộp theo bin | Nhiều tia, nhiều nguồn → một giá trị mỗi bin | Thay luật _enterData() |
| 4. Lọc thời gian | Chống nhiễu, chống nhảy giá trị | Đề xuất 5 |
| 5. ObstacleMap | 72 bin + trạng thái + độ tin cậy → Manual, Auto | Đầu ra duy nhất |

Trạng thái của tia và bin được biểu diễn bằng kiểu liệt kê thay vì mã hóa trong giá trị uint16; mã hóa 0 / max+1 / UINT16_MAX chỉ còn dùng ở biên uORB:

enum class RayState : uint8_t {    VALID,      // số đo thật trong tầm    TOO_CLOSE,  // nhỏ hơn tầm tối thiểu, ngoài vùng thân → vật cản rất gần    CLEAR,      // ≥ tầm tối đa → trống    UNKNOWN,    // NaN, mất dữ liệu, hết hạn    SELF,       // trúng thân / cánh quạt (vùng chết) → bỏ    GROUND      // trúng mặt đất → coi là trống tới điểm chạm đất};struct Ray {    float angle_body;       // rad, tâm tia    float half_width;       // rad    float range;            // m, đã chiếu ngang nếu VALID    RayState state;    uint8_t source_id;    hrt_abstime timestamp;};struct SourceConfig {       // cấu hình riêng cho từng cảm biến    float yaw_offset, min_range, max_range;    float self_radius;          // vùng chết theo bán kính    AngleSector self_mask[6];   // vùng chết theo góc    bool preprocessed;          // true: máy tính nhúng đã lọc, bỏ qua lớp 2};

Áp dụng cho từng loại nguồn:

- **LiDAR 2D:** đi qua đủ lớp 2 (vùng chết, mặt đất, chế độ bay thấp).

- **distance_sensor (một tia):** adapter tạo một Ray rộng bằng h_fov; số đo dưới tầm tối thiểu ngoài vùng thân thành TOO_CLOSE (sửa D1).

- **Máy tính nhúng:** nếu đã lọc thân và mặt đất thì đặt preprocessed = true, đi thẳng vào lớp 3 để không lọc hai lần.

- **Gộp bin (lớp 3):** thứ tự ưu tiên TOO_CLOSE > VALID (lấy nhỏ nhất trong các tia còn mới) > CLEAR > UNKNOWN. SELF và GROUND không bao giờ ghi đè bin thành vật cản. Luật này thay cho luật chọn theo tầm cảm biến hiện tại (D3) và cho cách ghi đè của nhánh LOCAL_NED (D4).

### 4.7 Đề xuất 5 — Lọc nhiễu cảm biến theo thời gian

Nhiễu thường gặp là một bin đang báo 2 m rồi đột ngột báo 5 m (hoặc ngược lại). Nguyên tắc an toàn là **bất đối xứng**: báo gần hơn thật chỉ gây phanh thừa, còn báo xa hơn thật có thể gây va chạm. Do đó giá trị gần đi được nhận nhanh, giá trị xa đi được nhận chậm.

Bộ lọc thông thấp bậc một không phù hợp vì tạo trễ đúng theo chiều nguy hiểm. Với hằng số thời gian τ và vận tốc tiến về vật cản v, khoảng cách sau lọc luôn lớn hơn thật:

\Delta d \approx v \cdot \tau \qquad (v = 3\ \text{m/s},\ \tau = 0{,}2\ \text{s} \Rightarrow \Delta d = 0{,}6\ \text{m})

So sánh các phương án, giả sử LiDAR 10 Hz (chu kỳ quét T = 100 ms) và v = 3 m/s (100 ms trễ tương đương 0,3 m):

| Phương án | Cách làm | Trễ khi vật cản mới xuất hiện | Trễ khi vật cản tiến gần | Trễ khi vật cản biến mất | Lọc được |
|---|---|---|---|---|---|
| A. Nhận nhanh, nhả chậm | Giá trị nhỏ hơn: nhận ngay. Lớn hơn: tăng tối đa r·dt (r = 2–3 m/s) hoặc giữ 0,3–0,5 s | 0 | 0 | 0,3–0,5 s (cố ý) | Nhảy "2 m → 5 m"; không lọc vật cản giả gần |
| B. Điểm tin cậy theo bin | Số đo khớp lần trước (lệch < 0,3 m): +1; không khớp: −1; tin khi điểm ≥ k | (k−1)·T, k = 2: 100 ms | 0 (khi so với giá trị dự đoán D) | (k−1)·T | Tia lẻ (cánh quạt, bụi) |
| C. Trung vị N mẫu | Trung vị của N lần quét gần nhất | (N−1)/2·T | (N−1)/2·T, liên tục | (N−1)/2·T | Gai nhiễu hai chiều |
| D. So với giá trị dự đoán | Giá trị kỳ vọng = d_trước − v·cos α·T | 0 | 0 | 0 | Là phép so khớp cho B khi bay nhanh |

Phương án C kém nhất về độ trễ vì trễ cả khi vật cản đang tiến lại gần. **Phương án đề xuất: A + B (k = 2) + D**, kèm xác nhận theo không gian:

- Vật cản mới: nếu ít nhất 2 tia thô trong cùng một bin của **cùng một lần quét** thấy vật cản ở khoảng cách gần nhau thì tin ngay (trễ 0). Chỉ vật cản một tia đơn lẻ mới chờ thêm một lần quét.

- Vật cản đã tin và đang tiến gần: số đo khớp giá trị dự đoán thì nhận ngay.

- Vật cản lùi xa hoặc biến mất: nhả chậm theo A.

- TOO_CLOSE ngoài vùng thân: nhận ngay, không chờ xác nhận.

Trễ xấu nhất của tổ hợp này là một chu kỳ quét cho vật cản đơn lẻ mới xuất hiện; phần trễ này phải được cộng vào CP_DELAY. Vật thể mảnh (cột 10 cm ở 2 m chiếm khoảng 3°) có thể chỉ cho một tia nếu LiDAR thưa, nên cần kiểm tra độ phân giải của cảm biến thật. Các ngưỡng 0,3 m, k = 2, r = 2–3 m/s cần hiệu chỉnh theo log thực tế; tần số quét thực của LiDAR mô phỏng xem bằng listener obstacle_distance.

### 4.8 Thứ tự ưu tiên khi chuyển sang dữ liệu thực tế

| Ưu tiên | Đề xuất | Lý do |
|---|---|---|
| 1 | Tách hai ngưỡng + lọc thân UAV (Đề xuất 1) | Không có bước này thì CP coi cánh quạt là vật cản |
| 2 | Chế độ bay thấp + lọc mặt đất theo tia (Đề xuất 2, 3) | Tránh dao động và lệnh Hold khi cất/hạ cánh |
| 3 | Lọc nhiễu theo thời gian (Đề xuất 5) | Cần log cảm biến thật để chọn ngưỡng |
| 4 | Kiến trúc nhiều nguồn (Đề xuất 4) | Làm cùng lúc tách module SensorFusion (mục 9) |

## 5. Phần 2 — CP Manual (Position mode)

Trong Manual, CP **sửa vector gia tốc XY** sinh ra từ stick, trước khi PX4 tích phân thành vận tốc. Gia tốc cuối là tổng của hai thành phần: phần từ stick đã được dẫn hướng và scale, cộng phần gia tốc phanh theo vận tốc. CP không quay yaw và không điều khiển motor.

### 5.1 Điểm gọi trong StickAccelerationXY

// StickAccelerationXY.cpp:98-141 (rút gọn)const float acceleration_sc = MPC_ACC_HOR * (velocity_sc / MPC_VEL_MANUAL);acceleration_scale *= 2.f;                          // tối đa 6 m/s² khi mới đẩy stick_acceleration_setpoint = stick_xy.emult(acceleration_scale);if (_collision_prevention.is_active()) {            // CP_DIST > 0    _collision_prevention.modifySetpoint(_acceleration_setpoint, _velocity_setpoint);}_acceleration_setpoint -= drag;                     // drag tăng ~3 lần khi thả stickapplyJerkLimit(dt);applyTiltLimit(_acceleration_setpoint);             // MPC_TILTMAX_LND khi cất cánh, sau đó MPC_TILTMAX_AIR_velocity_setpoint += _acceleration_setpoint * dt;

CP chạy **trước** drag, jerk limit và tilt limit. Vì vậy gia tốc CP tính ra chưa phải gia tốc cuối; phanh khi thả stick chủ yếu do drag của PX4.

### 5.2 Ba nhánh của _calculateConstrainedSetpoint()

| Điều kiện | Hành vi |
|---|---|
| Có dữ liệu **và** stick đẩy (` | a |
| Có dữ liệu, stick không đẩy | **CP không làm gì**, kể cả không tính gia tốc phanh |
| Không có dữ liệu | Gia tốc = 0, cảnh báo mỗi 1 s, sau 5 s (TIMEOUT_HOLD_US) gửi AUTO_LOITER |

### 5.3 Bước 1 — Xoay setpoint về body frame

_transformSetpoint() đổi hướng gia tốc (local NED) thành góc so với mũi UAV để khớp với các bin của cảm biến:

// CollisionPrevention.cpp:586-592const float sp_angle_body_frame = atan2f(setpoint(1), setpoint(0)) - _vehicle_yaw;const float sp_angle_with_offset_deg = ObstacleMath::wrap_360(math::degrees(sp_angle_body_frame) - angle_offset);_setpoint_index = floor(sp_angle_with_offset_deg / BIN_SIZE);   // làm tròn xuống_setpoint_dir = setpoint.unit_or_zero();_adaptSetpointDirection(_setpoint_dir, _setpoint_index, _vehicle_yaw);

### 5.4 Bước 2 — Dẫn hướng (guide) theo CP_GUIDE_ANG

Với CP_GUIDE_ANG = 30°: guidance_bins = floor(30/5) = 6, CP xét **13 bin** (±6 quanh bin gốc). Với mỗi bin ứng viên i:

\bar{d}_i = \frac{d_{i-1} + d_i + d_{i+1}}{3}, \qquad cost_i = 50 \cdot CP\_DIST \cdot |i - i_0| \; - \; \bar{d}_i \; - \; d_i

(khoảng cách tính bằng cm; bin "không biết" được thay bằng CP_DIST × 100 khi lấy trung bình). CP chọn bin có cost nhỏ nhất, **với điều kiện bin đó có dữ liệu**. best_cost khởi tạo 9999; bin gốc chỉ là một ứng viên trong vòng lặp, nên nếu bin gốc không có dữ liệu thì nó bị loại và bin khác được chọn. Hướng chỉ đổi khi bin mới khác bin gốc.

Ý nghĩa: với CP_DIST = 2 m, mỗi bước lệch 5° bị phạt 100 cm; bin lệch chỉ được chọn nếu tổng mean + khoảng cách riêng của nó lớn hơn bin gốc hơn 100 cm mỗi bước. Khoảng cách của chính bin được tính hai lần (trong mean và riêng), nên hướng trung tâm có trọng số lớn hơn. Muốn tắt guide (chỉ dừng) thì đặt CP_GUIDE_ANG = 0.

### 5.5 Bước 3 — Kiểm tra hướng khả thi

_checkSetpointDirectionFeasability() trả về false khi bin ở hướng setpoint là "không biết" và (CP_GO_NO_DATA = 0, hoặc CP_GO_NO_DATA = 1 nhưng bin nằm trong FOV). Khi đó phần gia tốc từ stick bằng 0, chỉ còn gia tốc phanh.

### 5.6 Bước 4 — Tách và scale thành phần hướng về vật cản / đi ngang

_constrainAccelerationSetpoint() tách hướng setpoint theo **vật cản gần nhất** (lấy trên cả 72 bin):

\vec{n} = \hat{o}\,(\hat{s}\cdot\hat{o}), \quad \vec{t} = \hat{s} - \vec{n}, \quad \vec{a}_{stick} = \left(k(d_{gan\,nhat})\,\vec{n} + k(d_{ngang})\,\vec{t}\right)|\vec{a}|

Chỉ scale khi ŝ·ô > 0 (setpoint hướng về vật cản); ngược lại giữ nguyên. Hệ số scale k(d) do hàm _getScale() tính, là hệ số nhân áp lên gia tốc từ stick theo khoảng cách tới vật cản.

| Ký hiệu | Ý nghĩa | Trong code |
|---|---|---|
| d | Khoảng cách tới vật cản theo hướng đang xét (m) | _closest_dist cho thành phần hướng về vật cản; _getObstacleDistance() cho thành phần ngang |
| d_keep | Khoảng cách phải giữ = max(tầm đo tối thiểu, CP_DIST) (m) | _min_dist_to_keep |
| d_scale | Quãng đường để k tăng từ 0 lên 1 (m) | max(d_keep, MPC_VEL_MANUAL / MPC_XY_P) |
| k | Hệ số nhân gia tốc stick (không thứ nguyên khi d > d_keep) | _getScale() |

k(d) = \begin{cases} \min\left(1,\ \left(\dfrac{d - d_{keep}}{d_{scale}}\right)^{2}\right) & \text{khi } d > d_{keep} \quad \text{(giảm dần theo hàm bậc hai)} \\[6pt] d - d_{keep} & \text{khi } d \le d_{keep} \quad \text{(âm: đảo chiều, đẩy ra xa)} \end{cases}

d_scale = MPC_VEL_MANUAL / MPC_XY_P là quãng đường mà một bộ điều khiển vị trí tỉ lệ với hệ số MPC_XY_P cần để đi từ tốc độ Manual tối đa về 0. Khi d ≤ d_keep, giá trị d − d_keep mang đơn vị mét chứ không phải tỉ lệ, nên độ lớn có thể vượt 1 (tối đa bằng d_keep khi sát vật cản); gia tốc sau đó bị chặn bởi tilt limit.

Với giá trị mặc định MPC_VEL_MANUAL = 10 m/s, MPC_XY_P = 0,95 thì d_scale ≈ 10,5 m. Ví dụ với CP_DIST = 2 m:

| d | k | Ý nghĩa |
|---|---|---|
| ≥ 12,5 m | 1,00 | Stick đầy đủ |
| 7 m | 0,23 | Còn 23% gia tốc stick |
| 4 m | 0,04 | Gần như không tiến được |
| 2 m | 0 | Không tiến |
| 1 m | −1 | Gia tốc đảo chiều, đẩy ra xa |

Như vậy với tham số mặc định, stick đã bị giảm mạnh từ khoảng 10 m. Giảm MPC_VEL_MANUAL xuống 4 m/s thì d_scale ≈ 4,2 m, vùng bị giảm ngắn lại tương ứng.

### 5.7 Bước 5 — Gia tốc phanh theo vận tốc

_getVelocityCompensationAcceleration() duyệt mọi bin có min_distance < d < UINT16_MAX và chọn bin có ràng buộc mạnh nhất (giá trị âm nhất):

v_\parallel = \max(0,\ \vec{v}_{sp}\cdot\hat{b}), \quad d_{stop} = d - d_{keep} - v_\parallel\,(CP\_DELAY + t_{tuoi})

a_{bin} = \begin{cases} K_{P}\,\min(v_{max}(d_{stop}) - v_\parallel,\ 0) & d_{stop} \ge 0 \\ -K_{P}\,v_\parallel & d_{stop} < 0 \end{cases}, \qquad K_P = MPC\_XY\_VEL\_P\_ACC

với v_max = computeMaxSpeedFromDistance(MPC_JERK_MAX, MPC_ACC_HOR, d_stop, 0) (công thức ở 7.3). Lưu ý đầu vào là **vận tốc setpoint** _velocity_setpoint, không phải vận tốc đo; code giả định hai giá trị xấp xỉ nhau.

### 5.8 Bước 6 — Gia tốc cuối

// CollisionPrevention.cpp:298-310float vel_comp_accel = INFINITY;Vector2f vel_comp_accel_dir{};_getVelocityCompensationAcceleration(_vehicle_yaw, setpoint_vel, now, vel_comp_accel, vel_comp_accel_dir);Vector2f constr_accel_setpoint{};if (_checkSetpointDirectionFeasability()) {    constr_accel_setpoint = _constrainAccelerationSetpoint(setpoint_length);}setpoint_accel = constr_accel_setpoint + vel_comp_accel * vel_comp_accel_dir;

Phần phanh vel_comp_accel âm, hướng theo bin, nên cộng vào tương đương **trừ** gia tốc theo hướng vật cản. Sau đó StickAccelerationXY trừ drag, giới hạn jerk và nghiêng, rồi tích phân.

![](cp_report_media/image3.png)

flow CP Manual · 3 điều kiện, 5 bước

Hai ô màu nhấn là hai thành phần cộng lại ở bước 5; ô màu cảnh báo là nhánh thả stick, nơi CP không phanh (M2).

### 5.9 Drag của Position mode và hành vi khi thả stick

Position mode không ra lệnh vận tốc trực tiếp: stick tạo gia tốc, gia tốc được tích phân thành vận tốc setpoint. Để vận tốc không tăng mãi, StickAccelerationXY::calculateDrag() trừ một gia tốc cản ảo tỉ lệ với vận tốc setpoint:

a_{drag} = c \cdot b \cdot v, \qquad c = \frac{2\, MPC\_ACC\_HOR}{MPC\_VEL\_MANUAL} = 0{,}6\ \text{s}^{-1}

| Ký hiệu | Ý nghĩa |
|---|---|
| v | Vận tốc setpoint (m/s); dưới 1 m/s và khi đang phanh, code dùng √v để về 0 trong thời gian hữu hạn |
| c | Hệ số cản; stick tối đa (6 m/s²) cân bằng với drag tại v = 10 m/s = MPC_VEL_MANUAL |
| b | Hệ số tăng cường phanh: b = 1 khi đẩy stick; khi thả stick tăng dần (lọc 0,8 s) lên max(2, √MPC_VEL_MANUAL) ≈ 3,16 |

Khi thả stick, drag ≈ 1,9·v. Khi vận tốc setpoint về 0, lockPosition() khóa vị trí tại điểm đang đứng; UAV thật trễ hơn setpoint nên trôi thêm một đoạn rồi bị kéo về điểm khóa. Quãng dừng ước lượng ở mức setpoint (chưa tính jerk limit và độ trễ bám, nên thực tế dài hơn):

| Vận tốc lúc thả stick | Quãng dừng | Thời gian |
|---|---|---|
| 2 m/s | ≈ 1,4 m | ≈ 1,9 s |
| 3 m/s | ≈ 2,3 m | ≈ 2,1 s |
| 5 m/s | ≈ 3,9 m | ≈ 2,4 s |

**CP không phanh khi thả stick.** Khi |a_stick| ≤ 0,001, _calculateConstrainedSetpoint() không can thiệp, kể cả thành phần phanh theo vật cản. UAV chỉ dừng nhờ drag, và drag không phụ thuộc vị trí vật cản:

- **Thả stick trước vạch CP_DIST:** UAV trôi thêm theo bảng trên. Ví dụ bay 5 m/s, còn 3 m tới vạch CP_DIST thì lấn vào khoảng 1 m.

- **Thả stick khi đã trong vùng CP_DIST:** cũng không có phanh của CP; thành phần đẩy ra k < 0 chỉ có khi stick còn đẩy.

- **Ngay cả khi stick còn đẩy:** trong vùng CP_DIST, phanh của CP là −MPC_XY_VEL_P_ACC · v∥ = −1,8·v∥, xấp xỉ drag (1,9·v). CP không phanh mạnh hơn đáng kể so với việc thả stick.

Quãng cần để dừng trước vạch, dùng để chọn CP_DIST và MPC_VEL_MANUAL:

d_{can} = v \cdot CP\_DELAY + \frac{v^2}{2\, a_{phanh}}

Với a_phanh = 3 m/s², CP_DELAY = 0,4 s: 3 m/s cần khoảng 2,7 m; 5 m/s cần khoảng 6,2 m. Phương án khắc phục nằm ở đề xuất M-B và M-F (mục 6.2).

## 6. Khuyết điểm và đề xuất — Manual

Manual bảo vệ tốt khi người lái **đang đẩy stick về phía vật cản**. Điểm yếu nằm ở hai trường hợp nguy hiểm nhất: vật cản đột ngột xuất hiện trong min_distance, và UAV đang trôi do quán tính sau khi thả stick.

### 6.1 Khuyết điểm hiện tại (giữ nguyên source)

| # | Khuyết điểm | Vị trí | Mức độ |
|---|---|---|---|
| M1 | Bin ≤ min_distance bị bỏ trong tính gia tốc phanh (bin_distance > min_distance) | Dòng 750 | Cao |
| M2 | Thả stick thì CP không can thiệp, kể cả gia tốc phanh | Dòng 292–294 | Cao |
| M3 | vel_comp_accel = INFINITY nhân hướng (0, 0) ra NaN nếu không có bin nào hợp lệ | Dòng 298, 310 | Thấp (hiếm), hậu quả nặng |
| M4 | Phanh dùng vận tốc setpoint thay vì vận tốc đo | Dòng 755 | Trung bình |
| M5 | Không giới hạn nghiêng riêng khi CP bật; CP tính phanh theo MPC_ACC_HOR | StickAccelerationXY | Trung bình |
| M6 | Mất dữ liệu gửi Hold sau 5 s kể cả khi đang ở sát đất hoặc landed (chưa kiểm tra commander xử lý thế nào) | Dòng 312–326 | Trung bình |
| M7 | Chỉ số bin setpoint dùng floor, các hàm khác dùng tâm bin (round) | Dòng 589 | Thấp |
| M8 | Guide đổi hướng bay, trái với mục tiêu "chỉ dừng" | _adaptSetpointDirection() | Cấu hình |
| M9 | best_cost = 9999 phụ thuộc thang đo cm | Dòng 640 | Thấp |

**Phân tích M1 + M2 — vật cản đột ngột xuất hiện trong min_distance:**

- **Đường distance_sensor:** số đo bị bỏ (D1), bin giữ giá trị xa cũ tới 500 ms rồi thành "không biết". Với CP_GO_NO_DATA = 0 stick bị chặn hướng đó, nhưng không có phanh chủ động.

- **Đường obstacle_distance:** bin = 0, _closest_dist = 0. Nếu stick đang đẩy về hướng đó, _getScale() âm đẩy setpoint ngược lại (đúng). Nhưng bin bị bỏ trong phanh, nên **không có phanh theo vận tốc**.

- **Thả stick:** CP không làm gì, UAV chỉ dừng nhờ drag của Position mode.

Vật cản trong vài chục cm thì thực tế cũng khó dừng kịp, nhưng CP ít nhất phải phanh tối đa ngay khi phát hiện.

**Phân tích M3 — khi nào ra NaN:** nhánh này chỉ chạy khi _obstacle_data_present = true, nên mất dữ liệu không gây NaN. NaN chỉ xảy ra khi **mọi bin có dữ liệu đều ≤ min_distance** và các bin còn lại là UINT16_MAX, ví dụ cảm biến FOV hẹp gửi obstacle_distance với vật cản sát. LiDAR 360° gần như không rơi vào trường hợp này; đường distance_sensor cũng không (số đo bị bỏ từ đầu). Chưa tái hiện bằng test.

**Phân tích M7:** floor coi bin i phủ [5i, 5i+5), còn get_bin_at_angle() coi bin i phủ [5i−2,5, 5i+2,5). Ví dụ 14°: floor ra bin 2, định nghĩa tâm ra bin 3. Sai tối đa 1 bin (≤5°), tương đương lệch ngang d·tan 5° ≈ 0,087·d (9 cm ở 1 m, 17 cm ở 2 m). Đổi sang round không tốn thêm thời gian xử lý đáng kể.

### 6.2 Đề xuất

**Đề xuất M-A — Phanh cả bin ≤ min_distance (sửa M1, M3).** Đổi điều kiện để bin sát rơi vào nhánh d_stop < 0 sẵn có (phanh −K_P·v∥), và thêm lớp bảo vệ NaN:

// _getVelocityCompensationAcceleration()if (bin_distance < UINT16_MAX) {            // trước đây: bin_distance > min_distance && < UINT16_MAX    ...}// _calculateConstrainedSetpoint()float vel_comp_accel = 0.f;                 // trước đây: INFINITY

Khởi tạo 0 vẫn đúng vì phép so sánh curr_acc_vel_constraint < vel_comp_accel chỉ nhận giá trị âm. Cần đi kèm Đề xuất 1 (mục 4.3) để bin ≤ min_distance thật sự là vật cản, không phải cánh quạt.

**Đề xuất M-B — Phanh khi thả stick (sửa M2).**

| Phương án | Cách làm | Ghi chú |
|---|---|---|
| A. Giữ upstream | Dựa vào drag của Position mode | Không sửa; drag không biết vật cản ở đâu |
| **B. Thêm nhánh chỉ phanh** (khuyến nghị) | Khi có dữ liệu nhưng stick không đẩy: setpoint_accel = vel_comp_accel · vel_comp_accel_dir | Phù hợp mục tiêu "chỉ dừng"; cần test tương tác với drag và điều kiện reset vận tốc về 0 trong StickAccelerationXY |

**Đề xuất M-C — Dùng vận tốc đo (M4).** Truyền thêm vận tốc đo (vehicle_local_position) và dùng max(v_đo∥, v_sp∥) để bảo thủ khi cơ động mạnh. Cần sửa chữ ký modifySetpoint(), nên để sau khi tách thư viện.

**Đề xuất M-D — Giới hạn nghiêng khi tăng tốc, theo hướng vận tốc (M5).** Mặt đất giả xuất hiện theo hướng UAV nghiêng, không phải theo mũi máy bay. Với LiDAR 360°, khi bay lùi và tăng tốc, UAV ngửa mũi lên và tia phía sau chúc xuống; phía sau lại là hướng đang bay. Vì vậy chỉ giới hạn nghiêng khi bay tiến (theo mũi) là chưa đủ. Tiêu chí đúng là giới hạn **thành phần gia tốc làm tăng tốc độ**, theo hướng vận tốc; thành phần phanh được giới hạn như nhau ở mọi hướng:

\hat{v} = \frac{\vec{v}}{|\vec{v}|}, \quad a_\parallel = \vec{a}\cdot\hat{v}, \quad \vec{a}_\perp = \vec{a} - a_\parallel\,\hat{v}, \qquad a_\parallel \le \begin{cases} g\tan\theta_{tang\,toc} & a_\parallel > 0 \ \text{(tăng tốc)} \\ g\tan\theta_{phanh} & a_\parallel < 0 \ \text{(phanh, về độ lớn)} \end{cases}

Ví dụ θ_tăng tốc = 10–15°, θ_phanh = 30°. Cách này đúng cho bay tiến, lùi và ngang. Nếu muốn **ưu tiên bay tiến** (hoặc sau này dùng cảm biến chỉ nhìn phía trước), PX4 đã có MPC_VEL_MAN_BACK và MPC_VEL_MAN_SIDE trong StickAccelerationXY để giảm tốc độ lùi và đi ngang, chỉ cần đặt tham số.

Triển khai theo hai giai đoạn:

- **Giai đoạn 1 (chỉ tham số, áp dụng cho mọi mode):** MPC_ACC_HOR 1,5–2 m/s² (tăng tốc nhẹ, CP tính phanh sớm hơn); MPC_TILTMAX_AIR 30° (đủ chỗ phanh); MPC_VEL_MANUAL 3–5 m/s; MPC_VEL_MAN_BACK, MPC_VEL_MAN_SIDE thấp hơn nếu ưu tiên bay tiến. Không hạ riêng MPC_TILTMAX_AIR xuống 15°: CP tính phanh theo 3 m/s² nhưng UAV chỉ phanh được g·tan 15° = 2,63 m/s². Ràng buộc cần giữ: MPC_ACC_HOR ≤ g·tan(MPC_TILTMAX_AIR).

- **Giai đoạn 2 (sửa code):** trong modifySetpoint(), áp công thức trên cho phần gia tốc từ stick; phần phanh của CP không bị kẹp bởi θ_tăng tốc. Không phải sửa StickAccelerationXY của upstream.

**Đề xuất M-F — Phanh tối đa trong vùng CP_DIST và ramp góc phanh (M2, mục 5.9).** Trong vùng CP_DIST, thay a = −MPC_XY_VEL_P_ACC·v∥ (xấp xỉ drag) bằng gia tốc phanh tối đa theo hướng bin cho tới khi v∥ ≈ 0, sau đó để lockPosition() khóa vị trí (phanh tại chỗ). Để tránh nhảy giữa phanh bình thường và phanh tối đa, dùng chung hàm ramp góc phanh với Auto (mục 8.4, Phương án C): góc phanh tăng tuyến tính từ CP_BRAKE_START (ví dụ 3 m) tới CP_DIST (ví dụ 1,5 m), khi d ≤ CP_DIST dùng góc tối đa. Kết hợp với nhánh chỉ phanh (M-B) để áp dụng cả khi đã thả stick, và với việc chọn CP_DIST, MPC_VEL_MANUAL theo công thức d_cần ở mục 5.9.

**Đề xuất M-E — Các sửa nhỏ.**

- M6: áp dụng chế độ bay thấp (mục 4.5) để không chặn stick và không gửi Hold khi landed hoặc dưới 0,3 m.

- M7: _setpoint_index = ObstacleMath::get_bin_at_angle(BIN_SIZE, sp_angle_with_offset_deg); (đã có round và wrap 72 → 0). Ưu tiên thấp.

- M8: đặt CP_GUIDE_ANG = 0 trong cấu hình "chỉ dừng".

- M9: best_cost = INFINITY.

## 7. Phần 3 — CP Auto (Mission, Loiter)

Trong Auto, CP **không tạo vận tốc hay gia tốc**. Nó chỉ đặt giới hạn cho PositionSmoothing (vận tốc tối đa, gia tốc tối đa, cờ ép vận tốc về 0) và để smoother tự sinh quỹ đạo. Khi dừng hẳn, CP gửi lệnh đổi mode.

### 7.1 Vị trí trong vòng lặp và việc đặt lại giới hạn

// FlightTaskAuto.cpp:180-192bool force_zero_velocity_setpoint = should_wait_for_yaw_align || _is_emergency_braking_active;_updateTrajConstraints();                                   // đặt lại giới hạn mission_updateCollisionPreventionConstraints(force_zero_velocity_setpoint);   // CP ghi đè_position_smoothing.generateSetpoints(_position, waypoints, _velocity_setpoint, _deltatime,                                      force_zero_velocity_setpoint, smoothed_setpoints);

Mỗi chu kỳ, _updateTrajConstraints() (dòng 787–799) đặt lại từ đầu: setCruiseSpeed(_mc_cruise_speed), setMaxAccelerationXY(MPC_ACC_HOR), setMaxVelocityXY(MPC_XY_VEL_MAX), setMaxJerk(MPC_JERK_AUTO). CP chỉ ghi đè giá trị truyền vào smoother, không sửa _mc_cruise_speed. Vì vậy **khi hết vật cản, giới hạn tự về lại giá trị mission ở chu kỳ sau**, và smoother tăng tốc từ từ theo gia tốc + jerk. force_zero là biến cục bộ, tính lại mỗi chu kỳ.

| Tình huống | Vận tốc tối đa | Gia tốc XY |
|---|---|---|
| CP tắt hoặc không áp dụng | Mission | MPC_ACC_HOR (3) |
| CP bật, không có vật cản phía trước | Mission | normal_accel (1,73 = 10°) |
| CP bật, đang phanh | min(mission, safe) | brake_accel (5,66 = 30°) |
| Critical hoặc mất dữ liệu | 0, force_zero = true | brake_accel |

### 7.2 Flow _updateCollisionPreventionConstraints() (dòng 859–983)

**Bước 1 — Điều kiện chạy** (phải thỏa cả bốn, thiếu một là thoát, Auto bay bình thường):

const bool applicable_type = _type == WaypointType::position || _type == WaypointType::velocity                             || _type == WaypointType::loiter;const bool is_rtl = nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_RTL;if (_param_cp_auto_en.get() <= 0 || !_collision_prevention.is_active() || !applicable_type || is_rtl) {    return;}

Waypoint takeoff và land không nằm trong danh sách, nên CP Auto không can thiệp khi cất/hạ cánh tự động. RTL bị loại trừ.

**Bước 2 — Hai mức gia tốc** (dòng 871–880):

a_{normal} = \min(MPC\_ACC\_HOR,\ g\tan(CP\_MAX\_ANGLE)), \qquad a_{brake} = \max(a_{normal},\ g\tan(CP\_BRAKE\_ANGLE))

Góc được kẹp trong [0°, 45°]. Mặc định smoother dùng a_normal.

**Bước 3 — Cập nhật bản đồ**: _collision_prevention.update() (Phần 1).

**Bước 4 — Mất dữ liệu** (dòng 884–915): force_zero = true, vận tốc tối đa 0, gia tốc a_brake, cảnh báo mỗi 1 s; sau 1 s nếu chưa ở AUTO_LOITER thì gửi Hold một lần. Nếu người dùng chuyển lại Mission khi dữ liệu vẫn mất, UAV không đi tiếp và bị kéo lại Hold.

**Bước 5 — Hướng bay** (dòng 918–932): dùng _velocity_setpoint của **chu kỳ trước** nếu > 0,1 m/s; nếu không, dùng vector từ vị trí hiện tại tới _position_setpoint. Ngắn hơn 0,1 thì thoát.

**Bước 6 — calculateSafeVelocity(hướng bay, vận tốc đo, MPC_JERK_AUTO, a_brake)**, với mỗi bin:

- Bỏ bin ≤ min_distance hoặc UINT16_MAX.

- p = hướng_bay · hướng_bin = cos α. Bỏ nếu p ≤ ε, tức chỉ xét bin có **α < 90°** (nửa mặt phẳng phía trước, khoảng 35/72 bin).

- v∥ = max(0, v_đo · hướng_bin) — Auto dùng **vận tốc đo**, khác Manual.

- d_stop = d − max(min_distance, CP_DIST) − v∥·(CP_DELAY + tuổi dữ liệu); tuổi dữ liệu chỉ cộng khi bin là vật cản trong tầm.

- v_b = computeMaxSpeedFromDistance(jerk, a_brake, d_stop, 0), bằng 0 nếu d_stop ≤ 0.

- v_safe = v_b / p.

- Giữ bin có v_safe nhỏ nhất; ghi critical = d_stop ≤ 0, braking_required = v∥ > v_b.

**Bước 7 — Xử lý kết quả** (dòng 940–982):

| Điều kiện | Hành động |
|---|---|
| !valid (không bin nào phía trước) và latch tắt | Thoát, bay bình thường |
| !valid và latch bật | Giữ dừng; trống liên tục 1 s thì nhả latch |
| valid | cruise = min(cruise, v_safe), max_vel = min(MPC_XY_VEL_MAX, v_safe) |
| braking_required hoặc critical | Bật latch _collision_braking_active, gia tốc = a_brake |
| critical | force_zero = true |
| Latch bật và ` | v |

### 7.3 Toán vận tốc an toàn

PX4 mô hình hóa phanh có giới hạn jerk: gia tốc phanh không đạt ngay a mà tăng dần với tốc độ j. Vận tốc lớn nhất còn dừng được trong d_stop (với vận tốc cuối 0) là nghiệm dương của:

v^2 + \frac{4a^2}{j}\,v - 2a\,d_{stop} = 0 \quad\Rightarrow\quad v_b = \frac{1}{2}\left(-\frac{4a^2}{j} + \sqrt{\left(\frac{4a^2}{j}\right)^2 + 8a\,d_{stop}}\right)

Khi j → ∞, công thức về v = √(2a·d) quen thuộc; công thức của PX4 bảo thủ hơn. Quy đổi sang hướng bay: vận tốc bay v tiến về bin với v·cos α, nên điều kiện v·cos α ≤ v_b cho:

v_{safe} = \frac{v_b}{\cos\alpha}

Vật cản thẳng phía trước (cos α ≈ 1) giới hạn mạnh nhất; vật cản gần vuông góc chỉ giới hạn thành phần tiến về nó — trừ khi d_stop ≤ 0 (xem 8.1, A3).

Với mặc định a = 5,66 m/s², j = 4 m/s³: gia tốc phanh mất a/j ≈ 1,4 s mới đạt cực đại.

### 7.4 Critical có xét gia tốc không?

Có. force_zero chỉ đặt **mục tiêu** vận tốc về 0; smoother giảm tốc với gia tốc tối đa a_brake và jerk MPC_JERK_AUTO, cùng giá trị calculateSafeVelocity() dùng để tính, nên hai bên nhất quán. Riêng d_stop ≤ 0 nghĩa là đã quá muộn để dừng trước vùng an toàn, UAV sẽ lấn vào CP_DIST.

Góc nghiêng thực tế vẫn bị MPC_TILTMAX_AIR chặn ở mc_pos_control (dòng 522–525 của MulticopterPositionControl.cpp):

const float tilt_limit_deg = (_takeoff.getTakeoffState() < TakeoffState::flight)                             ? _param_mpc_tiltmax_lnd.get() : _param_mpc_tiltmax_air.get();_control.setTiltLimit(_tilt_limit_slew_rate.update(math::radians(tilt_limit_deg), dt));

| MPC_TILTMAX_AIR | Kết quả khi phanh với CP_BRAKE_ANGLE = 30° |
|---|---|
| 45° (mặc định) | Không bị ràng buộc; PID còn dư 15° để bù sai số bám |
| 30° | Vừa khít, PID không còn biên, dễ vượt quá |
| < 30° (ví dụ 25°) | **Nguy hiểm**: CP tính phanh 5,66 m/s² nhưng UAV chỉ phanh được 4,57 m/s² |

### 7.5 Các cờ trạng thái

| Cờ | Bật khi | Tắt khi |
|---|---|---|
| force_zero_velocity_setpoint | Critical, mất dữ liệu, latch còn khi !valid | Mỗi chu kỳ tính lại |
| _collision_braking_active | braking_required hoặc critical | Chỉ khi !valid liên tục 1 s, hoặc activate() |
| _collision_posctl_requested | Đã publish lệnh POSCTL | Cùng lúc nhả latch, hoặc activate() |
| _collision_hold_requested | Đã publish lệnh Hold | Khi đang ở AUTO_LOITER, hoặc activate() |
| _collision_no_data_start, _collision_clear_start | Bộ đếm thời gian | Reset ở nhánh tương ứng |

![](cp_report_media/image4.png)

flow CP Auto hiện tại · 5 điều kiện

Các nhánh bên phải, trừ nhánh phanh, đều kết thúc phần CP của chu kỳ rồi đi tiếp vào PositionSmoothing. Ô màu cảnh báo là lệnh POSCTL, nơi phát sinh lỗi A1 và A5.

## 8. Khuyết điểm và đề xuất — Auto

Phần **dừng** của Auto hoạt động: khi UAV đã đứng trước vật cản, hướng bay lấy từ vị trí tới waypoint (sau lưng vật cản) nên critical vẫn đúng và mission không đi tiếp được. Các lỗi nằm ở **sau khi dừng** (cờ không nhả, đổi mode nhầm hoặc kẹt) và ở **cách chọn bin** (dừng nhầm khi bay cạnh tường).

### 8.1 Khuyết điểm hiện tại (giữ nguyên source)

| # | Khuyết điểm | Vị trí | Hậu quả |
|---|---|---|---|
| A1 | Latch _collision_braking_active chỉ nhả khi !valid liên tục 1 s; với LiDAR 360° gần như luôn có bin phía trước nên valid gần như luôn đúng | Dòng 940–982 | Latch kẹt. Lần sau UAV chậm dưới 0,2 m/s (tới waypoint, chờ yaw) là gửi POSCTL nhầm |
| A2 | Mission, Hold, Loiter dùng chung flight task Auto nên activate() không chạy khi chuyển qua lại | Dòng 82–87 | Cờ cũ còn nguyên sau khi đổi mode |
| A3 | Bin gần vuông góc với d_stop ≤ 0 cho v_safe = 0 / cos α = 0 | calculateSafeVelocity() | Bay song song tường ở 1,5 m (CP_DIST = 2 m): critical và dừng dù phía trước trống |
| A4 | Bin ≤ min_distance bị continue | Dòng 153 | Vật cản sát không gây critical |
| A5 | _collision_posctl_requested = true ngay khi publish, không chờ vehicle_command_ack; POSCTL cần RC | Dòng 979–982 | Bay mission không RC: lệnh bị từ chối, không gửi lại, UAV đứng giữa mission mà không ai biết |
| A6 | CP vẫn chạy trong Hold (waypoint loiter) | Dòng 861–863 | Mất dữ liệu → xin Hold; trong Hold, latch còn, đứng yên → xin tiếp POSCTL. Hai lệnh đổi mode từ cùng một CP |
| A7 | Nhánh mất dữ liệu không reset latch | Dòng 884–915 | Mất rồi có lại dữ liệu giữa lúc phanh: lỗi A1 |
| A8 | v_safe tính theo a_brake (5,66) nhưng smoother chỉ được dùng a_brake sau khi braking_required bật | Dòng 877–880, 970–973 | Gia tốc nhảy bậc 1,73 → 5,66 m/s² lúc bắt đầu phanh |
| A9 | CP ghi đè gia tốc ngay cả khi PX4 đang phanh khẩn cấp (_is_emergency_braking_active cho phép 1 g, dòng 804) | Dòng 880 | Phanh khẩn cấp bị giảm từ 9,81 xuống 1,73 m/s² |
| A10 | CP_AUTO_DIST (6 m) định nghĩa nhưng không được đọc; dòng 934 gọi bản 4 tham số nên Auto dùng CP_DIST | Dòng 934 | Tham số gây hiểu lầm |
| A11 | Góc phanh chỉ kẹp ở 45°, không theo MPC_TILTMAX_AIR | Dòng 871–872 | Xem bảng 7.4 |
| A12 | Hướng bay lấy từ setpoint chu kỳ trước, không phải hướng trôi thực tế | Dòng 920–928 | Gió ngang đẩy UAV về vật cản không nằm trên hướng setpoint thì không được xét |
| A13 | Không kiểm tra bin "không biết" theo hướng bay | calculateSafeVelocity() | Bay vào vùng mù trong FOV với tốc độ mission |
| A14 | RTL không được CP bảo vệ | Dòng 864 | Theo thiết kế; cần ghi rõ cho người vận hành |

### 8.2 Đề xuất A-A — Máy trạng thái thay các cờ rời (sửa A1, A2, A5, A6, A7)

Quyết định thiết kế: **có vật cản thì dừng rồi Hold; RTL chỉ do người dùng kích hoạt, CP không tự kích hoạt**. Bỏ lệnh POSCTL và cờ _collision_posctl_requested.

| Từ | Điều kiện | Tới | Hành động |
|---|---|---|---|
| NORMAL | braking_required hoặc critical | BRAKING | Gia tốc = a_brake; critical thì force_zero |
| BRAKING | ` | v | ≤ CP_STOP_VEL` |
| BRAKING / STOPPED | Không critical liên tục 1 s | NORMAL | Nhả giới hạn |
| STOPPED | Đã vào AUTO_LOITER | NORMAL | Reset mọi cờ |
| Bất kỳ | Mất dữ liệu | NO_DATA | Dừng; sau 1 s gửi Hold |
| NO_DATA | Có dữ liệu lại | NORMAL | Reset mọi cờ |
| Bất kỳ | nav_state đổi (người dùng chuyển Mission/Hold/RTL) | NORMAL | Thay cho activate() |

![](cp_report_media/image5.png)

máy trạng thái đề xuất · 4 trạng thái

STOPPED là nơi duy nhất gửi lệnh đổi mode, và lệnh đó là Hold; mọi cờ được reset khi quay về NORMAL.

Hành vi khi bay:

- Gặp vật cản: phanh, dừng, chuyển Hold. Không cần RC.

- Trong Hold: vị trí loiter là chỗ đang đứng, hướng bay gần 0 nên CP không can thiệp.

- Người dùng chuyển lại Mission: CP đánh giá lại. Vật cản còn thì dừng và Hold lại; hết thì bay tiếp với tốc độ mission (giới hạn tự đặt lại, mục 7.1).

- Người dùng bật RTL: CP không can thiệp.

Mỗi thời điểm chỉ có một trạng thái nên không còn chuyện hai cờ cùng bật và gửi hai lệnh khác nhau. Đây là module BrakeStateMachine trong lộ trình refactor; thời gian truyền vào từ ngoài để test bằng gtest.

### 8.3 Đề xuất A-B — Chọn bin theo nón + hành lang (sửa A3, A4)

Bin ở góc α, khoảng cách d có toạ độ so với hướng bay: d_trước = d·cos α, d_ngang = d·sin α. Chỉ xét bin nếu nằm trong nón hoặc trên đường bay:

|\alpha| \le 45^\circ \quad \text{hoặc} \quad \left( d\cos\alpha > 0 \ \text{và}\ |d\sin\alpha| \le \tfrac{W}{2} \right), \qquad W = CP\_PATH\_W \approx 0{,}5\text{–1,0 m (cộng đường kính thân)}

Bin ≤ min_distance trong vùng này → critical (thay vì continue). Test cần thêm:

- Tường 1,5 m bên phải, bay thẳng → không critical.

- Vật cản phía trước 1,5 m → critical.

- Vật cản 46° ở 1,0 m (trong hành lang) → critical.

- Vật cản 50° ở 3,0 m (ngoài nón và hành lang) → bỏ qua.

- Bay ngang (heading khác hướng bay) → kết quả độc lập với heading.

### 8.4 Đề xuất A-C — Gia tốc nhất quán và ràng buộc góc (sửa A8, A9, A11)

// _updateCollisionPreventionConstraints()const float brake_angle_deg = math::min(_param_cp_brake_angle.get(),                                        _param_mpc_tiltmax_air.get() - 5.f);   // chừa biên cho PIDconst float brake_accel_xy = CONSTANTS_ONE_G * tanf(math::radians(brake_angle_deg));if (!_is_emergency_braking_active) {          // không hạ gia tốc khi PX4 đang phanh khẩn cấp    _position_smoothing.setMaxAccelerationXY(normal_accel_xy);}

Thêm mavlink_log_critical khi phải kẹp góc, giống cách mc_pos_control báo "Land tilt has been constrained by max tilt".

Với bước nhảy gia tốc (A8), có ba phương án:

| Phương án | Cách làm | Đánh đổi |
|---|---|---|
| A. Tính v_safe theo a_normal | Smoother và công thức dùng cùng gia tốc, không nhảy bậc | Chậm hơn nhiều khi gần vật cản (1,73 thay vì 5,66 m/s²) |
| B. Chuyển smoother sang a_brake sớm | Bật a_brake khi có bin valid trong nón và v_safe < tốc độ mission, không chờ braking_required | Giữ tốc độ; gia tốc vẫn tăng mượt nhờ jerk limit |

**Phương án C (khuyến nghị) — Ramp góc phanh theo khoảng cách.** Góc phanh không chuyển bậc từ CP_MAX_ANGLE lên CP_BRAKE_ANGLE mà tăng tuyến tính trong một dải khoảng cách. Cần tách hai tham số: CP_DIST là vạch phải dừng trước (tại đây dùng góc tối đa), và tham số mới CP_BRAKE_START là nơi bắt đầu tăng góc. Nếu dùng CP_DIST = 3 m cho cả hai vai trò thì ở 1,5 m UAV đã lấn sâu vào vùng cấm. Ví dụ CP_DIST = 1,5 m, CP_BRAKE_START = 3 m:

a_{phanh}(d) = \begin{cases} a_{normal} & d \ge d_{start} \\[4pt] a_{normal} + (a_{max} - a_{normal})\,\dfrac{d_{start} - d}{d_{start} - d_{keep}} & d_{keep} < d < d_{start} \\[8pt] a_{max} & d \le d_{keep} \end{cases}

với a_normal = g·tan(CP_MAX_ANGLE), a_max = g·tan(CP_BRAKE_ANGLE) (đã kẹp theo MPC_TILTMAX_AIR), d_start = CP_BRAKE_START, d_keep = CP_DIST.

Hai điều kiện để phương án này đúng:

- **Tính v_safe bằng gia tốc tại khoảng cách hiện tại** a_phanh(d), không dùng a_max. Càng vào gần gia tốc chỉ tăng thêm, nên cách tính này bảo thủ, đồng thời loại bỏ lỗi A8 (công thức và smoother dùng hai gia tốc khác nhau).

- Smoother dùng cùng a_phanh(d) làm setMaxAccelerationXY() mỗi chu kỳ.

Ghi chú: bước nhảy hiện tại chỉ nằm ở **giới hạn** gia tốc; gia tốc setpoint vẫn tăng từ từ do jerk limit (với MPC_JERK_AUTO = 4 m/s³, từ 1,73 lên 5,66 m/s² mất khoảng 1 s). Ramp theo khoảng cách chủ yếu làm hành vi dễ đoán và tính toán nhất quán. Một biến thể là ramp theo mức khẩn cấp u = v∥ / v_b(d_stop, a_normal) (u ≤ 1: gia tốc bình thường đủ dừng; u > 1: tăng dần lên a_max), tránh phanh gắt khi UAV bay chậm ở gần vật cản; ramp theo khoảng cách đơn giản hơn nên nên làm trước. Cùng hàm ramp dùng cho Manual (đề xuất M-F).

### 8.5 Đề xuất A-D — Các sửa nhỏ

- **A10:** gọi bản 5 tham số với CP_AUTO_DIST, hoặc xóa tham số và ghi rõ Auto dùng CP_DIST.

- **A12:** dùng vận tốc đo làm hướng bay khi |v| > 0,5 m/s, hoặc xét cả hai hướng và lấy kết quả nhỏ hơn.

- **A13:** bin "không biết" trong nón và nằm trong FOV → giới hạn tốc độ như có vật cản ở cực đại tầm đo gần nhất còn biết, hoặc dừng theo quy tắc CP_GO_NO_DATA của Manual.

- **A14:** ghi vào tài liệu vận hành: "RTL không được Collision Prevention bảo vệ; đặt độ cao RTL trên vật cản".

## 9. Kiểm thử SITL và lộ trình refactor

Mọi đề xuất ở mục 4, 6, 8 cần được xác nhận trong SITL trước khi bay thật. Để việc nâng phiên bản PX4 không xung đột nhiều, logic mới nên đặt trong một thư viện riêng, chỉ móc vào upstream vài dòng.

### 9.1 Kết quả đã có (theo báo cáo cũ)

| Nội dung | Kết quả |
|---|---|
| functional-CollisionPrevention | 27 test đạt, gồm 4 test mới cho calculateSafeVelocity() |
| unit-ObstacleMath | 6 test đạt |
| Mô phỏng mất LiDAR (SIM_GZ_LIDAR_F) | Đã triển khai |
| Auto Mission trong Gazebo | Đã mô phỏng, thiếu kiểm thử chuyển mode |
| Bay thật | Chưa thực hiện |

### 9.2 Kịch bản SITL cần chạy

Khởi động make px4_sitl gz_x500_lidar_2d, đặt CP_AUTO_EN 1, CP_DIST 2, CP_GUIDE_ANG 0. Quan sát vehicle_status, trajectory_setpoint, obstacle_distance_fused, vehicle_attitude, mavlink_log.

| # | Kịch bản | Kỳ vọng | Kiểm tra khuyết điểm |
|---|---|---|---|
| 1 | Auto bay thẳng vào tường | Phanh, dừng trước CP_DIST, chuyển mode | A1, A5, A8 |
| 2 | SIM_GZ_LIDAR_F = 1 giữa mission | Dừng ngay, sau ~1 s vào AUTO_LOITER | A7 |
| 3 | Hold → Mission khi LiDAR vẫn mất | Không đi tiếp, bị kéo lại Hold | A2, A6 |
| 4 | Tăng tốc rồi phanh trên nền phẳng, ở 1 m và 3 m | Không có vật cản giả từ mặt đất | D6 |
| 5 | Bay ngang song song tường ở 1,5 m | Không critical | A3 |
| 6 | Manual: đẩy stick về tường rồi thả | Phanh và dừng trước tường | M2 |
| 7 | Bay mission tới điểm gần vật cản, sau đó tới waypoint bình thường | Không gửi lệnh đổi mode nhầm | A1 |
| 8 | RTL đi qua vật cản | CP không can thiệp (đúng thiết kế) | A14 |
| 9 | Cất cánh Position cạnh tường, gió ngang | Không giật ngang, không Hold khi còn sát đất | M6, 4.5 |

### 9.3 Kiến trúc thư viện đề xuất

src/lib/collision_stop/├── ObstacleMap.hpp               struct thuần: 72 bin, trạng thái, timestamp├── SensorFusion.{hpp,cpp}        lidar / distance_sensor → ObstacleMap  (mục 4)├── StopLimiter.{hpp,cpp}         map + hướng bay + vận tốc → SafeVelocityResult (nón + hành lang, mục 8.3)├── BrakeStateMachine.{hpp,cpp}   trạng thái, mất dữ liệu, Hold (mục 8.2), thời gian truyền vào├── CollisionStopAuto.{hpp,cpp}   adapter cho FlightTaskAuto├── CollisionStopManual.{hpp,cpp} adapter cho stick (giai đoạn sau)└── test/

- Các lớp thuần (ObstacleMap, StopLimiter) không include uORB, không gọi hrt_absolute_time(), nên test được bằng gtest.

- Móc vào upstream tối đa vài dòng mỗi nơi (FlightTaskAuto, CMake), lưu dưới dạng patch series.

- Không làm module daemon riêng: thêm độ trễ, phải thêm message, thêm kiểu lỗi "module không chạy".

### 9.4 Thứ tự làm

- Dựng ObstacleMap + StopLimiter, chuyển nguyên calculateSafeVelocity() và 4 test cũ (hành vi không đổi).

- Tách BrakeStateMachine, áp dụng Hold thay POSCTL (Đề xuất A-A).

- Thay khoảng 120 dòng trong FlightTaskAuto bằng lời gọi CollisionStopAuto; thêm ràng buộc góc, bảo vệ phanh khẩn cấp và ramp góc phanh (A-C).

- Thêm nón + hành lang và bin ≤ min_distance = critical (A-B), kèm 5 test.

- Tách SensorFusion: lọc thân UAV, lọc mặt đất, chế độ bay thấp (mục 4).

- Sau cùng mới đưa Manual về thư viện chung (M-A, M-B, M-D); hành vi sẽ khác upstream, cần test lại.

## 10. Kết luận

Lớp CP hiện tại đáp ứng mục tiêu dừng trước vật cản trong môi trường mô phỏng: Auto giới hạn vận tốc và dừng khi d_stop ≤ 0, Manual giảm gia tốc stick và đẩy ngược khi vào vùng CP_DIST, cả hai dừng khi mất dữ liệu. Khối xử lý dữ liệu được chấp nhận cho giai đoạn mô phỏng LiDAR 2D.

Ba nhóm vấn đề cần giải quyết trước khi bay thật:

- **Dữ liệu thực tế:** vùng chết của thân UAV, mặt đất giả khi nghiêng, nhiễu theo thời gian và nhiều nguồn dữ liệu (mục 4, đề xuất 1–5).

- **Manual khi thả stick:** CP không phanh, UAV chỉ dừng nhờ drag với quãng 1,4–3,9 m tùy tốc độ (mục 5.9, đề xuất M-B, M-F).

- **Auto sau khi dừng:** cờ trạng thái kẹt và lệnh POSCTL nhầm; thay bằng máy trạng thái dừng → Hold, chọn bin theo nón + hành lang, ramp góc phanh (mục 8).

Các đề xuất được sắp xếp theo lộ trình ở mục 9.4 và cần được kiểm chứng bằng các kịch bản SITL ở mục 9.2 trước khi thử trên phần cứng.

## 11. Tài liệu tham khảo

- Mã nguồn: KoiN251/px4-collision-prevention-auto, nhánh feature/cp-stop-only.

- PX4 Collision Prevention (docs v1.15)

- ArduPilot Proximity Sensors — vùng loại trừ PRX_IGN_ANG/WID, PRX_IGN_GND

- ArduPilot forum — LiDAR 360° ignore angle, dao động khi bay thấp

- ArduPilot forum — proximity khi cất/hạ cánh, AVOID_ALT_MIN, PRX_IGN_GND

- LIDAR-based Stabilization, Navigation and Localization for UAVs Operating in Dark Indoor Environments (lọc điểm gần theo bán kính thân)

- UAVs Beneath the Surface: Cooperative Autonomy for Subterranean Search and Rescue in DARPA SubT (lọc nhiễu theo cường độ)

- Báo cáo cũ: Báo cáo CP Manual PX4 (17/09/2026) và Báo cáo tóm tắt PX4 Collision Prevention Auto (13/09/2026).
