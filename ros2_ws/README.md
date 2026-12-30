# FMS Digital Twin — ROS 2 Jazzy + Gazebo Harmonic

Bản sao số (digital twin) của hệ thống điều phối đội xe **HETHONG**: cùng lõi FMS
(FleetManager + CA* + PSO + tầng phanh runtime), cùng bản đồ mặc định, nhưng robot là
các xe vi sai kiểu **TurtleBot 4** chạy trong **Gazebo**, giao tiếp qua **ROS 2**, kèm
**web dashboard** theo dõi hệ thống.

> Hướng dẫn tải về và chạy nhanh: xem [README ở thư mục gốc](../README.md).

## 1. Kiến trúc

```
┌──────────────────────────── fms_server (ROS 2 node) ───────────────────────────┐
│  HETHONG (import nguyên bản, KHÔNG sửa file nào):                               │
│    config.settings (bản đồ)  ·  FleetManager  ·  CooperativePlanner (CA*)       │
│    PSO_TaskAllocator  ·  RuntimeBrakeMixin (!B/!K)  ·  VirtualGateway            │
│  + Ros2Gateway (kế thừa VirtualGateway, thay robot ảo bằng RobotLink ROS 2)     │
│  + HTTP server → web dashboard  http://localhost:8080                           │
└───────┬─────────────────────────────────────────────▲──────────────────────────┘
        │ /tbN/fms/cmd  (F, L, R, !B, !K, POS,x,y,h)  │ /tbN/fms/event (ONLINE, DONE…)
        ▼                                             │ /tbN/odom (pose thật)
┌──────────────── agv_controller ×N ("firmware số" của từng xe) ────────────────┐
│  Nhận lệnh lưới giống NMTDH_x.ino → bám vạch/tâm ô bằng odom → cmd_vel          │
└───────┬─────────────────────────────────────────────▲──────────────────────────┘
        │ /tbN/cmd_vel                                │ /tbN/odom, /tbN/scan
        ▼                    ros_gz_bridge            │
┌──────────────────────────── Gazebo Harmonic ───────────────────────────────────┐
│  world sinh tự động từ HETHONG/map/*.json: sàn kho, vạch dẫn đường, ô lấy hàng │
│  (kệ hàng), 36 ô giao hàng, tường bao, N robot TB4-like (DiffDrive, LiDAR 2D)  │
└────────────────────────────────────────────────────────────────────────────────┘
```

Vì sao gọi là digital twin: luồng lệnh và phản hồi giống hệt hệ thống thật
(batch `ESP01 FFLF` → `STEP` / `TURN` / `BATCH_DONE`). Chỉ cần thay tầng dưới cùng
(Gazebo ↔ TurtleBot 4 thật, chế độ `sim:=real`, xem mục 4) là FMS điều khiển được
xe thật mà không cần sửa lõi.

| Thành phần | File |
|---|---|
| Lõi điều phối + dashboard server | `src/fms_digital_twin/fms_digital_twin/fms_server.py` |
| Gateway ROS 2 (cùng giao diện VirtualGateway) | `src/fms_digital_twin/fms_digital_twin/ros2_gateway.py` |
| Firmware số trên mỗi xe | `src/fms_digital_twin/fms_digital_twin/agv_controller.py` |
| Điều khiển TurtleBot 4 thật | `src/fms_digital_twin/fms_digital_twin/agv_real.py` |
| Định vị nhiều robot thật + RViz | `src/fms_digital_twin/fms_digital_twin/localizer.py`, `scan_match.py` |
| Sinh world/robot SDF từ bản đồ | `src/fms_digital_twin/fms_digital_twin/world_gen.py` |
| Launch tổng | `src/fms_digital_twin/launch/digital_twin.launch.py` |
| Web dashboard | `src/fms_digital_twin/web/index.html` |

## 2. Cài đặt (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
# Gazebo Harmonic + cầu nối ROS 2 <-> Gazebo
sudo apt update
sudo apt install ros-jazzy-ros-gz

# Build workspace
cd KLTN2027-Turtlebot-4-/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

Package tự tìm thư mục `HETHONG` nằm cạnh `ros2_ws`. Nếu bạn di chuyển thư mục, đặt
`export FMS_HETHONG_PATH=/duong/dan/HETHONG` hoặc truyền `hethong_path:=...`.

## 3. Chạy

```bash
# Gazebo + 5 robot + bản đồ mặc định (HETHONG/map/Macdinh.json)
ros2 launch fms_digital_twin digital_twin.launch.py

# Mở dashboard:  http://localhost:8080   → bấm "Khởi động"
```

Một số tuỳ chọn:

```bash
ros2 launch fms_digital_twin digital_twin.launch.py robot_count:=3
ros2 launch fms_digital_twin digital_twin.launch.py algorithm:=ca_hungarian   # ca_pso | ca_pso_distance | ca_hungarian | a_pso
ros2 launch fms_digital_twin digital_twin.launch.py map:=map13x13.json        # bản đồ khác trong HETHONG/map
ros2 launch fms_digital_twin digital_twin.launch.py gui:=false                # Gazebo không giao diện (nhẹ máy)
ros2 launch fms_digital_twin digital_twin.launch.py lidar:=false              # bỏ LiDAR nếu GPU/driver lỗi render
ros2 launch fms_digital_twin digital_twin.launch.py autostart:=true           # tự khởi động điều phối
ros2 launch fms_digital_twin digital_twin.launch.py sim:=kinematic            # KHÔNG cần Gazebo (mô hình lý tưởng)
```

`sim:=kinematic` dùng cùng `agv_controller` và FMS, chỉ thay Gazebo bằng tích phân động học
lý tưởng. Chế độ này dùng để thử thuật toán nhanh hoặc chạy trên máy chưa cài Gazebo.

## 4. Robot thật (`sim:=real`)

### Cách nhanh: bật mọi thứ từ dashboard

```bash
./run_dashboard.sh          # ở thư mục gốc repo, mở http://localhost:8080
```

Khung **Hệ thống**: chọn robot và bản đồ, rồi bật lần lượt **Zenoh TB** → **Localizer** → **FMS** (hoặc **Bật tất cả**).
Bật các phần này robot vẫn đứng yên; robot chỉ chạy khi bấm **Khởi động** hoặc **Về xuất phát**.

- **Mở RViz**: bật/tắt lúc nào cũng được, cần Localizer đang chạy mới có bản đồ và robot.
- Đổi robot hoặc bản đồ: tắt hết các phần trước. Muốn tắt TB hoặc Localizer thì tắt FMS trước.
- Tắt FMS sẽ phanh toàn đội rồi mới tắt. Ctrl+C ở terminal thì tắt mọi thứ đã bật từ trang.
- Phần nào đang chạy ở terminal khác thì hiện "Đang chạy ở terminal khác" và phải tắt ở đó.
- `tb_all.sh` mặc định ở `~/ros2_ws/turtlebot4_zenoh_setup/laptop/`; chỗ khác thì đặt biến `TB_SCRIPT`.
- Mặc định chỉ mở được trên máy này. `--host 0.0.0.0` cho máy khác trong mạng xem **và điều khiển**, không có mật khẩu.
- FMS chạy nền ở cổng 8081. Code: `panel.py`.

### Log mỗi phiên chạy

Mỗi lần bật FMS là một thư mục mới `logs/<ngày_giờ>/` ở gốc dự án (không đưa lên git; đổi chỗ bằng biến môi trường `FMS_LOG_DIR`):

| File | Nội dung |
|---|---|
| `summary.txt` | Tổng kết: số đơn, và robot hay đứng yên ở trạm nào, bao lâu, vì sao. Xem file này trước |
| `stops.csv` | Từng lần robot đứng yên từ 3 giây: giờ, trạm, vị trí, thời gian, lý do |
| `robots.csv` | Mỗi giây: vị trí, trạng thái, độ khớp LiDAR của từng robot |
| `events.log` | Toàn bộ nhật ký FMS |
| `tb.log`, `loc.log`, `fms.log` | Dòng in ra của Zenoh TB, Localizer, FMS (khi bật từ dashboard) |

Trong `loc.log`, `ti le con lech` phải gần 0%. Nếu một robot thường xuyên lệch quá 0.5% thì chỉnh `map_scale` trong
[lidar_calibration.yaml](src/fms_digital_twin/config/lidar_calibration.yaml).

### Chạy bằng lệnh

Cần: Zenoh bridge tới robot đang chạy (`tb robot1`), bản đồ quét (`warehouse.yaml/.pgm`) và file
`<map>.real.yaml` cạnh bản đồ lưới (vị trí lưới trên bản đồ quét, ô xuất phát của từng robot).

```bash
ros2 launch fms_digital_twin digital_twin.launch.py sim:=real map:=warehouse2_4x4.json \
  robots:=robot1,robot2,robot3,robot4,robot5
```

Bản đồ lưới (`map:=`):

| File | Bản quét | Lưới |
|---|---|---|
| `warehouse2_4x4.json` (mặc định trên dashboard) | `warehouse2` | 4x4 làn một chiều quanh hai thùng, bố cục của repo ROS2-Turtlebot4-Learning |
| `kltn_v4_r2_4x4.json` | `kltn_arena_v4_r2` của repo đó | đúng toạ độ gốc của repo |
| `warehouse2_11x8.json` | `warehouse2` | 11x8, ô 52 cm |
| `warehouse_11x8.json` | `warehouse` (dài hơn phòng thật khoảng 1 m, không nên dùng) | 11x8, ô 55 cm |

Lưới 4x4 có cột/hàng không cách đều (`col_x`, `row_y` trong `.real.yaml`), chạy được với `sim:=real` và `sim:=kinematic`,
không chạy với Gazebo. R1..R5 = ô xuất phát của robot1..5, P = lấy hàng, C / D = trả hàng.

LiDAR từng robot được hiệu chỉnh khoảng cách theo `config/lidar_calibration.yaml` (số đo Day 08 của repo). Đổi robot hoặc
LiDAR thì phải đo lại rồi build lại. `localization:=amcl` không dùng được hiệu chỉnh này cho phần AMCL.

`robots:=` chỉ ghi các xe thật sự có mặt. Thêm `rviz:=true` để mở RViz.

1. Undock, đặt robot **ở đâu cũng được** trên bản đồ, tâm xe cách tường và cách xe khác từ 40 cm.
2. Chạy lệnh trên, mở http://localhost:8080. Robot đứng yên và tự tìm vị trí bằng LiDAR; bảng "Đội xe" phải hiện
   "Ngoài ô xuất phát, khớp ...%" cho mọi xe. Xe nào ghi "không chắc vị trí" thì bấm **Đặt vị trí**, nhấn vào chỗ robot
   đang đứng trên bản đồ, kéo theo hướng đầu xe rồi thả. So vị trí trên màn hình với thực tế trước khi chạy.
3. Bấm **Khởi động**: từng xe lần lượt về ô xuất phát (các xe khác đứng yên), đủ xe thì tự bắt đầu điều phối.
   **Về xuất phát**: chỉ đưa xe về, không điều phối. **Huỷ về xuất phát**: dừng lại. `autostart` bị bỏ qua ở chế độ này.

Còn xe chưa định vị thì FMS không cho xe nào về, vì xe đó có thể nằm trên đường đi. Gặp vật lạ quá 5 giây thì xe tìm
đường khác; thử 5 lần không được thì dừng và báo trong nhật ký. Sau khi đã bắt đầu điều phối, muốn đưa xe về ô xuất phát
thì tắt launch và chạy lại. Code: `homing.py` (tìm đường, thứ tự xe), `agv_real.py` (bám đường).

`cell_m` lấy từ `.real.yaml`. Mặc định 0.15 m/s và 0.5 rad/s.
`localization:=amcl` dùng AMCL như trước: khi đó phải đặt sẵn robot vào đúng ô xuất phát, lệch dưới 20 cm và 20 độ.

Robot tự dừng chờ khi mất định vị, mất LiDAR, có vật cản trước mặt, lệch làn, LiDAR không khớp bản đồ
hoặc trái với AMCL; hết lý do thì **tự chạy tiếp**. Nút dừng khẩn cấp trên dashboard đi qua Wi-Fi, không thay
được người đứng cạnh. LiDAR quét ở độ cao khoảng 19 cm nên **không thấy vật thấp hơn** (chân, hộp thấp, đế robot khác).

Vị trí: `localizer.py` (hoặc AMCL, chỉ cho vị trí thô) phát TF, `agv_real.py` khớp tia LiDAR vào mép tường để ra vị trí chính xác.

### Định vị và xem trên RViz (không cần FMS, không điều khiển robot)

```bash
ros2 launch fms_digital_twin localization.launch.py robots:=robot1
ros2 launch fms_digital_twin localization.launch.py robots:=robot1,robot2,robot3
```

Cách làm theo `pallet_localization` mà repo `turtlebot4_zenoh_setup` triển khai: robot tự tìm vị trí trên toàn
bản đồ từ LiDAR, rồi bám bằng EKF (odom + khớp LiDAR). Phòng gần đối xứng khi xoay 180 độ, nên nếu RViz ghi
`mo ho: can 2D Pose Estimate` thì bấm **2D Pose Estimate**, kéo mũi tên tại chỗ robot đang đứng, theo hướng đầu xe.
Nhiều robot chưa định vị thì điểm bấm được gán cho robot đầu tiên trong danh sách `robots`; đã định vị hết thì
gán cho robot gần điểm bấm nhất.

FMS (`sim:=real`) tự bật bộ định vị này. Nếu đã chạy launch này riêng thì mở FMS với `localization:=false`,
cùng `map:=`. Không chạy cùng AMCL của cùng robot.

### Bản đồ `warehouse2` và waypoint 4x4

[waypoints/grid_warehouse2_4x4.yaml](../waypoints/grid_warehouse2_4x4.yaml) là lưới cho `central_dispatcher.py` của
repo ROS2-Turtlebot4-Learning (V4), không phải map HETHONG; `digital_twin.launch.py` dùng `warehouse2_11x8.json` trên cùng bản quét.

```bash
ros2 launch fms_digital_twin localization.launch.py robots:=robot1 view:=warehouse2 waypoints:=$PWD/waypoints/grid_warehouse2_4x4.yaml
```

## 5. Quy đổi tỉ lệ

| Đại lượng | Hệ thống thật (HETHONG) | Digital twin |
|---|---|---|
| Kích thước ô | 15 cm | `cell_m` = 0.5 m (TB4 Ø34 cm) |
| Toạ độ | ô (x, y), N = +y | thế giới (x·cell_m, y·cell_m) |
| Ngưỡng phanh / nhả phanh | `config/simulation.json` | nhân theo tỉ lệ `cell_m / 15 cm` (giữ hành vi phanh) |
| Tốc độ | 25 cm/s | `linear_speed` 0.25 m/s, quay 90°/s |

## 6. Topic ROS 2

| Topic | Kiểu | Ý nghĩa |
|---|---|---|
| `/tbN/fms/cmd` | std_msgs/String | Lệnh FMS → xe (`F`, `L`, `R`, `!B`, `!K`, `POS,x,y,h`, `CLEAR`) |
| `/tbN/fms/event` | std_msgs/String | Xe → FMS (`ONLINE`, `DONE,F,x,y,h`, `POSACK,…`) |
| `/tbN/cmd_vel` | geometry_msgs/Twist | Vận tốc xuống Gazebo |
| `/tbN/odom` | nav_msgs/Odometry | Pose thật trong hệ world |
| `/tbN/scan` | sensor_msgs/LaserScan | LiDAR 2D (để mở rộng: SLAM, Nav2, tránh vật cản) |
| `/fms/state` | std_msgs/String (JSON) | Toàn bộ trạng thái FMS 5 Hz (để module khác dùng) |

Thử điều khiển tay 1 xe: `ros2 topic pub --once /tb1/fms/cmd std_msgs/String "data: 'FFR'"`

## 7. Hướng phát triển gợi ý cho khoá luận

1. **Robot thật**: đã có `sim:=real` (mục 4); có thể mở rộng chạy song song xe thật + xe Gazebo.
2. **Đồng bộ ngược thật → số**: đẩy pose xe thật vào Gazebo (set_pose) để twin phản ánh thực tế.
3. **Nav2 / SLAM** dựa trên `/tbN/scan` thay cho bám vạch lưới.
4. **Kịch bản & thống kê**: tái dùng `config/scenario.py`, `core/statistics.py` của HETHONG để so sánh
   thuật toán trên Gazebo so với VirtualRobotSim.
5. **Vật cản động / lỗi xe**: chèn vật cản, giả lập mất kết nối để kiểm tra tầng phanh và cơ chế phục hồi.
