# Điều phối đội TurtleBot 4 trong kho hàng (ROS 2 + Zenoh)

Khoá luận tốt nghiệp: hệ thống quản lý đội xe (FMS) cho nhiều **TurtleBot 4** chạy chung một kho. Hệ thống tự chia đơn hàng,
tìm đường cho nhiều xe cùng lúc, tránh va chạm, định vị từng xe bằng LiDAR và theo dõi tất cả trên một trang web.

![ros2](https://img.shields.io/badge/ROS%202-Jazzy-blue) ![gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange) ![ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420)

| Chức năng | Cách làm |
|---|---|
| Chia đơn | PSO hoặc Hungarian |
| Tìm đường nhiều xe | Cooperative A* trên lưới một chiều |
| Tránh va chạm | Khoá ô trước khi đi, phanh theo khoảng cách, dừng khi LiDAR thấy vật cản |
| Định vị | Khớp LiDAR vào bản đồ quét, tự tìm vị trí ban đầu, bám bằng EKF |
| Kết nối robot | Zenoh bridge qua Wi-Fi |
| Vận hành | Dashboard web, RViz, log từng phiên chạy |

![Lưới 4x4 trên bản đồ thật](HETHONG/map/warehouse2_4x4.png)

**Chọn phần bạn cần:**
- Chưa có robot, chỉ muốn xem hệ thống chạy: [mục 1](#1-cài-đặt-trên-laptop) rồi [mục 2](#2-chạy-mô-phỏng-không-cần-robot).
- Chạy TurtleBot 4 thật: mục 1, [mục 3](#3-chuẩn-bị-robot-thật-làm-một-lần) rồi [mục 4](#4-chạy-robot-thật).

---

## 1. Cài đặt trên laptop

Cần **Ubuntu 24.04** và **ROS 2 Jazzy** (cài gói `ros-jazzy-desktop` theo
[hướng dẫn chính thức](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)). Windows chỉ chạy được phần mô phỏng, qua WSL2.

```bash
sudo apt update
sudo apt install -y git python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml \
  ros-jazzy-ros-gz ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-turtlebot4-navigation \
  ros-jazzy-sensor-msgs-py ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-turtlebot4-viz

git clone https://github.com/PhamVietDan/KLTN2027-Turtlebot-4-.git
cd KLTN2027-Turtlebot-4-
```

Không cần build tay: hai script `run_digital_twin.sh` và `run_dashboard.sh` tự build mỗi lần chạy.

---

## 2. Chạy mô phỏng (không cần robot)

```bash
./run_digital_twin.sh                      # Gazebo, 5 robot
./run_digital_twin.sh sim:=kinematic       # không cần Gazebo, chạy được trên máy yếu
```

Mở **http://localhost:8080** rồi bấm **Khởi động**. Dừng bằng Ctrl+C ở terminal.

Mô phỏng đúng lưới 4x4 dùng cho robot thật (chỉ chạy với `kinematic`):

```bash
./run_digital_twin.sh sim:=kinematic map:=warehouse2_4x4.json cell_m:=0.55
```

Các tham số hay dùng, viết ngay sau script:

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `sim` | `gazebo` | `gazebo` hoặc `kinematic` (`real` là robot thật, xem mục 4) |
| `map` | `Macdinh.json` | Tên file trong `HETHONG/map/` |
| `robot_count` | `5` | Số robot |
| `algorithm` | `ca_pso` | `ca_pso`, `ca_pso_distance`, `ca_hungarian`, `a_pso` |
| `cell_m` | `0.5` | Kích thước ô (m) |
| `linear_speed` | `0.25` | Tốc độ (m/s) |
| `gui` | `true` | `false`: Gazebo không mở cửa sổ |
| `lidar` | `true` | `false`: tắt LiDAR nếu máy lỗi đồ hoạ |
| `autostart` | `false` | `true`: tự bắt đầu, không cần bấm nút |
| `http_port` | `8080` | Cổng dashboard |

---

## 3. Chuẩn bị robot thật (làm một lần)

Laptop nói chuyện với từng robot qua **Zenoh bridge**. Phần này dùng repo
[turtlebot4_zenoh_setup](https://github.com/longnp54/turtlebot4_zenoh_setup).

1. Tải `zenoh-bridge-ros2dds` **1.9.0** theo README của repo đó: bản `amd64` cài trên laptop, bản `arm64` để ở thư mục `~/`.
2. Tải repo về đúng chỗ mà dashboard tìm:
   ```bash
   mkdir -p ~/ros2_ws && cd ~/ros2_ws
   git clone https://github.com/longnp54/turtlebot4_zenoh_setup.git
   ```
   Để ở chỗ khác thì đặt `export TB_SCRIPT=/duong/dan/laptop/tb_all.sh` trước khi chạy dashboard.
3. Cài lên từng robot, mỗi robot một tên. Đọc README của repo đó trước, vì script này đổi cấu hình mạng và giờ của robot:
   ```bash
   cd ~/ros2_ws/turtlebot4_zenoh_setup
   ./turtlebot4/deploy_robot.sh <IP_ROBOT> /robot1
   ```
4. Mở `laptop/tb_all.sh`, sửa danh sách `ROBOTS` cho đúng tên và IP robot của bạn.
5. Kiểm tra kết nối. Mở một terminal chạy bridge:
   ```bash
   bash ~/ros2_ws/turtlebot4_zenoh_setup/laptop/tb_all.sh robot1
   ```
   Mở terminal khác, đứng ở thư mục repo này:
   ```bash
   source /opt/ros/jazzy/setup.bash
   export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   export CYCLONEDDS_URI=file://$PWD/ros2_ws/src/fms_digital_twin/config/cyclonedds_multi.xml
   ros2 topic hz /robot1/scan --no-daemon
   ```
   Có tần số là được. Xong thì Ctrl+C cả hai.

> Bản đồ `warehouse2` và số hiệu chỉnh LiDAR trong repo là của **phòng và 5 robot của nhóm**.
> Phòng khác hoặc robot khác thì quét bản đồ và tạo lưới theo [mục 7](#7-dùng-cho-phòng-khác-hoặc-robot-khác).

---

## 4. Chạy robot thật

### Trước khi chạy
- **Undock** mọi robot, vì trên dock LiDAR có thể tắt. Đặt robot ở đâu trong phòng cũng được, cách tường và cách nhau từ 40 cm.
- **Dọn trống phòng.** LiDAR quét ở độ cao khoảng 19 cm nên **không thấy vật thấp hơn**. Hai thùng carton phải đúng chỗ như trong bản đồ.
- **Luôn có người đứng cạnh.** Nút dừng khẩn cấp đi qua Wi-Fi nên có thể trễ hoặc mất.
- Robot không tham gia thì mang ra khỏi sân. Lần đầu chỉ chạy **một** robot.

### Các bước
```bash
./run_dashboard.sh
```
Trình duyệt mở **http://localhost:8080**. Trong khung **Hệ thống**:

1. Chọn robot và bản đồ (mặc định `warehouse2_4x4`).
2. Bấm **Bật tất cả**, hoặc bật lần lượt **Zenoh TB**, **Localizer**, **FMS**. Robot vẫn đứng yên.
3. Chờ mọi xe có vị trí, rồi **so với chỗ đứng thật**. Xe nào sai hoặc ghi "không chắc vị trí" thì bấm **Đặt vị trí**,
   nhấn vào chỗ robot đang đứng, kéo theo hướng đầu xe rồi thả.
4. Bấm **▶ Khởi động**. **Từ lúc này robot chạy thật:** từng xe về ô xuất phát, đủ xe thì bắt đầu giao hàng.

| Nút | Tác dụng |
|---|---|
| **Về xuất phát** | Chỉ đưa xe về ô xuất phát, không giao hàng |
| **Mở RViz** | Xem bản đồ, tia LiDAR, làn đường và robot; mở lúc nào cũng được |
| **Dừng khẩn cấp** | Phanh toàn đội |
| **Tắt tất cả** | Phanh đội xe rồi tắt mọi phần |

Trên bản đồ: **R** là ô xuất phát, **P** là chỗ lấy hàng, **C** và **D** là chỗ trả hàng.

Robot tự dừng khi có vật cản, mất LiDAR, mất định vị hoặc lệch làn, và **tự chạy tiếp** khi hết lý do.
Muốn bước vào sân thì bấm **Dừng khẩn cấp** trước.

### Chạy bằng lệnh, không dùng dashboard để bật
```bash
# Terminal 1: kết nối robot
bash ~/ros2_ws/turtlebot4_zenoh_setup/laptop/tb_all.sh robot1 robot2

# Terminal 2: định vị + FMS (đứng ở thư mục repo này)
source /opt/ros/jazzy/setup.bash
(cd ros2_ws && colcon build)
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$PWD/ros2_ws/src/fms_digital_twin/config/cyclonedds_multi.xml
ros2 launch fms_digital_twin digital_twin.launch.py sim:=real map:=warehouse2_4x4.json \
  robots:=robot1,robot2 rviz:=true
```
Sau đó mở http://localhost:8080 và làm tiếp từ bước 3 ở trên.

---

## 5. Chỉ xem định vị trên RViz

Phần này không điều khiển robot. Cần bridge đang chạy (terminal 1 ở trên), và một terminal đã `source` và `export` như terminal 2:

```bash
ros2 launch fms_digital_twin localization.launch.py robots:=robot1 map:=warehouse2_4x4.json view:=warehouse2
```

Chấm LiDAR phải nằm trùng lên tường. Nếu RViz ghi `mo ho`, bấm **2D Pose Estimate** rồi kéo mũi tên tại chỗ robot đang đứng.

---

## 6. Xem log một phiên chạy

Mỗi lần bật FMS tạo một thư mục `logs/<ngày_giờ>/`:

| File | Nội dung |
|---|---|
| `summary.txt` | **Xem trước:** số đơn, robot hay đứng ở trạm nào, bao lâu, vì sao |
| `stops.csv` | Từng lần đứng yên từ 3 giây |
| `robots.csv` | Vị trí, trạng thái, độ khớp LiDAR, mỗi giây một lần |
| `events.log` | Toàn bộ nhật ký FMS |
| `tb.log`, `loc.log`, `fms.log` | Dòng in ra của từng phần, khi bật từ dashboard |

---

## 7. Dùng cho phòng khác hoặc robot khác

Làm lần lượt: quét phòng, tạo lưới, hiệu chỉnh LiDAR. Dời thùng hoặc vật cản lớn cũng phải quét lại.

### 7.1. Quét bản đồ phòng

Quét bằng **một** robot, lái tay, SLAM chạy trên laptop. Ví dụ dưới dùng `robot2`; dùng robot khác thì đổi tên ở mọi lệnh.
Nên chọn robot có LiDAR đo đúng nhất (trong 5 robot của nhóm là robot2 hoặc robot4), vì LiDAR đọc sai thì cả bản đồ bị dài ra hoặc ngắn lại.

**Chuẩn bị**

- Tắt dashboard, FMS và Localizer. Undock robot, cất các robot khác ra ngoài.
- Đặt thùng và vật cản đúng chỗ sẽ dùng khi chạy thật, đóng cửa, không để người đi lại trong phòng.
- Đo sẵn chiều dài và chiều rộng phòng bằng thước để đối chiếu.

**Terminal 1: kết nối robot**

```bash
bash ~/ros2_ws/turtlebot4_zenoh_setup/laptop/tb_all.sh robot2
```

**Terminal 2, 3, 4, 5:** mở ở thư mục gốc repo và chạy trước trong **mỗi** terminal:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$PWD/ros2_ws/src/fms_digital_twin/config/cyclonedds_multi.xml
```

**Terminal 2: SLAM** (không thêm `use_sim_time:=true` khi dùng robot thật)

```bash
ros2 launch turtlebot4_navigation slam.launch.py namespace:=/robot2
```

**Terminal 3: xem bản đồ đang quét**

```bash
ros2 launch turtlebot4_viz view_navigation.launch.py namespace:=/robot2
```

**Terminal 4: lái robot** (bấm vào terminal này rồi giữ phím: `i` tiến, `,` lùi, `j`/`l` xoay, `k` dừng)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/robot2/cmd_vel \
  -p stamped:=true -p frame_id:=base_link -p speed:=0.2 -p turn:=0.35
```

**Cách lái để bản đồ đẹp**

1. Đi chậm một vòng dọc theo tường, xoay từ từ ở các góc.
2. Đi quanh từng thùng để LiDAR thấy đủ các mặt.
3. Quay về đúng chỗ xuất phát để SLAM khép vòng, rồi đứng yên vài giây.

**Kiểm tra trên RViz trước khi lưu**

- Mỗi bức tường chỉ có một nét. Tường bị đôi hoặc phòng bị cong thì quét lại.
- Dùng công cụ **Measure** đo chiều dài phòng và so với thước. Lệch vài cm là được, lệch hàng chục cm thì quét lại, đi chậm hơn hoặc đổi robot.

**Terminal 5: lưu bản đồ, khi SLAM vẫn đang chạy**

```bash
ros2 run nav2_map_server map_saver_cli -t /robot2/map -f phong --ros-args -p save_map_timeout:=10.0
```

Thấy `Map saved successfully` là đã có `phong.pgm` và `phong.yaml` ở thư mục gốc repo. Giữ nguyên định dạng `.pgm`, không đổi sang `.png`.

Trước khi tắt, ghi lại tọa độ nút (0,0) và các cột, hàng cho bước 7.2.

**Xong thì Ctrl+C mọi terminal**, nhất là SLAM và phần lái tay. Để chúng chạy tiếp sẽ tranh quyền điều khiển và định vị với dashboard.

### 7.2. Tạo lưới và hiệu chỉnh

1. **Tạo lưới:** chép `HETHONG/map/warehouse2_4x4.json` và `warehouse2_4x4.real.yaml` thành tên mới. Trong file `.real.yaml` mới, sửa:
   - `scan_map`, `grid_map`: tên file mới, ví dụ `phong.yaml` và `phong_4x4.json`.
   - `origin_x`, `origin_y`, `yaw_rad`: vị trí (m) của nút (0,0) và góc của hàng dưới cùng trên bản quét. Lấy tọa độ khi RViz ở bước 7.1 còn mở: chọn **Publish Point** rồi rê chuột trên bản đồ, tọa độ hiện ở thanh dưới cùng.
   - `col_x`, `row_y`: khoảng cách các cột và hàng (m).
   - `start_poses`: ô xuất phát của từng robot, kèm `x`, `y`, `yaw` tính theo công thức ở đầu file. Đầu xe hướng `N` thì `yaw = yaw_rad + 1.5708`.
   - `stations`: nút nào là trạm nào; giữ nguyên nếu dùng lại bố cục 4x4.
   - Tâm xe nên cách tường ít nhất 40 cm trên mọi làn.
2. **Hiệu chỉnh LiDAR:** sửa `ros2_ws/src/fms_digital_twin/config/lidar_calibration.yaml`. Chạy mục 5 và xem dòng `ti le con lech`:
   nếu một robot lệch đều quá 0.5% thì thêm nó vào `map_scale`, dưới tên bản quét mới (ví dụ `phong:`, giống khối `warehouse2:` có sẵn).
   Robot chưa có số thì được tính là 1.0; ví dụ lệch -1.3% thì ghi 0.987.
3. Chạy lại `./run_dashboard.sh`. Bản đồ mới tự hiện trong ô chọn bản đồ.

---

## 8. Lỗi thường gặp

| Hiện tượng | Cách xử lý |
|---|---|
| `Package 'fms_digital_twin' not found` | Chạy `source ros2_ws/install/setup.bash` ở terminal đó |
| `Permission denied` khi chạy script | `chmod +x run_digital_twin.sh run_dashboard.sh` |
| Cổng 8080 bị chiếm | Tắt dashboard cũ, hoặc `./run_dashboard.sh --port 8090` |
| Dashboard ghi "Đang chạy ở terminal khác" | Còn phiên cũ. Khi robot đang đứng yên: `pkill -INT -f "ros2 launch fms_digital_twin"`, rồi `pkill -f zenoh-bridge-ros2dds` |
| `chưa có /robotN/scan` | Bridge chưa bật, robot mất mạng, hoặc robot đang ở trên dock |
| Robot ghi "không chắc vị trí" | Phòng gần đối xứng: bấm **Đặt vị trí** để chỉ chỗ |
| Bấm **Khởi động** mà không xe nào chạy | Còn xe chưa có vị trí. Xem nhật ký ở cuối trang |
| Robot đứng im giữa chừng | Xem `summary.txt` và `stops.csv` của phiên đó |
| Gazebo đen màn hình hoặc bị tắt | Thêm `lidar:=false`, hoặc `gui:=false`, hoặc dùng `sim:=kinematic` |

---

## 9. Cấu trúc repo

```
├── run_dashboard.sh         # Chạy robot thật, bật mọi thứ từ web
├── run_digital_twin.sh      # Chạy mô phỏng
├── HETHONG/                 # Lõi điều phối: chia đơn, tìm đường, phanh, bản đồ, test
├── ros2_ws/src/fms_digital_twin/
│   ├── fms_digital_twin/
│   │   ├── panel.py             # Trang điều khiển: bật/tắt TB, Localizer, FMS, RViz
│   │   ├── fms_server.py        # FMS và dashboard
│   │   ├── ros2_gateway.py      # Cầu nối FMS với ROS 2
│   │   ├── localizer.py         # Định vị nhiều robot
│   │   ├── scan_match.py        # Khớp LiDAR vào bản đồ
│   │   ├── agv_real.py          # Lái TurtleBot 4 thật
│   │   ├── homing.py            # Đưa xe về ô xuất phát
│   │   ├── session_log.py       # Ghi log mỗi phiên
│   │   ├── agv_controller.py    # Lái xe trong mô phỏng
│   │   └── world_gen.py         # Sinh thế giới Gazebo từ bản đồ
│   ├── config/  launch/  rviz/  web/
├── warehouse2.pgm / .yaml   # Bản quét phòng thật
└── waypoints/               # Waypoint cho bộ điều phối của ROS2-Turtlebot4-Learning
```

Chạy test lõi điều phối: `python3 -m unittest discover -s HETHONG/tests`

Kiến trúc, topic và chi tiết kỹ thuật: [ros2_ws/README.md](ros2_ws/README.md).

## 10. Nguồn tham khảo

- [turtlebot4_zenoh_setup](https://github.com/longnp54/turtlebot4_zenoh_setup) và [localizer-tool](https://github.com/longnp54/localizer-tool): kết nối Zenoh và cách định vị nhiều robot.
- [ROS2-Turtlebot4-Learning](https://github.com/minhtoan-tran/ROS2-Turtlebot4-Learning): bố cục lưới 4x4 và số đo hiệu chỉnh LiDAR.
