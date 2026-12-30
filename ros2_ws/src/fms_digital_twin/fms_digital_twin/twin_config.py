"""Cấu hình dùng chung cho Digital Twin: tìm thư mục HETHONG, đọc bản đồ,
quy đổi lưới FMS <-> toạ độ thế giới Gazebo, danh sách robot + màu.

Quy ước toạ độ (giữ nguyên quy ước của HETHONG):
    ô lưới (gx, gy)  ->  thế giới (gx * cell_m, gy * cell_m)
    hướng 'N' = +Y, 'E' = +X, 'S' = -Y, 'W' = -X
    yaw ROS (rad, 0 = +X, CCW) ;  góc la bàn FMS (độ, 0 = N, 90 = E)
"""
import json
import math
import os
import sys
from pathlib import Path

import yaml

HEADING_YAW = {'E': 0.0, 'N': math.pi / 2, 'W': math.pi, 'S': -math.pi / 2}
DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}

# Bảng màu định danh robot (thứ tự cố định, không xoay vòng) — dùng chung
# cho mô hình Gazebo và dashboard để nhìn là khớp xe nào với xe nào.
ROBOT_COLORS = ['#257de0', '#f47230', '#00b894', '#f2a600',
                '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
MAX_ROBOTS = len(ROBOT_COLORS)


def find_hethong(explicit=None):
    """Tìm thư mục HETHONG (chứa core/fleet_manager.py)."""
    candidates = []
    if explicit:
        candidates.append(Path(explicit))
    if os.environ.get('FMS_HETHONG_PATH'):
        candidates.append(Path(os.environ['FMS_HETHONG_PATH']))
    here = Path(__file__).resolve()
    for parent in [here, *here.parents]:
        candidates.append(parent / 'HETHONG')
    for c in candidates:
        if (c / 'core' / 'fleet_manager.py').is_file():
            return c.resolve()
    raise FileNotFoundError(
        'Không tìm thấy thư mục HETHONG. Đặt biến môi trường FMS_HETHONG_PATH '
        'hoặc truyền tham số hethong_path:=/duong/dan/HETHONG')


def resolve_map(hethong, map_arg):
    """map_arg có thể là đường dẫn tuyệt đối hoặc tên file trong HETHONG/map."""
    if not map_arg:
        map_arg = 'Macdinh.json'
    p = Path(map_arg)
    if not p.is_absolute():
        p = Path(hethong) / 'map' / map_arg
    if not p.is_file():
        raise FileNotFoundError(f'Không thấy bản đồ: {p}')
    return p


def load_map(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def load_real(map_path, hethong):
    """Đọc <map>.real.yaml: vị trí của lưới trên bản đồ quét (dùng cho sim:=real)."""
    path = Path(map_path).with_suffix('.real.yaml')
    if not path.is_file():
        raise FileNotFoundError(f'sim:=real cần file {path}')
    real = yaml.safe_load(path.read_text(encoding='utf-8'))
    for folder in (path.parent, Path(hethong).parent):
        scan = folder / real['scan_map']
        if scan.is_file():
            real['scan_map'] = str(scan.resolve())
            return real
    raise FileNotFoundError(f"Không thấy bản đồ quét {real['scan_map']} (cạnh file bản đồ hoặc ở thư mục gốc repo)")


def load_axes(map_path, map_data, cell_m):
    """Vị trí (m) của từng cột và từng hàng. Lưới không đều thì đọc col_x, row_y trong .real.yaml."""
    w, h = grid_size(map_data)
    path = Path(map_path).with_suffix('.real.yaml')
    real = yaml.safe_load(path.read_text(encoding='utf-8')) if path.is_file() else {}
    if 'col_x' not in real:
        return [i * cell_m for i in range(w)], [i * cell_m for i in range(h)]
    xs, ys = [float(v) for v in real['col_x']], [float(v) for v in real['row_y']]
    if len(xs) != w or len(ys) != h:
        raise ValueError(f'{path}: col_x/row_y không khớp số cột/hàng của bản đồ')
    return xs, ys


def lidar_correction(config_dir, ns, scan_map=''):
    """[a, b, c] của robot trong config/lidar_calibration.yaml, đã nhân tỉ lệ riêng của bản đồ quét."""
    table = yaml.safe_load((Path(config_dir) / 'lidar_calibration.yaml').read_text(encoding='utf-8'))
    ns = ns.strip('/')
    scale = float(table.get('map_scale', {}).get(Path(scan_map).stem, {}).get(ns, 1.0))
    return [scale * float(v) for v in table.get(ns, (0.0, 1.0, 0.0))]


def rviz_view(share, scan_map):
    name = Path(scan_map).stem
    return name if (Path(share) / 'rviz' / f'{name}.rviz').is_file() else 'localization'


def real_ns_map(real, robots):
    """'robot1,robot3' -> {'ESP01': 'robot1', 'ESP03': 'robot3'} theo start_poses của .real.yaml."""
    by_ns = {v['ns']: name for name, v in real['start_poses'].items()}
    wanted = [r.strip().strip('/') for r in robots.split(',') if r.strip()]
    unknown = [r for r in wanted if r not in by_ns]
    if unknown or not wanted:
        raise ValueError(f'robots:={robots} không hợp lệ, chọn trong: {", ".join(by_ns)}')
    return {by_ns[r]: r for r in wanted}


def robot_list(map_data, count, ns_map=None):
    """Danh sách robot [(name, ns, gx, gy, heading, color)] lấy từ start_poses của bản đồ."""
    starts = map_data.get('start_poses') or {}
    names = sorted(starts)
    if not names:
        raise ValueError('Bản đồ không có start_poses — hãy đặt vị trí xuất phát trong Map Editor.')
    if ns_map:                       # robot thật: chỉ các xe được chọn, node ở /fms/<robot>
        names = [n for n in names if n in ns_map]
        count = len(names)
    count = max(1, min(int(count), len(names), MAX_ROBOTS))
    out = []
    for i, name in enumerate(names[:count]):
        gx, gy, h = starts[name]
        out.append({'name': name, 'ns': f'fms/{ns_map[name]}' if ns_map else f'tb{i + 1}', 'x': int(gx), 'y': int(gy),
                    'heading': str(h).upper(), 'color': ROBOT_COLORS[i]})
    return out


def grid_size(map_data):
    w = map_data.get('grid_width', map_data.get('grid_size', 11))
    h = map_data.get('grid_height', map_data.get('grid_size', 11))
    return int(w), int(h)


def yaw_to_compass_deg(yaw):
    """yaw ROS -> góc la bàn FMS (0=N, 90=E)."""
    return (90.0 - math.degrees(yaw)) % 360.0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def import_hethong(hethong):
    """Đưa HETHONG vào sys.path (chỉ đọc, không sửa file nào của HETHONG)."""
    p = str(Path(hethong).resolve())
    if p not in sys.path:
        sys.path.insert(0, p)
    return p
