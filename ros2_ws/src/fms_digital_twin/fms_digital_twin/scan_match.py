"""Khớp LiDAR 2D vào bản đồ quét (dùng chung cho agv_real và localizer)."""
import math
from pathlib import Path

import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt, label

from fms_digital_twin.twin_config import wrap

# Vị trí rplidar_link trên base_link của TurtleBot 4 Standard (URDF)
LIDAR_X, LIDAR_YAW = -0.04, math.pi / 2
SELF_RADIUS = 0.19        # tia gần tâm hơn mức này là chạm vào chính robot
WALL_TOL = 0.10           # tia cách mép tường dưới mức này là khớp


def scan_points(msg, correction=(0.0, 1.0, 0.0)):
    """LaserScan -> toạ độ (x, y) trong base_link, đã hiệu chỉnh khoảng cách, bỏ tia hỏng và tia chạm chính robot."""
    r = np.asarray(msg.ranges, dtype=float)
    a = msg.angle_min + np.arange(len(r)) * msg.angle_increment + LIDAR_YAW
    ok = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
    r = correction[0] + correction[1] * r + correction[2] * r * r
    x, y = LIDAR_X + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
    keep = np.hypot(x, y) > SELF_RADIUS
    return x[keep], y[keep]


def tf_xyyaw(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    return t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


class WallMap:
    """Khoảng cách có dấu (m) tới mép tường bao vùng trống chứa điểm (x, y) của bản đồ quét."""

    def __init__(self, yaml_path, x, y):
        info = yaml.safe_load(Path(yaml_path).read_text())
        raw = (Path(yaml_path).parent / info['image']).read_bytes()
        fields, pos = [], 0
        while len(fields) < 4:                       # tiêu đề PGM: P5 rộng cao max
            end = raw.index(b'\n', pos)
            fields += raw[pos:end].split(b'#')[0].split()
            pos = end + 1
        if fields[0] != b'P5':
            raise ValueError(f'{yaml_path}: chỉ hỗ trợ PGM nhị phân (P5)')
        w, h = int(fields[1]), int(fields[2])
        img = np.frombuffer(raw, np.uint8, w * h, pos).reshape(h, w)[::-1]   # hàng 0 = y nhỏ nhất
        self.res, (self.ox, self.oy) = float(info['resolution']), info['origin'][:2]
        occ = img / 255.0 if info.get('negate') else (255 - img) / 255.0
        free = occ < info['free_thresh']
        c, r = int((x - self.ox) / self.res), int((y - self.oy) / self.res)
        if not (0 <= r < h and 0 <= c < w and free[r, c]):
            raise ValueError('Ô xuất phát không nằm trong vùng trống của bản đồ quét')
        regions, _ = label(free)
        inside = regions == regions[r, c]
        self.d = (distance_transform_edt(inside) - distance_transform_edt(~inside)) * self.res
        self.gy, self.gx = np.gradient(self.d, self.res)

    def _cells(self, X, Y):
        h, w = self.d.shape
        return (np.clip(((Y - self.oy) / self.res).astype(int), 0, h - 1),
                np.clip(((X - self.ox) / self.res).astype(int), 0, w - 1))

    def score(self, pose, x, y):
        """Tỉ lệ tia (toạ độ x, y trong base_link) chạm đúng mép tường."""
        return float((np.abs(self._ends(pose, x, y)) < WALL_TOL).mean())

    def _ends(self, pose, x, y):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return self.d[self._cells(pose[0] + c * x - s * y, pose[1] + s * x + c * y)]

    def wall_distance(self, pose):
        return float(self.d[self._cells(np.array(pose[0]), np.array(pose[1]))])

    def plausibility(self, pose, x, y):
        """Như score nhưng trừ điểm tia "xuyên tường" (vật mới trong phòng thì không bị trừ)."""
        d = self._ends(pose, x, y)
        return float((np.abs(d) < WALL_TOL).mean() - (d < -0.3).mean())

    def global_search(self, x, y):
        """Tìm robot trên TOÀN bản đồ từ một lần quét, không cần vị trí đầu.

        Duyệt thô (0.2 m, 5 độ) trên vùng trống rồi tinh chỉnh các ứng viên tốt nhất.
        Trả về [(điểm, (x, y, yaw)), ...] giảm dần, các vị trí khác nhau rõ rệt.
        """
        step = max(1, len(x) // 120)
        xs, ys = x[::step], y[::step]
        rows, cols = np.where(self.d > 0.15)
        k = max(1, round(0.2 / self.res))
        keep = (rows % k == 0) & (cols % k == 0)
        px = self.ox + (cols[keep] + 0.5) * self.res
        py = self.oy + (rows[keep] + 0.5) * self.res
        cost = np.exp(-self.d ** 2 / (2 * 0.12 ** 2)) - 0.5 * (self.d < -0.3)
        coarse = []
        for a in np.radians(np.arange(0, 360, 5)):
            c, s = math.cos(a), math.sin(a)
            v = cost[self._cells(px[:, None] + c * xs - s * ys, py[:, None] + s * xs + c * ys)].mean(1)
            coarse += [(v[i], px[i], py[i], a) for i in np.argsort(-v)[:8]]
        coarse.sort(reverse=True)
        found = []
        for _, X, Y, a in coarse[:80]:
            pose = self.refine((X, Y, a), x, y)
            if pose is None or self.wall_distance(pose) < 0.1:
                continue
            found.append((self.plausibility(pose, x, y), pose))
        found.sort(key=lambda f: -f[0])
        distinct = []
        for sc, p in found:
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) > 0.4 or abs(wrap(p[2] - q[2])) > 0.35 for _, q in distinct):
                distinct.append((sc, p))
        return distinct

    def scale_error(self, pose, x, y):
        """Tỉ lệ khoảng cách LiDAR còn lệch so với bản đồ (0.01 = cần nhân thêm 1.01). None nếu chỗ này không đủ tường để đo."""
        X0, Y0, a, k = *pose, 0.0
        for gate in (0.3, 0.3, 0.2, 0.15, 0.15):
            c, s = math.cos(a), math.sin(a)
            ux, uy = c * (x - LIDAR_X) - s * y, s * (x - LIDAR_X) + c * y       # từ LiDAR tới điểm chạm
            rx, ry = c * LIDAR_X + (1 + k) * ux, s * LIDAR_X + (1 + k) * uy
            q = self._cells(X0 + rx, Y0 + ry)
            e, gx, gy = self.d[q], self.gx[q], self.gy[q]
            ok = np.abs(e) < gate
            if ok.sum() < 100:
                return None
            J = np.stack([gx, gy, gy * rx - gx * ry, gx * ux + gy * uy], axis=1)[ok]
            cov = np.linalg.pinv(J.T @ J)
            if 0.05 * math.sqrt(cov[3, 3]) > 0.0015:
                return None
            dx, dy, da, dk = -cov @ (J.T @ e[ok])
            X0, Y0, a, k = X0 + dx, Y0 + dy, a + da, k + dk
        return float(k) if abs(k) < 0.05 else None

    def refine(self, pose, x, y):
        """Gauss-Newton đưa các tia về đúng mép tường; tia xa tường (người, xe khác) bị bỏ."""
        X0, Y0, a = pose
        for gate in (0.5, 0.5, 0.35, 0.25, 0.15, 0.15, 0.15):
            c, s = math.cos(a), math.sin(a)
            rx, ry = c * x - s * y, s * x + c * y
            k = self._cells(X0 + rx, Y0 + ry)
            e, gx, gy = self.d[k], self.gx[k], self.gy[k]
            ok = np.abs(e) < gate
            if ok.sum() < 40:
                return None
            J = np.stack([gx, gy, gy * rx - gx * ry], axis=1)[ok]
            H = J.T @ J
            if np.linalg.eigvalsh(H[:2, :2])[0] < 0.03 * ok.sum():      # chỉ thấy 1 bức tường: không đủ
                return None
            dx, dy, da = np.linalg.solve(H + 1e-6 * np.eye(3), -J.T @ e[ok])
            X0, Y0, a = X0 + dx, Y0 + dy, a + da
        return X0, Y0, wrap(a)
