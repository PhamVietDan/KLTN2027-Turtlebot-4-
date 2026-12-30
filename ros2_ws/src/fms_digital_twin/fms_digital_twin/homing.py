"""Đưa robot thật từ chỗ bất kỳ trên bản đồ quét về ô xuất phát (sim:=real).

Làn một chiều của FMS chỉ phủ phần có lưới, nên lúc đầu robot phải đi tự do trên bản đồ quét:
    Planner : tìm đường tránh tường và tránh các robot khác
    Homing  : cho TỪNG robot đi một, các xe còn lại đứng yên và được coi là vật cản.
              Xe chắn đường thì được dời tạm ra chỗ trống; gặp vật lạ thì tìm đường khác.
Toạ độ trong file này là mét, frame "map" của bản đồ quét.
"""
import heapq
import math
import time

import numpy as np

STEP = 0.10                      # m, độ phân giải tìm đường
WALL_HARD, WALL_TIGHT, WALL_SOFT = 0.36, 0.28, 0.50     # khoảng cách từ TÂM xe tới tường
ROBOT_HARD, ROBOT_SOFT = 0.50, 0.75                     # khoảng cách tâm - tâm giữa hai xe
MAX_FAILS = 5
MAX_MOVES = 20
STATUS_TIMEOUT = 3.0             # s không nghe trạng thái thì coi là mất robot
OBSTACLE_MEMORY = 40.0           # s nhớ chỗ có vật lạ


def _near_path(points, x, y):
    """Khoảng cách từ (x, y) tới đường gấp khúc."""
    best = math.inf
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        dx, dy = x1 - x0, y1 - y0
        n = dx * dx + dy * dy
        k = 0.0 if n == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / n))
        best = min(best, math.hypot(x0 + k * dx - x, y0 + k * dy - y))
    return best


class Planner:
    def __init__(self, walls, robot_hard=ROBOT_HARD):
        self.w = walls
        self.robot_hard = robot_hard     # nhỏ hơn khoảng cách giữa hai ô xuất phát kề nhau
        h, w = walls.d.shape
        k = max(1, round(STEP / walls.res))
        self.step = k * walls.res
        rows, cols = np.arange(k // 2, h, k), np.arange(k // 2, w, k)
        self.d = walls.d[np.ix_(rows, cols)]
        self.xs = walls.ox + (cols + 0.5) * walls.res
        self.ys = walls.oy + (rows + 0.5) * walls.res
        self.X, self.Y = np.meshgrid(self.xs, self.ys)

    def _cell(self, p):
        return (int(np.clip(round((p[1] - self.ys[0]) / self.step), 0, len(self.ys) - 1)),
                int(np.clip(round((p[0] - self.xs[0]) / self.step), 0, len(self.xs) - 1)))

    def _fields(self, start, others, wall):
        """(ô đi được, hệ số chi phí). Quanh chỗ đang đứng được nới để xe đang sát tường/sát xe khác thoát ra."""
        near = np.hypot(self.X - start[0], self.Y - start[1]) < 0.45
        lim = np.where(near, min(wall, self.w.wall_distance(start) - 0.04), wall)
        ok = (self.d >= lim) & (self.d > 0.15)
        cost = 1.0 + 5.0 * np.clip((WALL_SOFT - self.d) / WALL_SOFT, 0, 1)
        for x, y in others:
            r = np.hypot(self.X - x, self.Y - y)
            now = math.hypot(start[0] - x, start[1] - y)
            ok &= r >= np.where(near, min(self.robot_hard, now - 0.04), self.robot_hard)
            cost += 5.0 * np.clip((ROBOT_SOFT - r) / ROBOT_SOFT, 0, 1)
        return ok, cost

    def _search(self, start, goal, ok, cost):
        """Dijkstra từ start. goal=None: trả về bảng khoảng cách tới mọi ô."""
        s = self._cell(start)
        g = None if goal is None else self._cell(goal)
        if g is not None and not ok[g]:
            return None, None
        dist, prev, heap = {s: 0.0}, {}, [(0.0, s)]
        h, w = ok.shape
        while heap:
            c, n = heapq.heappop(heap)
            if n == g:
                break
            if c > dist[n]:
                continue
            for dr, dc, k in ((0, 1, 1.0), (0, -1, 1.0), (1, 0, 1.0), (-1, 0, 1.0),
                              (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)):
                m = n[0] + dr, n[1] + dc
                if 0 <= m[0] < h and 0 <= m[1] < w and ok[m]:
                    v = c + k * cost[m]
                    if v < dist.get(m, math.inf):
                        dist[m], prev[m] = v, n
                        heapq.heappush(heap, (v, m))
        return dist, prev

    def _gap(self, a, b, others):
        """Khoảng hở nhỏ nhất trên đoạn a-b, tính theo tỉ lệ của mức an toàn (1.0 = đúng WALL_SOFT / ROBOT_SOFT)."""
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.04))
        x, y = np.linspace(a[0], b[0], n), np.linspace(a[1], b[1], n)
        v = self.w.d[self.w._cells(x, y)].min() / WALL_SOFT
        for ox, oy in others:
            v = min(v, np.hypot(x - ox, y - oy).min() / ROBOT_SOFT)
        return float(min(v, 1.0))

    def plan(self, start, goal, others):
        """Đường [(x, y), ...] từ start tới goal, None nếu không có."""
        for wall in (WALL_HARD, WALL_TIGHT):
            ok, cost = self._fields(start, others, wall)
            dist, prev = self._search(start, goal, ok, cost)
            n = self._cell(goal)
            if dist is None or n not in dist:
                continue
            cells = [n]
            while n in prev:
                n = prev[n]
                cells.append(n)
            pts = [(float(self.xs[c]), float(self.ys[r])) for r, c in reversed(cells)]
            pts[0] = (float(start[0]), float(start[1]))
            pts = pts[:-1] + [(float(goal[0]), float(goal[1]))] if len(pts) > 1 else [pts[0], tuple(goal[:2])]
            # rút gọn: nối thẳng khi đoạn thẳng không hẹp hơn đường gốc
            gaps = [self._gap(a, b, others) for a, b in zip(pts, pts[1:])]
            out, i = [pts[0]], 0
            while i < len(pts) - 1:
                j = len(pts) - 1
                while j > i + 1 and self._gap(pts[i], pts[j], others) < min(gaps[i:j]) - 0.02:
                    j -= 1
                out.append(pts[j])
                i = j
            return out
        return None

    def parking(self, start, others, keep_clear, path):
        """Chỗ trống gần nhất để dời tạm một xe đang chắn đường `path`."""
        ok, cost = self._fields(start, others, WALL_HARD)
        dist, _ = self._search(start, None, ok, cost)
        for _, (r, c) in sorted((v, n) for n, v in dist.items()):
            x, y = float(self.xs[c]), float(self.ys[r])
            if (self.d[r, c] >= 0.45 and _near_path(path, x, y) >= 0.65
                    and all(math.hypot(x - a, y - b) >= 0.85 for a, b in others)
                    and all(math.hypot(x - a, y - b) >= 0.75 for a, b in keep_clear)):
                return x, y
        return None


class Homing:
    """Điều phối việc về ô xuất phát. `robots`: {tên: đối tượng có
        pose() -> (x, y, yaw) hoặc None, online, located, status_age(), note, go(id, path, yaw), stop(), keepalive()}
    """

    def __init__(self, planner, robots, goals, log):
        self.planner, self.robots, self.goals, self.log = planner, robots, goals, log
        self.active = False
        self.mover = None
        self.path = []
        self.parking = False         # mover đang được dời tạm, chưa về ô xuất phát
        self._reset()

    def _reset(self):
        self.job = getattr(self, 'job', 0)
        self.fails = self.moves = 0
        self.strange = []            # [(hết hạn, x, y)] vật lạ
        self.settle = 0.0

    def waiting(self):
        """Lý do chưa thể bắt đầu: {tên: lý do}."""
        out = {}
        for n, r in self.robots.items():
            if r.status_age() > STATUS_TIMEOUT:
                out[n] = 'không có tín hiệu'
            elif not r.online and not r.located:
                out[n] = r.note or 'chưa định vị'
        return out

    def away(self):
        return [n for n, r in self.robots.items() if not r.online]

    def start(self):
        self._reset()
        self.active = True

    def cancel(self, why):
        if self.mover:
            self.robots[self.mover].stop()
        self.active, self.mover, self.path = False, None, []
        self.log(f'[VỀ XUẤT PHÁT] Dừng: {why}')

    # ------------------------------------------------------------ sự kiện từ robot
    def on_event(self, name, kind, job, text=''):
        if not self.active or name != self.mover or job != self.job:
            return
        r = self.robots[name]
        self.mover, self.path = None, []
        self.settle = time.monotonic() + 1.5         # chờ xe đứng hẳn và báo trạng thái mới
        if kind == 'HOMED':
            self.log(f'[VỀ XUẤT PHÁT] {name} ' + ('đã tránh đường' if self.parking else 'đã tới ô xuất phát'))
            if not self.parking:
                self.fails = 0
            return
        self.fails += 1
        self.log(f'[VỀ XUẤT PHÁT] {name} không đi tiếp được ({text}), tìm đường khác')
        p = r.pose()
        if p and 'vật cản' in text:
            self.strange.append((time.monotonic() + OBSTACLE_MEMORY,
                                 p[0] + 0.50 * math.cos(p[2]), p[1] + 0.50 * math.sin(p[2])))

    # --------------------------------------------------------------------- vòng lặp
    def tick(self):
        """Gọi đều đặn. Trả về True đúng một lần khi mọi robot đã ở ô xuất phát."""
        if not self.active:
            return False
        lost = [n for n, w in self.waiting().items() if n != self.mover or w == 'không có tín hiệu']
        if self.mover:
            self.robots[self.mover].keepalive()
            if lost:
                self.cancel(f'mất định vị hoặc tín hiệu của {", ".join(lost)}')
                return False
            me = self.robots[self.mover].pose()
            for n, r in self.robots.items():         # xe khác bị đẩy/lái vào đường đang đi
                p = r.pose() if n != self.mover else None
                if p and me and _near_path([me[:2], *self.path[1:]], p[0], p[1]) < 0.40 \
                        and math.hypot(p[0] - self.seen[n][0], p[1] - self.seen[n][1]) > 0.10:
                    self.robots[self.mover].stop()
                    self.on_event(self.mover, 'HOMEFAIL', self.job, f'{n} đi vào đường')
                    break
            return False
        if time.monotonic() < self.settle:
            return False
        if lost:
            self.cancel(f'mất định vị hoặc tín hiệu của {", ".join(lost)}')
            return False
        todo = self.away()
        if not todo:
            self.active = False
            self.log('[VỀ XUẤT PHÁT] Tất cả robot đã ở ô xuất phát')
            return True
        if self.fails >= MAX_FAILS or self.moves >= MAX_MOVES:
            self.cancel('thử nhiều lần không được, hãy dọn đường hoặc đặt tay robot vào ô')
            return False
        choice = self._choose(todo)
        if choice is None:
            self.cancel(f'không có đường cho {", ".join(todo)}, hãy dọn đường hoặc đặt tay robot vào ô')
            return False
        name, path, yaw, self.parking = choice
        self.job += 1
        self.moves += 1
        self.mover, self.path = name, path
        self.seen = {n: r.pose() for n, r in self.robots.items() if r.pose()}
        length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        self.log(f'[VỀ XUẤT PHÁT] {name} ' + ('tránh đường' if self.parking else 'đi về ô xuất phát') + f', {length:.1f} m')
        self.robots[name].go(self.job, path, yaw)
        return False

    def _choose(self, todo):
        now = time.monotonic()
        self.strange = [s for s in self.strange if s[0] > now]
        strange = [(x, y) for _, x, y in self.strange]
        pos = {n: r.pose()[:2] for n, r in self.robots.items()}
        plan = self.planner.plan

        def others(n, moved=None):
            at = {**pos, **(moved or {})}
            return [p for m, p in at.items() if m != n] + strange

        paths = {n: plan(pos[n], self.goals[n][:2], others(n)) for n in todo}
        ready = sorted((n for n in todo if paths[n]),
                       key=lambda n: sum(math.dist(a, b) for a, b in zip(paths[n], paths[n][1:])))
        for n in ready:                              # ưu tiên xe về rồi mà không chặn xe còn lại
            at = {n: self.goals[n][:2]}
            if all(plan(pos[m], self.goals[m][:2], others(m, at)) for m in todo if m != n):
                return n, paths[n], self.goals[n][2], False
        if ready:
            return ready[0], paths[ready[0]], self.goals[ready[0]][2], False
        for n in todo:                               # ai cũng bị chắn: dời tạm xe đang chắn
            fixed = [pos[m] for m in self.robots if m not in todo] + strange
            path = plan(pos[n], self.goals[n][:2], fixed)
            if not path:
                continue
            for m in todo:
                if m != n and _near_path(path, *pos[m]) < self.planner.robot_hard + 0.05:
                    spot = self.planner.parking(pos[m], others(m), [g[:2] for g in self.goals.values()], path)
                    way = spot and plan(pos[m], spot, others(m))
                    if way:
                        return m, way, None, True
        return None
