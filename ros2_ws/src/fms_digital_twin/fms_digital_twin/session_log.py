"""Ghi log mỗi phiên chạy vào logs/<ngày_giờ>/ (đổi chỗ bằng biến môi trường FMS_LOG_DIR).

    events.log   : mọi dòng nhật ký của FMS (lệnh, phanh, dừng chờ, giao hàng...)
    robots.csv   : mỗi giây một dòng cho mỗi robot: vị trí, trạng thái, lý do đang đứng yên
    stops.csv    : mỗi lần robot đứng yên từ 3 giây trở lên: ở đâu, bao lâu, vì sao
    summary.txt  : tổng kết, gồm bảng "robot hay đứng ở đâu"
    tb.log, loc.log, fms.log : dòng in ra của từng phần (khi bật từ dashboard)
"""
import csv
import math
import os
import time
from collections import Counter, defaultdict
from pathlib import Path

MIN_STOP = 3.0               # s
MOVED, TURNED = 0.03, 5.0    # m, độ: đổi quá mức này là đang chạy


def log_root(hethong):
    return Path(os.environ.get('FMS_LOG_DIR') or Path(hethong).resolve().parent / 'logs').expanduser()


def new_session(hethong):
    base = log_root(hethong) / time.strftime('%Y-%m-%d_%H-%M-%S')
    path, n = base, 1
    while True:
        try:
            path.mkdir(parents=True)
            return path
        except FileExistsError:
            n += 1
            path = base.with_name(f'{base.name}_{n}')


class SessionLog:
    def __init__(self, folder, info, nodes):
        """nodes: {tên trạm hoặc '(x,y)': (x m, y m)} trong hệ lưới."""
        self.dir, self.info, self.nodes = Path(folder), info, nodes
        self.events = open(self.dir / 'events.log', 'a', encoding='utf-8', buffering=1)
        self.f_rob = open(self.dir / 'robots.csv', 'w', newline='', encoding='utf-8-sig', buffering=1)
        self.f_stop = open(self.dir / 'stops.csv', 'w', newline='', encoding='utf-8-sig', buffering=1)
        self.rob, self.stop = csv.writer(self.f_rob), csv.writer(self.f_stop)
        self.rob.writerow('gio robot x_m y_m huong_do gan_tram cach_tram_m o huong trang_thai dich lenh khop_lidar dung_vi'.split())
        self.stop.writerow('bat_dau so_giay robot gan_tram cach_tram_m x_m y_m huong_do trang_thai dich ly_do'.split())
        self.anchor = {}             # robot -> lần đứng yên đang diễn ra
        self.where = defaultdict(lambda: [0, 0.0, Counter()])      # trạm -> [số lần, tổng giây, lý do]
        self.began, self.delivered, self.running_s, self.saved = time.time(), 0, 0.0, 0.0

    def event(self, text):
        self.events.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {text}\n")

    def _near(self, x, y):
        return min((math.dist((x, y), p), n) for n, p in self.nodes.items())

    def _end_stop(self, name):
        a = self.anchor.pop(name, None)
        if a is None or not a['why']:
            return
        dur = a['last'] - a['t']
        if dur < MIN_STOP:
            return
        why = a['why'].most_common(1)[0][0]
        others = ', '.join(f'{k} {v}s' for k, v in a['why'].most_common(4)[1:])
        self.stop.writerow([time.strftime('%H:%M:%S', time.localtime(a['t'])), round(dur), name, a['node'], f"{a['d']:.2f}",
                            f"{a['x']:.2f}", f"{a['y']:.2f}", round(a['yaw']), a['state'], a['target'],
                            why + (f' (rồi: {others})' if others else '')])
        w = self.where[a['node']]
        w[0] += 1
        w[1] += dur
        w[2][why] += dur

    def sample(self, rows, active, delivered, running_s):
        """Gọi mỗi giây. rows: dict name, x, y, yaw, cell, heading, state, target, cmd, match, why."""
        now, clock = time.time(), time.strftime('%H:%M:%S')
        self.delivered, self.running_s = delivered, running_s
        for r in rows:
            d, node = self._near(r['x'], r['y'])
            self.rob.writerow([clock, r['name'], f"{r['x']:.3f}", f"{r['y']:.3f}", round(r['yaw']), node, f'{d:.2f}', r['cell'],
                               r['heading'], r['state'], r['target'], r['cmd'], r['match'], r['why']])
            a = self.anchor.get(r['name'])
            moved = a and (math.dist((a['x'], a['y']), (r['x'], r['y'])) > MOVED
                           or abs((r['yaw'] - a['yaw'] + 180) % 360 - 180) > TURNED)
            if not active or moved:
                self._end_stop(r['name'])
                a = None
            if active:
                if a is None:
                    a = self.anchor[r['name']] = dict(t=now, last=now, x=r['x'], y=r['y'], yaw=r['yaw'], node=node, d=d,
                                                      state=r['state'], target=r['target'], why=Counter())
                else:
                    a['last'] = now
                    a['why'][r['why'] or 'không rõ'] += 1
        if now - self.saved > 10:
            self.summary()

    def summary(self):
        self.saved = time.time()
        out = [f'Phiên {self.dir.name}', *(f'{k}: {v}' for k, v in self.info.items()),
               f"Ghi từ {time.strftime('%H:%M:%S', time.localtime(self.began))} tới {time.strftime('%H:%M:%S')}, "
               f'điều phối {self.running_s:.0f} s, giao {self.delivered} đơn', '',
               f'ROBOT ĐỨNG YÊN Ở ĐÂU (mỗi lần từ {MIN_STOP:.0f} s, nhiều nhất trước)']
        for node, (n, sec, why) in sorted(self.where.items(), key=lambda v: -v[1][1]):
            out.append(f'  {node:6} {n:3} lần {sec:6.0f} s   ' + ', '.join(f'{k} {v:.0f}s' for k, v in why.most_common(3)))
        still = [f"  {n}: {a['last'] - a['t']:.0f} s tại {a['node']}, {a['why'].most_common(1)[0][0]}"
                 for n, a in self.anchor.items() if a['why'] and a['last'] - a['t'] >= MIN_STOP]
        out += ['', 'Đang đứng yên lúc ghi:', *still] if still else []
        tmp = self.dir / 'summary.tmp'
        tmp.write_text('\n'.join(out) + '\n', encoding='utf-8')
        tmp.replace(self.dir / 'summary.txt')

    def close(self):
        for n in list(self.anchor):
            self._end_stop(n)
        self.summary()
        for f in (self.events, self.f_rob, self.f_stop):
            f.close()
