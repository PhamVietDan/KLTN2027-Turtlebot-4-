"""Trang điều khiển: bật/tắt Zenoh TB, Localizer, FMS từ dashboard (robot thật).

    ./run_dashboard.sh        hoặc        ros2 run fms_digital_twin panel

Trang này chạy trước cả FMS nên giữ cổng 8080; FMS do nó bật nằm ở cổng 8081 và được chuyển tiếp qua đây.
Bật các phần này KHÔNG làm robot chạy, robot chỉ chạy khi bấm "Khởi động" hoặc "Về xuất phát".
Phần nào đã chạy sẵn ở terminal khác thì dùng luôn, và trang này không tắt hộ.
"""
import argparse
import http.client
import json
import os
import re
import signal
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from fms_digital_twin import twin_config as tc
from fms_digital_twin.session_log import new_session

TB_SCRIPT = Path(os.environ.get('TB_SCRIPT', '~/ros2_ws/turtlebot4_zenoh_setup/laptop/tb_all.sh')).expanduser()
LABEL = {'tb': 'Zenoh TB', 'loc': 'Localizer', 'fms': 'FMS', 'rviz': 'RViz'}
ORDER = ['tb', 'loc', 'fms']           # bật theo thứ tự này, tắt theo thứ tự ngược lại
# Nhận ra phần đang chạy ở terminal khác (so với dòng lệnh của tiến trình)
OUTSIDE = {'tb': re.compile(r'(^|/)zenoh-bridge-ros2dds(\s|$)'),
           'loc': re.compile(r'lib/fms_digital_twin/localizer(\s|$)'),
           'fms': re.compile(r'lib/fms_digital_twin/fms_server(\s|$)')}
LOC_LINE = re.compile(r'\[fms\.localizer\]: (robot\d+): (.+)')
ANSI = re.compile(r'\x1b\[[0-9;]*m')


class Panel:
    def __init__(self, hethong, fms_port):
        self.fms_port = fms_port
        self.maps = {p.name[:-len('.real.yaml')] + '.json': tc.load_real(p.with_name(p.name[:-len('.real.yaml')] + '.json'), hethong)
                     for p in sorted((hethong / 'map').glob('*.real.yaml'))}
        if not self.maps:
            raise SystemExit(f'Không có bản đồ nào kèm .real.yaml trong {hethong / "map"}')
        self.hethong = hethong
        self.map = 'warehouse2_4x4.json' if 'warehouse2_4x4.json' in self.maps else next(iter(self.maps))
        self.robots = ['robot1']
        self.procs = {}                # phần -> Popen do trang này bật
        self.logs = {k: deque(maxlen=200) for k in LABEL}
        self.failed = {}               # phần -> lý do tự thoát
        self.stopping = set()
        self.loc = {}                  # robot -> dòng trạng thái mới nhất của localizer
        self.net = {}                  # robot -> ping được không
        self.run = 0                   # tăng mỗi lần bật FMS, để trang web nạp lại bản đồ
        self.message = ''
        self.lock = threading.RLock()  # đổi trạng thái tiến trình: mỗi lúc một việc
        self.closing = False
        self.session, self.session_fms = None, False      # thư mục log của phiên, đã có FMS ghi vào chưa
        self.files = {}                # phần -> file log đang ghi
        self._outside = (0.0, {})
        self.ips = dict(re.findall(r'^\s*"(robot\d+)\s+([\d.]+)"', TB_SCRIPT.read_text(), re.M)) if TB_SCRIPT.is_file() else {}
        threading.Thread(target=self._ping_loop, daemon=True).start()

    # ------------------------------------------------------------- trạng thái
    def _alive(self, k):
        p = self.procs.get(k)
        return p is not None and p.poll() is None

    def outside(self):
        """Các phần đang chạy mà không phải do trang này bật."""
        t, found = self._outside
        if time.monotonic() - t < 1.0:
            return found
        mine = {p.pid for p in self.procs.values()}
        found = {}
        for d in Path('/proc').iterdir():
            if not d.name.isdigit():
                continue
            try:
                cmd = (d / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace').strip()
                if cmd and os.getsid(int(d.name)) not in mine:
                    for k, pattern in OUTSIDE.items():
                        if pattern.search(cmd):
                            found[k] = True
            except OSError:
                pass
        self._outside = (time.monotonic(), found)
        return found

    def fms_ready(self):
        try:
            return self.forward('GET', '/api/state', timeout=1.0)[0] == 200
        except OSError:
            return False

    def state_of(self, k):
        if k in self.stopping:
            return 'stopping'
        if self._alive(k):
            return 'on' if k != 'fms' or self.fms_ready() else 'starting'
        if self.outside().get(k):
            return 'outside'
        return 'failed' if k in self.failed else 'off'

    def snapshot(self):
        st = {k: self.state_of(k) for k in LABEL}
        return {'state': st, 'failed': self.failed, 'robots': self.robots, 'map': self.map, 'maps': list(self.maps),
                'all_robots': self.robot_names(), 'run': self.run, 'session': str(self.session or ''), 'message': self.message,
                'locked': any(v not in ('off', 'failed', 'outside') for v in (st[k] for k in ORDER)),
                'net': {r: self.net.get(r) for r in self.robots} if st['tb'] in ('on', 'outside') else {},
                'loc': {r: self.loc.get(r, 'chờ dữ liệu') for r in self.robots} if st['loc'] == 'on' else {},
                'logs': {k: list(v)[-60:] for k, v in self.logs.items()}}

    def robot_names(self, map_name=None):
        return sorted(v['ns'] for v in self.maps[map_name or self.map]['start_poses'].values())

    def _ping_loop(self):
        while not self.closing:
            for r in list(self.robots) if self._alive('tb') or self.outside().get('tb') else []:
                if r in self.ips:
                    self.net[r] = subprocess.run(['ping', '-c1', '-W1', self.ips[r]], stdout=subprocess.DEVNULL,
                                                 stderr=subprocess.DEVNULL).returncode == 0
            time.sleep(3.0)

    # --------------------------------------------------------------- thao tác
    def configure(self, robots, map_name):
        with self.lock:
            if any(self._alive(k) for k in ORDER):
                return 'Tắt hết các phần trước khi đổi robot hoặc bản đồ'
            if map_name not in self.maps:
                return 'Bản đồ không hợp lệ'
            robots = [r for r in self.robot_names(map_name) if r in robots]
            if not robots:
                return 'Chọn ít nhất một robot'
            changed, self.robots = map_name != self.map, robots
            self.map = map_name
            if changed and self._alive('rviz'):
                self.stop('rviz')               # RViz cũ đang nhìn bản đồ khác
            return ''

    def _command(self, k):
        robots = ','.join(self.robots)
        launch = ['ros2', 'launch', 'fms_digital_twin']
        common = [f'robots:={robots}', f'map:={self.map}', f'hethong_path:={self.hethong}']
        share = Path(get_package_share_directory('fms_digital_twin'))
        view = share / 'rviz' / (tc.rviz_view(share, self.maps[self.map]['scan_map']) + '.rviz')
        return {'tb': ['bash', str(TB_SCRIPT), *self.robots],
                'loc': [*launch, 'localization.launch.py', *common, 'rviz:=false'],
                'rviz': ['ros2', 'run', 'rviz2', 'rviz2', '-d', str(view), '--ros-args', '-r', '/tf:=/fms/tf',
                         '-r', '/tf_static:=/fms/tf_static', '-r', '__ns:=/fms'],
                'fms': [*launch, 'digital_twin.launch.py', 'sim:=real', 'localization:=false', *common,
                        f'http_port:={self.fms_port}']}[k]

    def start(self, k):
        with self.lock:
            if self.closing:
                return 'Đang tắt'
            if self._alive(k):
                return ''
            if self.outside().get(k):
                return f'{LABEL[k]} đang chạy ở terminal khác' + \
                    (', hãy tắt ở đó rồi bật lại từ đây' if k == 'fms' else ', dùng luôn')
            if k == 'tb' and not TB_SCRIPT.is_file():
                return f'Không thấy {TB_SCRIPT}. Đặt biến môi trường TB_SCRIPT trỏ tới tb_all.sh'
            if k == 'fms':
                for need in ('tb', 'loc'):
                    if not self._alive(need) and not self.outside().get(need):
                        return f'Bật {LABEL[need]} trước'
                self.run += 1
            env = {**os.environ, 'PYTHONUNBUFFERED': '1'}
            if k == 'rviz':
                if not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
                    return 'Máy chạy trang này không có màn hình để mở RViz'
                env['CYCLONEDDS_URI'] = f"file://{Path(get_package_share_directory('fms_digital_twin')) / 'config' / 'cyclonedds_multi.xml'}"
            if k == 'loc':
                self.loc.clear()
            if k in ORDER:
                try:
                    self._open_log(k)
                    if k == 'fms':
                        env['FMS_SESSION_DIR'] = str(self.session)
                except OSError as e:
                    return f'Không tạo được thư mục log: {e}'
            self.failed.pop(k, None)
            self.logs[k].clear()
            try:
                p = subprocess.Popen(self._command(k), stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, start_new_session=True, env=env)
            except OSError as e:
                self.failed[k] = str(e)
                return f'Không bật được {LABEL[k]}: {e}'
            self.procs[k] = p
            threading.Thread(target=self._read, args=(k, p), daemon=True).start()
            return ''

    def _open_log(self, k):
        """Mỗi lần bật lại từ đầu, hoặc bật lại FMS, là một phiên mới; phần đang chạy thì ghi tiếp sang phiên mới."""
        running = [o for o in ORDER if o != k and self._alive(o)]
        if self.session is None or not running or (k == 'fms' and self.session_fms):
            self.session, self.session_fms = new_session(self.hethong), False
            for o in running:
                self._log_file(o)
        self.session_fms |= k == 'fms'
        self._log_file(k)

    def _log_file(self, k):
        old, self.files[k] = self.files.get(k), open(self.session / f'{k}.log', 'a', encoding='utf-8', buffering=1)
        if old:
            old.close()

    def _save(self, k, line):
        try:
            self.files[k].write(f"{time.strftime('%H:%M:%S')} {line}\n")
        except (KeyError, OSError, ValueError):       # không ghi được log thì vẫn chạy tiếp
            pass

    def _read(self, k, p):
        for raw in p.stdout:
            line = ANSI.sub('', raw.decode(errors='replace').rstrip())
            if not line:
                continue
            self.logs[k].append(line[:400])
            self._save(k, line)
            m = LOC_LINE.search(line) if k == 'loc' else None
            if m:
                fit = re.search(r'x=\S+ y=\S+ .*khớp (\d+%)', m[2])
                self.loc[m[1]] = f'khớp {fit[1]}' if fit else m[2].split(' [')[0]
        code = p.wait()
        if k not in self.stopping and self.procs.get(k) is p and not (k == 'rviz' and code == 0):   # tự đóng cửa sổ RViz
            self.failed[k] = f'tự thoát (mã {code})'

    def stop(self, k):
        with self.lock:
            if not self._alive(k):
                self.failed.pop(k, None)
                return f'{LABEL[k]} đang chạy ở terminal khác, hãy tắt ở đó' if self.outside().get(k) else ''
            if k in ('tb', 'loc') and self._alive('fms') and not self.closing:
                return 'Tắt FMS trước'
            p = self.procs[k]
            self.stopping.add(k)
            try:
                if k == 'fms':                       # cho robot đứng hẳn trước khi bộ điều khiển biến mất
                    try:
                        self.forward('POST', '/api/cmd/estop', timeout=1.0)
                        time.sleep(0.6)
                    except OSError:
                        pass
                # tb_all.sh tự dọn các bridge khi nhận TERM; ros2 launch thì cần INT như bấm Ctrl+C
                for sig, wait in ((signal.SIGTERM if k == 'tb' else signal.SIGINT, 7), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
                    try:
                        os.killpg(p.pid, sig)
                    except ProcessLookupError:
                        break
                    if self._group_gone(p, wait):
                        break
                self.procs.pop(k, None)
                self.failed.pop(k, None)
            finally:
                self.stopping.discard(k)
                self._outside = (0.0, {})
            return ''

    @staticmethod
    def _group_gone(p, wait):
        end = time.monotonic() + wait
        while time.monotonic() < end:
            p.poll()
            try:
                os.killpg(p.pid, 0)
            except ProcessLookupError:
                return True
            time.sleep(0.1)
        return False

    def action(self, verb, k):
        """Trả về thông báo lỗi, rỗng nếu được."""
        if k == 'all':
            for part in ORDER if verb == 'start' else ['rviz', *ORDER[::-1]]:
                if verb == 'start' and part != 'fms' and self.outside().get(part) and not self._alive(part):
                    continue
                if verb == 'stop' and not self._alive(part):
                    self.failed.pop(part, None)
                    continue
                error = getattr(self, verb)(part)
                if error:
                    return error
            return ''
        return getattr(self, verb)(k)

    def forward(self, method, path, body=None, timeout=3.0):
        c = http.client.HTTPConnection('127.0.0.1', self.fms_port, timeout=timeout)
        try:
            c.request(method, path, body=body)
            r = c.getresponse()
            return r.status, r.read(), r.getheader('Content-Type', 'application/json')
        except http.client.HTTPException as e:
            raise OSError(str(e)) from e
        finally:
            c.close()

    def close(self):
        self.closing = True
        self.action('stop', 'all')


def make_handler(panel, web_dir, local_only):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype='application/json'):
            data = body if isinstance(body, bytes) else json.dumps(body, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _allowed(self):
            """Chặn trang web lạ mở trong cùng trình duyệt gửi lệnh tới đây."""
            host = self.headers.get('Host', '')
            origin = self.headers.get('Origin')
            if local_only and host.rsplit(':', 1)[0] not in ('localhost', '127.0.0.1'):
                return False
            return origin is None or origin == f'http://{host}'

        def _forward(self, method, body=None):
            if not panel._alive('fms'):
                self._send(503, {'ok': False, 'error': 'FMS chưa bật'})
                return
            try:
                self._send(*panel.forward(method, self.path, body))
            except OSError:
                self._send(503, {'ok': False, 'error': 'FMS chưa sẵn sàng'})

        def do_GET(self):
            if not self._allowed():
                self._send(403, {'ok': False})
            elif self.path in ('/', '/index.html'):
                self._send(200, (web_dir / 'index.html').read_bytes(), 'text/html; charset=utf-8')
            elif self.path == '/api/sys':
                self._send(200, panel.snapshot())
            elif self.path in ('/api/map', '/api/state'):
                self._forward('GET')
            else:
                self._send(404, {'ok': False})

        def do_POST(self):
            if not self._allowed():
                self._send(403, {'ok': False})
                return
            try:
                body = self.rfile.read(min(int(self.headers.get('Content-Length', 0)), 2000))
                parts = self.path.strip('/').split('/')
                if parts[:2] in (['api', 'cmd'], ['api', 'pose']):
                    self._forward('POST', body)
                    return
                if parts == ['api', 'sys', 'config']:
                    c = json.loads(body)
                    error = panel.configure([str(r) for r in c['robots']], str(c['map']))
                elif len(parts) == 4 and parts[:2] == ['api', 'sys'] and parts[2] in ('start', 'stop') \
                        and parts[3] in (*LABEL, 'all'):
                    error = panel.action(parts[2], parts[3])
                else:
                    self._send(404, {'ok': False})
                    return
            except (ValueError, KeyError, TypeError):
                self._send(400, {'ok': False})
                return
            panel.message = error
            self._send(200, {'ok': not error, 'error': error})

    return Handler


def main():
    a = argparse.ArgumentParser(description='Trang điều khiển robot thật')
    a.add_argument('--port', type=int, default=8080)
    a.add_argument('--fms-port', type=int, default=8081)
    a.add_argument('--host', default='127.0.0.1', help='0.0.0.0 để máy khác trong mạng mở và ĐIỀU KHIỂN được')
    a.add_argument('--hethong', default=None)
    a, _ = a.parse_known_args()
    panel = Panel(tc.find_hethong(a.hethong), a.fms_port)
    web = Path(get_package_share_directory('fms_digital_twin')) / 'web'
    try:
        httpd = ThreadingHTTPServer((a.host, a.port), make_handler(panel, web, a.host in ('127.0.0.1', 'localhost')))
    except OSError as e:
        raise SystemExit(f'Không mở được cổng {a.port} ({e.strerror}). FMS hoặc dashboard khác đang chạy? Hãy tắt nó trước.')
    done = threading.Event()
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: done.set())
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    print(f'[panel] Mở http://localhost:{a.port}   (Ctrl+C: tắt FMS, Localizer, Zenoh TB đã bật từ trang này)', flush=True)
    while not done.wait(0.5):
        pass
    try:
        print('[panel] Đang tắt...', flush=True)
    except OSError:                    # cửa sổ terminal đã bị đóng: vẫn phải tắt các phần đã bật
        pass
    panel.close()
    httpd.shutdown()


if __name__ == '__main__':
    main()
