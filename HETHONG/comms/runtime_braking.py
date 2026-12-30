"""Shared active braking policy used by physical and simulated gateways."""
import math
import random
from comms.dispatch import _DIR
from config.settings import STEP_CM, CELL_CM, BRAKE_STOP_CM, RELEASE_CM, ADG_DEADLOCK_TICKS


class RuntimeBrakeMixin:
    def _check_recovery_obstacles(self):
        """Offline/placement vehicles stay stationary obstacles, regardless of heading."""
        obstacles = getattr(self, 'recovery_obstacles', {})
        cell = getattr(self, 'cell_cm', CELL_CM)
        stop = getattr(self, 'brake_stop_cm', BRAKE_STOP_CM)
        release = getattr(self, 'brake_release_cm', RELEASE_CM)
        for name, robot in self.robots.items():
            if not robot.alive or name in obstacles:
                continue
            position = self._pos_cm(robot)
            nearby = [(math.dist(position, (x * cell, y * cell)), owner, (x * cell, y * cell))
                      for owner, points in obstacles.items() if owner != name for x, y in points]
            closest = min(nearby, default=None)
            hold = self._braked.get(name, {})
            if hold.get('kind') == 'recovery':
                if closest and closest[0] < release:
                    hold['blocker'], hold['point'] = closest[1], closest[2]
                    continue
                self.send_raw_line(f'{name} !K')
                self._extend_after_brake(name, (robot.x, robot.y))
                self._braked.pop(name, None)
                self._braked_ticks.pop(name, None)
            if closest and closest[0] < stop:
                if name not in self._braked:
                    self.send_raw_line(f'{name} !B')
                self._braked[name] = dict(blocker=closest[1], point=closest[2], kind='recovery')
                self._braked_ticks.setdefault(name, 0)

    def _track_brake_command(self, command):
        parts = command.split()
        if len(parts) == 2 and parts[1] in ('!B', '!K'):
            owner = getattr(self, '_owner', self)
            robot = (getattr(owner, 'robots', None) or {}).get(parts[0])
            if robot is not None:
                robot.brake_active = parts[1] == '!B'

    @staticmethod
    def _nearby_indices(names, positions, distance):
        """Exact broad phase; preserve the original pair order and brake decisions."""
        bins = {}
        for index, name in enumerate(names):
            x, y = positions[name]
            key = (math.floor(x / distance), math.floor(y / distance))
            bins.setdefault(key, []).append(index)
        result = {}
        for index, name in enumerate(names):
            x, y = positions[name]
            bx, by = math.floor(x / distance), math.floor(y / distance)
            result[index] = sorted(other for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                                   for other in bins.get((bx + dx, by + dy), ()) if other > index)
        return result

    def _braking_ready(self):
        return bool(self.ser and self.connected and self.robots)

    def _pos_cm(self, r):
        """Toạ độ THẬT của robot trên bản đồ, đơn vị cm, phân giải tới từng step.
        Tâm ô (x,y) = (x*CELL_CM, y*CELL_CM); nếu robot đang đi dở giữa 2 ô thì cộng
        step_cnt bước theo hướng đang chạy (mỗi bước STEP_CM=2.5cm)."""
        dx, dy = _DIR.get(getattr(r, 'heading', 'N'), (0, 0))
        cell_cm = getattr(self, 'cell_cm', CELL_CM)
        s = getattr(r, 'step_cnt', 0) * cell_cm / 6
        return (r.x * cell_cm + dx * s, r.y * cell_cm + dy * s)


    @staticmethod
    def _parallel_opposite(pa, ha, pb, hb):
        """2 xe SONG SONG NGƯỢC HƯỚNG: hướng đối nhau (N/S hoặc E/W) VÀ chạy trên
        2 LÀN KHÁC NHAU (khác CỘT với N/S, khác HÀNG với E/W).

        Chúng chỉ LƯỚT QUA nhau rồi xa dần — không bao giờ đâm — nên:
          - KHÔNG phanh dù khoảng cách có xuống dưới ngưỡng;
          - nếu đang bị phanh thì NHẢ ngay.
        Lưu ý: nếu ngược hướng mà CÙNG LÀN thì đó là ĐỐI ĐẦU TRỰC DIỆN (nguy hiểm
        thật) → KHÔNG tính là ca này, vẫn phanh bình thường."""
        dax, day = _DIR.get(ha, (0, 0))
        dbx, dby = _DIR.get(hb, (0, 0))
        if (dax, day) != (-dbx, -dby) or (dax, day) == (0, 0):
            return False                       # không ngược hướng
        if dax != 0:                           # E/W → làn là HÀNG (toạ độ y)
            return abs(pa[1] - pb[1]) > 1e-9
        return abs(pa[0] - pb[0]) > 1e-9       # N/S → làn là CỘT (toạ độ x)


    @staticmethod
    def _conflict_point(pa, ha, pb, hb):
        """ĐIỂM XUNG ĐỘT của 2 robot — suy ra từ TOẠ ĐỘ + HƯỚNG (không dùng path/CA*).
        - Hướng VUÔNG GÓC (một xe chạy trục X, xe kia trục Y): giao điểm 2 tia đang
          chạy → P = (x của xe chạy dọc, y của xe chạy ngang).
        - CÙNG hướng (bám đuôi): điểm va chạm chính là chỗ xe sau đuổi kịp xe trước
          → P = vị trí xe ĐANG Ở TRƯỚC ⇒ xe trước cách P = 0 (được ưu tiên), xe sau
          nhường. Đúng vật lý.
        - NGƯỢC hướng (đối đầu): P = trung điểm → 2 xe cách đều → hoà → chọn ngẫu nhiên.
        """
        dax, day = _DIR.get(ha, (0, 0))
        dbx, dby = _DIR.get(hb, (0, 0))
        a_horiz, b_horiz = (dax != 0), (dbx != 0)
        if a_horiz != b_horiz:                       # vuông góc → giao 2 tia
            return (pb[0], pa[1]) if a_horiz else (pa[0], pb[1])
        if (dax, day) == (dbx, dby):                 # cùng hướng → P = xe đi trước
            ahead_b = (pb[0] - pa[0]) * dax + (pb[1] - pa[1]) * day > 0
            return pb if ahead_b else pa
        return ((pa[0] + pb[0]) / 2.0, (pa[1] + pb[1]) / 2.0)   # đối đầu → trung điểm


    @staticmethod
    def _signed_ahead(p, h, P):
        """Khoảng cách CÓ DẤU từ xe tới điểm xung đột P, chiếu lên HƯỚNG ĐI của xe.
          > 0 : P ở TRƯỚC MẶT xe  (xe đang tiến về phía P → còn nguy hiểm)
          = 0 : xe đang đứng ngay tại P
          < 0 : P ở SAU LƯNG xe   (xe ĐÃ VƯỢT QUA điểm xung đột → hết nguy hiểm)
        Chỉ dùng toạ độ thật (cm) + heading, không đụng tới path/CA*."""
        dx, dy = _DIR.get(h, (0, 0))
        return (P[0] - p[0]) * dx + (P[1] - p[1]) * dy

    def _warn_brake_cycles(self):
        """Report actual wait cycles; a timeout is not proof of a clear road."""
        edges = {name: info.get('blocker') for name, info in self._braked.items()
                 if info.get('kind') != 'recovery'}
        cycles = set()
        for start in sorted(edges):
            path, indices = [], {}
            current = start
            while current in edges and current not in indices:
                indices[current] = len(path)
                path.append(current)
                current = edges[current]
            if current in indices:
                cycle = tuple(sorted(path[indices[current]:]))
                if any(self._braked_ticks.get(name, 0) >= ADG_DEADLOCK_TICKS for name in cycle):
                    cycles.add(cycle)
        signature = tuple(sorted(cycles))
        if signature and signature != getattr(self, '_brake_cycle_warning', None):
            for cycle in signature:
                chain = ' -> '.join(f'{name} nhường {edges[name]}' for name in cycle)
                self._log(f'[KẸT GIAO THÔNG] {chain}. Chưa có đường thoát an toàn; '
                          'giữ phanh, kiểm tra vị trí xe. Không tự nhả bằng thời gian chờ.')
        self._brake_cycle_warning = signature


    def _extend_after_brake(self, name, pos):
        """#3 — Sau khi phanh D tick rồi gửi !K: robot TRỄ D tick so với kế hoạch nên
        dời +D tick cho các ô CHƯA đi qua của nó (D = self._braked_ticks[name]), để
        lịch reservation khớp lại thời điểm robot THẬT SỰ tới → xe phân-nhiệm-SAU
        (lập kế hoạch lại) né đúng. Gọi NGAY TRƯỚC khi pop _braked_ticks.
        An toàn luồng: cùng luồng logic (_logic_tick_wrapper) với reservations."""
        D = self._braked_ticks.get(name, 0)
        if D > 0 and self.coop is not None and pos is not None:
            self.coop.shift_reservations(name, D, pos)


    def check_collisions_and_brake(self, advance_ticks=True):
        """Use radial release hysteresis and the original opposite-lane exception.

        Recovery obstacles remain held until operator recovery/removal.
        """
        if not self._braking_ready():
            return

        self._check_recovery_obstacles()

        pos, hd = {}, {}
        for name, r in self.robots.items():
            if not getattr(r, 'alive', False) or name in getattr(self, 'recovery_obstacles', {}):
                continue
            pos[name] = self._pos_cm(r)
            hd[name] = getattr(r, 'heading', 'N')

        # --- 1) NHẢ PHANH (!K): 2 xe đã tách xa >= RELEASE_CM / lướt qua nhau / xe kia rời phiên ---
        for name in list(self._braked.keys()):
            info = self._braked[name]
            if info.get('kind') == 'recovery':
                continue
            other = info.get('blocker')
            if name not in pos:
                self._braked.pop(name, None)
                self._braked_ticks.pop(name, None)
                continue
            ok, why = False, ""
            if other not in pos:
                ok, why = True, "xe kia đã rời phiên"
            else:
                d = math.dist(pos[name], pos[other])
                kind = info.get('kind', 'cross')
                thr = getattr(self, 'brake_release_cm', RELEASE_CM)
                if self._parallel_opposite(pos[name], hd[name],
                                           pos[other], hd[other]):
                    ok, why = True, "2 xe SONG SONG NGƯỢC HƯỚNG (chỉ lướt qua nhau)"
                elif d >= thr:
                    ok, why = True, (f"{'nối đuôi' if kind == 'follow' else 'vuông góc'}: "
                                     f"đã cách {d:.1f}cm >= {thr:.1f}cm")
            if ok:
                self.send_raw_line(f"{name} !K")
                self._log(f">>> CHO {name} ĐI TIẾP (!K) — {why}")
                rr = self.robots.get(name)
                if rr is not None:
                    self._extend_after_brake(name, (rr.x, rr.y))
                self._braked.pop(name, None)
                self._braked_ticks.pop(name, None)

        # Waiting alone never makes an occupied crossing safe. The old timeout
        # sent !K, then candidate arbitration sent !B again in the SAME tick.
        for name in list(self._braked.keys()):
            if advance_ticks:
                self._braked_ticks[name] = self._braked_ticks.get(name, 0) + 1

        # --- 2) DUYỆT ĐÔI MỘT MỌI CẶP ROBOT theo KHOẢNG CÁCH THẬT ---
        # PHA A: chỉ LỌC ra danh sách cặp ĐỦ ĐIỀU KIỆN PHANH, CHƯA gửi lệnh.
        #        (tách 2 pha vì thứ tự duyệt i<j là theo TÊN, không phải theo mức
        #         nguy hiểm — xem PHA B.)
        names = sorted(pos.keys())
        near = (self._nearby_indices(names, pos, getattr(self, 'brake_stop_cm', BRAKE_STOP_CM))
                if getattr(self, 'spatial_braking', False) else None)
        candidates = []          # [(d, a, b, kind, P, da, db)] — d: khoảng cách thật
        for i in range(len(names)):
            for j in (near[i] if near is not None else range(i + 1, len(names))):
                a, b = names[i], names[j]
                d = math.dist(pos[a], pos[b])
                # ĐK 1 — SONG SONG NGƯỢC HƯỚNG KHÁC LÀN → chỉ lướt qua nhau, không
                # thể đâm → bỏ qua dù khoảng cách có dưới ngưỡng phanh.
                if self._parallel_opposite(pos[a], hd[a], pos[b], hd[b]):
                    continue

                # ĐK 2 — đủ sát: trong phạm vi đường chéo 1 ô.
                if d >= getattr(self, 'brake_stop_cm', BRAKE_STOP_CM):
                    continue

                # ĐK 3 — hình học 2 hướng phải là 1 trong 2 ca CÓ THỂ ĐÂM:
                #   VUÔNG GÓC (tích vô hướng = 0)  -> cross
                #   CÙNG PHƯƠNG (cùng trục)        -> follow nếu CÙNG hướng; nếu
                #     NGƯỢC hướng thì chỉ còn ca CÙNG LÀN (đối đầu trực diện) vì
                #     ngược hướng KHÁC LÀN đã bị ĐK 1 loại ở trên -> cross.
                # Với 4 hướng chuẩn thì tích vô hướng luôn ∈ {-1,0,1} nên mọi cặp
                # hợp lệ đều thoả; ĐK này bắt đúng trường hợp hướng THIẾU/HỎNG
                # (robot chưa báo hướng, frame lỗi) — khi đó không đủ căn cứ hình
                # học để kết luận, KHÔNG phanh mò.
                dax, day = _DIR.get(hd[a], (0, 0))
                dbx, dby = _DIR.get(hd[b], (0, 0))
                if (dax, day) == (0, 0) or (dbx, dby) == (0, 0):
                    continue
                dot = dax * dbx + day * dby
                if dot not in (0, 1, -1):
                    continue

                # CẶP NÀY đã xử lý xong (một xe đang nhường CHÍNH xe kia) -> khỏi xét.
                # CHỈ loại đúng cặp đó. Nếu 1 xe đang phanh vì một robot THỨ BA thì
                # với xe còn lại nó vẫn là CHƯỚNG NGẠI ĐỨNG YÊN -> phải phanh để xếp
                # hàng sau nó. Trước đây bỏ qua cả cặp nên xe sau húc thẳng vào xe
                # đang đứng (ESP2 đâm ESP3 tại ô (3,2) khi ESP3 đang nhường ESP1).
                if (self._braked.get(a, {}).get('blocker') == b
                        or self._braked.get(b, {}).get('blocker') == a):
                    continue
                if (a in self._braked) and (b in self._braked):
                    continue                      # cả 2 đã đứng -> không ai cần phanh

                # LOẠI va chạm: cùng hướng = NỐI ĐUÔI; còn lại (vuông góc, đối đầu)
                # gộp thành VUÔNG GÓC — quyết định luật nhả phanh sau này.
                kind = 'follow' if hd[a] == hd[b] else 'cross'
                P = self._conflict_point(pos[a], hd[a], pos[b], hd[b])
                da, db = math.dist(pos[a], P), math.dist(pos[b], P)

                # VỊ TRÍ TƯƠNG ĐỐI VỚI P — chia 3 ca (xem PHA B):
                #   sa/sb > 0 : P còn ở TRƯỚC MẶT xe  -> xe đang LAO TỚI vùng tranh chấp
                #   sa/sb <= 0: P ở SAU LƯNG (hoặc xe đang đứng ngay tại P)
                #               -> xe đang RỜI vùng tranh chấp
                sa = self._signed_ahead(pos[a], hd[a], P)
                sb = self._signed_ahead(pos[b], hd[b], P)
                # CA 3 — P nằm sau lưng CẢ HAI: cả 2 đều đã qua điểm tranh chấp,
                # không ai còn tranh chỗ đó nữa -> KHÔNG cần phanh.
                if sa <= 0 and sb <= 0:
                    continue

                candidates.append((d, a, b, kind, P, da, db, sa, sb))

        # PHA B: XỬ LÝ THEO KHOẢNG CÁCH TĂNG DẦN ------------------------------
        # 1 robot có thể đủ điều kiện phanh với NHIỀU robot cùng lúc (vd vừa sắp
        # cắt ngang xe X ở 20cm, vừa bám đuôi xe Y ở 28cm). Mỗi cặp lại có thể ra
        # kết quả khác nhau (cross/follow, ai nhường). Nếu duyệt theo TÊN thì cặp
        # tên nhỏ hơn thắng — có thể chính là cặp XA hơn, và cặp GẦN hơn (nguy hiểm
        # thật sự) bị bỏ qua vì robot đã "bận" phanh với cặp kia.
        # → Sắp xếp candidates theo d TĂNG DẦN: cặp NGUY HIỂM NHẤT (gần nhất) được
        #   quyết định TRƯỚC, các cặp xa hơn dính cùng robot sẽ tự bị bỏ qua sau.
        candidates.sort(key=lambda c: c[0])
        for d, a, b, kind, P, da, db, sa, sb in candidates:
            # Re-check: robot có thể vừa bị phanh bởi 1 cặp GẦN hơn ở vòng lặp này.
            if (self._braked.get(a, {}).get('blocker') == b
                    or self._braked.get(b, {}).get('blocker') == a):
                continue
            if (a in self._braked) and (b in self._braked):
                continue

            if sa > 0 and sb > 0:
                # CA 1 — P ở TRƯỚC MẶT CẢ HAI: cả 2 cùng lao vào điểm tranh chấp.
                # Xe GẦN P hơn tới trước -> cho nó đi; xe xa hơn nhường.
                if abs(da - db) < 1e-9:
                    # HOÀ: nếu 1 xe đã đứng sẵn (bị xe khác phanh) thì coi nó là xe
                    # được ưu tiên và phanh xe còn lại — không bốc ngẫu nhiên, vì bốc
                    # trúng xe đã đứng sẽ bỏ lỡ nguyên tick này.
                    # XE VỪA QUAY XONG PHẢI NHƯỜNG. Thế hoà chỉ có ở ca VUÔNG GÓC
                    # (cùng phương thì da/db không thể bằng nhau khi cả 2 còn trước P).
                    # Chọn ngẫu nhiên là dở nhất trong các cách phá hoà:
                    #   - Không lặp lại được: cùng một tình huống, hai lần chạy ra hai
                    #     kết quả khác nhau → không thể tái hiện lỗi từ log.
                    #   - Có thể phanh nhầm xe đang chạy đều rồi tick sau đổi ý.
                    # Xe vừa quay là xe ĐÁNG nhường hơn về mặt vật lý: nó vừa đứng tại
                    # chỗ để xoay nên gần như đứng yên, phanh nó gần như không mất gì;
                    # còn xe kia đang chạy thẳng có đà, dừng nó tốn quãng đường phanh
                    # và một nhịp tăng tốc lại. Nó cũng là xe có toạ độ ĐÁNG NGỜ nhất:
                    # sai số góc dồn nhiều nhất ngay sau cú xoay, mà cả phiên không có
                    # hiệu chỉnh tuyệt đối nào (RFID đọc được nhưng KHÔNG NHẬN DIỆN).
                    # Cho nó đứng thêm một nhịp là rẻ và an toàn hơn.
                    #
                    # 'TURN' đứng từ lúc nhận lệnh quay tới bước đi thẳng ĐẦU TIÊN sau
                    # đó — xem chú thích _last_motion ở __init__.
                    turned_a = self._last_motion.get(a) == 'TURN'
                    turned_b = self._last_motion.get(b) == 'TURN'
                    if a in self._braked:
                        lower, why = b, f"{a} đang đứng sẵn"
                    elif b in self._braked:
                        lower, why = a, f"{b} đang đứng sẵn"
                    elif turned_a != turned_b:
                        lower = a if turned_a else b
                        why = f"hoà -> {lower} VỪA QUAY XONG, nhường xe đang chạy thẳng"
                    else:
                        # Cả hai cùng vừa quay, hoặc cả hai đều đang chạy thẳng —
                        # luật trên không phân định được, giữ nguyên cách cũ.
                        lower = random.choice((a, b))
                        why = ("cả 2 cùng vừa quay" if turned_a else
                               "cả 2 đang chạy thẳng") + " -> chọn ngẫu nhiên"
                else:
                    lower = a if da > db else b
                    why = (f"cách điểm xung đột {max(da, db):.1f}cm "
                           f"> {min(da, db):.1f}cm")
            else:
                # CA 2 — P chỉ ở trước mặt ĐÚNG MỘT xe (ca P sau lưng cả hai đã bị
                # PHA A loại). Xe có P SAU LƯNG đang RỜI vùng tranh chấp: ưu tiên nó
                # đi tiếp để thoát nhanh, xe còn lại (đang lao TỚI P) phải nhường.
                # KHÔNG so khoảng cách ở ca này — xe đã vượt P vẫn có thể "xa P hơn"
                # nên so khoảng cách sẽ phanh nhầm đúng cái xe đang thoát ra, giữ nó
                # nằm chắn giữa đường cho xe kia đâm vào (ESP2 bị phanh rồi ESP4 rẽ
                # trái húc vào ô (9,1) — log serial_20260818_010736).
                lower = a if sa > 0 else b
                higher_name = b if sa > 0 else a
                why = (f"{higher_name} ĐÃ QUA điểm xung đột "
                       f"({min(sa, sb):+.1f}cm) -> ưu tiên cho nó thoát")
            higher = b if lower == a else a
            # Xe phải nhường vốn đã bị xe khác phanh -> KHÔNG gửi !B đè lên, tránh
            # ghi đè blocker/point đang giữ nó (sẽ nhả sai thời điểm).
            if lower in self._braked:
                continue

            self.send_raw_line(f"{lower} !B")
            self._braked[lower] = {'blocker': higher, 'point': P, 'kind': kind}
            self._braked_ticks[lower] = 0
            self._log(f">>> PHANH {lower} (!B) [{kind}] — d={d:.1f}cm, "
                      f"nhường {higher}: {why}")

        # --- 2b) Dọn bộ đếm của xe không còn bị phanh ---
        for name in list(self._braked_ticks.keys()):
            if name not in self._braked:
                self._braked_ticks.pop(name, None)

        # --- 3) Giữ TIMEOUT cho xe ĐANG BỊ PHANH ---
        # Xe bị !B ngừng gửi STEP → hardware_busy_timeout (fleet_manager) đếm lùi
        # và có thể HẾT GIỜ ngay giữa lúc đang phanh → fleet_manager tưởng robot
        # "treo" rồi mở khóa/replan sai. Làm tươi timeout mỗi tick để robot đang
        # phanh KHÔNG bị timeout oan; nó chỉ đếm lùi khi thực sự đang chạy.
        for name in self._braked:
            r = self.robots.get(name)
            if r is not None and hasattr(r, 'hardware_busy_timeout'):
                r.hardware_busy_timeout = max(r.hardware_busy_timeout, 200)
        self._warn_brake_cycles()

