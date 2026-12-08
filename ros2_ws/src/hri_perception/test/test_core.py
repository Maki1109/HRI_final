"""Kiểm thử các module lõi (không cần ROS):  python3 -m pytest -q test/   (từ thư mục gói hri_perception)"""
import math
import os
import random
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from hri_perception.core import scenarios, tracker, lidar_detection as ld, yielding as Y, commands, gestures  # noqa
from hri_perception.core.grid_map import GridMap

HRI = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
MAP_PGM = os.path.join(HRI, 'maps', 'hri_lab.pgm')


@pytest.fixture(scope='module')
def lab_map():
    if not os.path.exists(MAP_PGM):
        pytest.skip('chưa sinh maps/hri_lab.pgm (python3 sim/make_hri_lab.py)')
    return GridMap.from_pgm(MAP_PGM, 0.05, -2.5, -4.5)


# ------------------------------------------------------------------ scenarios (PER.01)

def test_scenario_waypoints_and_velocity():
    h = scenarios.HumanPath('a', [(0, 0, 1.0), (2, 0, 0.0)], speed=1.0)
    assert h.state(0.5)[:2] == (0, 0)                 # đang dừng 1 s
    x, y, vx, vy, hd, moving = h.state(2.0)           # 1 s sau khi đi: x = 1
    assert moving and abs(x - 1.0) < 1e-9 and abs(vx - 1.0) < 1e-9 and abs(hd) < 1e-9
    x, y, vx, vy, hd, moving = h.state(10.0)          # đã tới đích
    assert (x, y, vx, moving) == (2, 0, 0.0, False)


def test_scenario_loop_and_t0():
    h = scenarios.HumanPath('a', [(0, 0, 0.0), (1, 0, 0.0)], speed=1.0, loop=True, t0=5.0)
    assert h.state(4.0)[:2] == (0, 0)
    assert h.duration == pytest.approx(2.0)
    assert h.state(5.0 + 2.5)[0] == pytest.approx(0.5)   # vòng 2, đang đi tới


def test_all_scenarios_inside_free_space(lab_map):
    for name in scenarios.SCENARIOS:
        for hp in scenarios.get_scenario(name):
            T = hp.t0 + (hp.duration if not hp.loop else hp.duration)
            for k in range(int(T / 0.2) + 2):
                x, y = hp.state(k * 0.2)[:2]
                assert lab_map.distance_to_obstacle(x, y) >= 0.2, f'{name}/{hp.name} chạm tường tại ({x:.2f},{y:.2f})'


# ------------------------------------------------------------------ tracker (PER.04/07)

def test_tracker_two_people_ids_and_velocity():
    rng = random.Random(0)
    trk = tracker.HumanTracker()
    a = scenarios.HumanPath('a', [(0, 0, 0), (9, 0, 0)], speed=1.0)
    b = scenarios.HumanPath('b', [(3, -3, 0), (3, 3, 0)], speed=0.8)     # cắt ngang a tại (3,0)
    ids_a = set()
    for k in range(70):
        t = k * 0.1
        dets = []
        for hp in (a, b):
            x, y = hp.state(t)[:2]
            dets.append(tracker.Detection(x + rng.gauss(0, 0.05), y + rng.gauss(0, 0.05), 0.9, source='test'))
        rng.shuffle(dets)
        out = trk.update(t, dets)
        if t > 1.0:
            assert len(out) == 2
            ta = min(out, key=lambda tr: math.hypot(tr.x[0] - a.state(t)[0], tr.x[1] - a.state(t)[1]))
            ids_a.add(ta.id)
    assert len(ids_a) == 1, 'ID của người a bị đổi khi hai người cắt nhau'
    ta = [tr for tr in trk.confirmed() if tr.id in ids_a][0]
    assert ta.velocity[0] == pytest.approx(1.0, abs=0.15) and abs(ta.velocity[1]) < 0.15
    assert ta.yaw_valid and abs(ta.yaw) < 0.2


def test_tracker_confirmation_and_deletion():
    p = tracker.TrackerParams(confirm_hits=3, max_missing_s=1.0)
    trk = tracker.HumanTracker(p)
    assert trk.update(0.0, [tracker.Detection(1, 1)]) == []        # tentative
    trk.update(0.1, [tracker.Detection(1, 1)])
    assert len(trk.update(0.2, [tracker.Detection(1, 1)])) == 1     # confirmed sau 3 lần
    assert len(trk.tick(1.0)) == 1                                  # mất 0.8 s: vẫn giữ
    assert trk.tick(1.3) == []                                      # mất > 1 s: xoá
    # đốm nhiễu xuất hiện một lần không bao giờ thành track
    trk.update(2.0, [tracker.Detection(5, 5)])
    assert trk.tick(3.0) == [] and trk.tracks == []


def test_tracker_orientation_invalid_when_standing():
    p = tracker.TrackerParams(heading_hold_s=1.0)
    trk = tracker.HumanTracker(p)
    for k in range(40):
        trk.update(k * 0.1, [tracker.Detection(2, 2)])
    tr = trk.confirmed()[0]
    assert not tr.yaw_valid and tr.speed < 0.1
    trk.update(4.1, [tracker.Detection(2, 2, yaw=1.0)])            # có hướng đo được (OAK-D)
    assert trk.confirmed()[0].yaw_valid and trk.confirmed()[0].yaw == pytest.approx(1.0)


# ------------------------------------------------------------------ lidar detection (PER.03 sim)

def _synthetic_scan(objects, n=640, rmax=12.0):
    """Scan 360° với các hình trụ (cx, cy, r) trong frame laser."""
    inc = 2 * math.pi / n
    ranges = []
    for k in range(n):
        a = -math.pi + k * inc
        dx, dy = math.cos(a), math.sin(a)
        best = math.inf
        for cx, cy, r in objects:
            b = dx * cx + dy * cy
            c = cx * cx + cy * cy - r * r
            disc = b * b - c
            if disc >= 0:
                t = b - math.sqrt(disc)
                if t > 0:
                    best = min(best, t)
        ranges.append(best if best < rmax else math.inf)
    return ranges, -math.pi, inc


def test_lidar_detects_cylinder_people_not_big_objects():
    ranges, a0, inc = _synthetic_scan([(2.0, 0.5, 0.2), (-1.5, -2.0, 0.2), (3.0, -3.0, 1.0)])
    cl = ld.detect_humans(ranges, a0, inc, 0.16, 12.0)
    centers = sorted((round(c.cx, 1), round(c.cy, 1)) for c in cl)
    assert len(cl) == 2, centers                          # hình trụ r=1 m (rộng 2 m) bị loại
    for (tx, ty) in [(2.0, 0.5), (-1.5, -2.0)]:
        assert min(math.hypot(c.cx - tx, c.cy - ty) for c in cl) < 0.12


def test_lidar_merges_two_legs():
    ranges, a0, inc = _synthetic_scan([(2.0, 0.15, 0.06), (2.0, -0.15, 0.06)], n=1440)
    cl = ld.detect_humans(ranges, a0, inc, 0.16, 12.0)
    assert len(cl) == 1 and abs(cl[0].cy) < 0.05 and abs(cl[0].cx - 2.0) < 0.1


def test_static_fraction_filters_walls(lab_map):
    wall_pts = [(x, 3.92) for x in np.linspace(0, 1, 10)]
    free_pts = [(0.5 + 0.1 * k, 0.5) for k in range(5)]
    assert ld.static_fraction(wall_pts, lab_map.distance_to_obstacle) > 0.8
    assert ld.static_fraction(free_pts, lab_map.distance_to_obstacle) == 0.0


# ------------------------------------------------------------------ grid map

def test_free_width_matches_corridors(lab_map):
    l, r = lab_map.free_width(5.0, -3.43, 0.0)            # hành lang hẹp, hướng +x
    assert l + r == pytest.approx(1.0, abs=0.1)
    l, r = lab_map.free_width(5.0, 2.675, 0.0)            # hành lang rộng
    assert l + r == pytest.approx(2.5, abs=0.1)


def test_astar_desk_to_package(lab_map):
    path = lab_map.astar((1.5, 2.2), (8.6, 0.0), clearance=0.3)
    assert path and math.dist(path[0], (1.5, 2.2)) < 0.15 and math.dist(path[-1], (8.6, 0.0)) < 0.15
    for a, b in zip(path[:-1], path[1:]):
        for k in range(11):
            x, y = a[0] + (b[0] - a[0]) * k / 10, a[1] + (b[1] - a[1]) * k / 10
            assert lab_map.distance_to_obstacle(x, y) >= 0.25


# ------------------------------------------------------------------ yielding (P4)

def test_analytic_ttca_head_on():
    t, d = Y.analytic_ttca((0, 0), (0.5, 0), (5, 0.3), (-0.5, 0))
    assert t == pytest.approx(5.0) and d == pytest.approx(0.3)
    t, d = Y.analytic_ttca((0, 0), (0.5, 0), (-5, 0), (-0.5, 0))    # đi ra xa nhau
    assert t == 0.0 and d == pytest.approx(5.0)


def _run(policy, robot, human_fn, path, grid, T, dt=0.1, robot_moves=False):
    out = []
    for k in range(int(T / dt)):
        t = k * dt
        hs = human_fn(t)
        d = policy.step(t, robot, hs, path, grid)
        out.append((t, d))
    return out


def _straight(x0, y0, x1, y1, n=60):
    return [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) for k in range(n + 1)]


def test_no_human_continue(lab_map):
    pol = Y.YieldPolicy()
    d = pol.step(0.0, Y.RobotState(2.0, 2.7, 0.0), [], _straight(2, 2.7, 8, 2.7), lab_map)
    assert d.decision == Y.CONTINUE


def test_wide_corridor_head_on_avoids(lab_map):
    pol = Y.YieldPolicy()
    robot = Y.RobotState(2.5, 2.675, 0.0)
    path = _straight(2.5, 2.675, 8.5, 2.675)
    hp = scenarios.HumanPath('w', [(7.5, 3.2, 0), (2.0, 3.2, 0)], speed=0.7)

    def hf(t):
        x, y, vx, vy, *_ = hp.state(t)
        return [Y.Human(1, x, y, vx, vy)]
    res = _run(pol, robot, hf, path, lab_map, 3.0)
    names = {d.name for _, d in res}
    assert 'AVOID' in names and 'YIELD' not in names, names


def test_wide_corridor_avoid_gives_lane_shift(lab_map):
    """Hành lang rộng, người đi ngược chiều lệch về phía bắc -> AVOID kèm 2 điểm lệch làn về phía nam (bên phải
    robot), trước và sau chỗ gặp, cách tường đủ, khoảng cách ngang tới làn người ~avoid_separation."""
    p = Y.YieldParams()
    pol = Y.YieldPolicy(p)
    robot = Y.RobotState(2.5, 2.675, 0.0)
    path = _straight(2.5, 2.675, 8.5, 2.675)
    hp = scenarios.HumanPath('w', [(7.5, 3.2, 0), (2.0, 3.2, 0)], speed=0.7)
    ap = None
    for k in range(30):
        x, y, vx, vy, *_ = hp.state(k * 0.1)
        d = pol.step(k * 0.1, robot, [Y.Human(1, x, y, vx, vy)], path, lab_map)
        if d.avoid_path:
            ap = d.avoid_path
            assert d.decision == Y.AVOID
            break
    assert ap is not None and len(ap) == 2
    (x0, y0), (x1, y1) = ap
    assert robot.x + 0.4 < x0 < x1, ap                       # cả hai điểm phía trước, theo thứ tự
    for yy in (y0, y1):
        assert 2.675 - yy >= 0.3, ap                         # lệch sang nam (bên phải), xa làn người
        assert abs(3.2 - yy) >= p.avoid_separation - 0.05, ap
    for x, yy in ap:
        assert lab_map.distance_to_obstacle(x, yy) >= p.avoid_wall_clearance - 0.05


def test_avoid_path_switches_to_new_conflicting_person(lab_map):
    """Đang AVOID vì người đứng yên cạnh lối đi, rồi người đi ngược chiều thành xung đột chính -> tính lại lệch làn
    cho người mới (trước đây chỉ tìm trong 1 s đầu nên bỏ lỡ)."""
    pol = Y.YieldPolicy()
    robot = Y.RobotState(2.5, 2.675, 0.0)
    path = _straight(2.5, 2.675, 8.5, 2.675)
    stand = Y.Human(7, 4.0, 2.2)                               # đứng yên lệch nam 0.475 m
    d = pol.step(0.0, robot, [stand], path, lab_map)
    assert d.decision == Y.AVOID and pol.avoid_for == 7
    walker = Y.Human(8, 6.0, 2.75, -0.7, 0.0)                  # đi ngược chiều gần làn robot, gặp sớm hơn
    d = pol.step(0.1, robot, [stand, walker], path, lab_map)
    assert d.decision == Y.AVOID and pol.avoid_for == 8 and d.avoid_path, (d.reason, pol.avoid_for)


def test_no_avoid_path_in_narrow_corridor_or_when_too_close(lab_map):
    p = Y.YieldParams()
    path = _straight(2.4, -3.43, 8.5, -3.43)
    c = Y.find_conflicts(Y.RobotState(2.4, -3.43, 0.0), [Y.Human(1, 5.0, -3.43, -0.6, 0.0)], path, lab_map, p)[0]
    assert Y.find_avoid_path(Y.RobotState(2.4, -3.43, 0.0), c, path, lab_map, p) is None   # hẹp: không lệch được
    wide = _straight(2.5, 2.675, 8.5, 2.675)
    r = Y.RobotState(2.5, 2.675, 0.0)
    c = Y.find_conflicts(r, [Y.Human(1, 3.3, 3.1, -0.7, 0.0)], wide, lab_map, p)[0]
    assert c.pass_s < p.avoid_min_ahead
    assert Y.find_avoid_path(r, c, wide, lab_map, p) is None                              # quá gần, không kịp


def test_narrow_corridor_head_on_yields_then_resumes(lab_map):
    pol = Y.YieldPolicy()
    robot = Y.RobotState(2.4, -3.43, 0.0)                 # robot ở cửa hành lang hẹp
    path = _straight(2.4, -3.43, 8.5, -3.43)
    hp = scenarios.HumanPath('w', [(7.0, -3.43, 0), (2.9, -3.43, 0), (2.9, -1.8, 0), (1.0, -1.0, 0)], speed=0.6)

    def hf(t):
        x, y, vx, vy, *_ = hp.state(t)
        return [Y.Human(1, x, y, vx, vy)]
    res = _run(pol, robot, hf, path, lab_map, 20.0)
    seq = []
    for _, d in res:
        if not seq or seq[-1] != d.name:
            seq.append(d.name)
    assert 'YIELD' in seq and 'AVOID' not in seq[:seq.index('YIELD')], seq
    assert seq.index('CLEAR_TO_RESUME') > seq.index('YIELD'), seq
    assert seq[-1] == 'CONTINUE', seq
    y = [d for _, d in res if d.name == 'YIELD'][0]
    assert y.free_width < 0.44 and y.speed_limit == 0.0


def test_standing_blocker_yield_then_blocked(lab_map):
    p = Y.YieldParams(blocked_timeout=5.0)
    pol = Y.YieldPolicy(p)
    robot = Y.RobotState(2.0, -3.43, 0.0)
    path = _straight(2.0, -3.43, 8.5, -3.43)
    res = _run(pol, robot, lambda t: [Y.Human(3, 3.4, -3.43)], path, lab_map, 8.0)
    first = {d.name: t for t, d in reversed(res)}
    assert first['YIELD'] < 0.2 and 4.9 <= first['BLOCKED'] <= 5.3


def test_hysteresis_no_flicker_on_noise(lab_map):
    """Người đứng gần ngưỡng xung đột, vị trí nhiễu ±10 cm: quyết định không được nhảy liên tục."""
    rng = random.Random(1)
    pol = Y.YieldPolicy()
    robot = Y.RobotState(1.0, 0.0, 0.0)
    path = _straight(1.0, 0.0, 2.0, 0.0, n=10)            # path ngắn: robot sắp dừng gần người
    res = _run(pol, robot, lambda t: [Y.Human(1, 2.3 + rng.gauss(0, 0.1), 1.15 + rng.gauss(0, 0.1))],
               path, lab_map, 20.0)
    changes = sum(1 for (_, a), (_, b) in zip(res[:-1], res[1:]) if a.decision != b.decision)
    assert changes <= 4, changes


def test_direction_change_triggers_reassess(lab_map):
    pol = Y.YieldPolicy()
    robot = Y.RobotState(2.5, 2.675, 0.0)
    path = _straight(2.5, 2.675, 8.5, 2.675)
    # người đi dọc hành lang cùng chiều phía trước (không xung đột) rồi rẽ ngoặt quay lại
    hp = scenarios.HumanPath('w', [(4.0, 3.3, 0), (5.0, 3.3, 0), (4.2, 2.6, 0)], speed=0.8)

    def hf(t):
        x, y, vx, vy, *_ = hp.state(t)
        return [Y.Human(1, x, y, vx, vy)]
    res = _run(pol, robot, hf, path, lab_map, 3.0)
    reasons = [d.reason for _, d in res if d.decision in (Y.SLOW_DOWN, Y.YIELD)]
    assert any('đổi hướng' in r for r in reasons), [d.name for _, d in res]


def test_person_behind_wall_ignored(lab_map):
    pol = Y.YieldPolicy()
    robot = Y.RobotState(4.0, 2.675, 0.0)                 # hành lang rộng
    d = pol.step(0.0, robot, [Y.Human(1, 4.5, -3.43, 0, 0)], _straight(4, 2.675, 8, 2.675), lab_map)
    assert d.decision == Y.CONTINUE                        # người ở hành lang hẹp, cách khối tường


# ------------------------------------------------------------------ commands (PER.08)

@pytest.mark.parametrize('text,intent,target', [
    ('Con sen, đến đây', 'come_here', ''),
    ('robot lại đây nào', 'come_here', ''),
    ('Hãy đi tìm thùng kiện hàng máy tính Jetson', 'find_package', 'jetson'),
    ('tim kien hang', 'find_package', 'jetson'),
    ('Dừng lại!', 'stop', ''),
    ('đúng rồi', 'confirm', ''),
    ('tiếp tục đi', 'resume', ''),
    ('về trạm sạc', 'go_home', ''),
    ('come here please', 'come_here', ''),
    ('find the jetson box', 'find_package', 'jetson'),
])
def test_parse_command(text, intent, target):
    c = commands.parse_command(text)
    assert c is not None and c.intent == intent and c.target == target


def test_parse_command_wake_word_and_garbage():
    assert commands.parse_command('đến đây', require_wake_word=True) is None
    assert commands.parse_command('con sen đến đây', require_wake_word=True).intent == 'come_here'
    assert commands.parse_command('hôm nay trời đẹp quá') is None
    assert commands.parse_command('') is None


# ------------------------------------------------------------------ gestures (PER.09)

def _hand(extended, thumb='side'):
    """Bàn tay dựng đứng (cổ tay dưới, ngón hướng lên – y ảnh giảm dần)."""
    lm = [(0.5, 0.9)] + [(0, 0)] * 20
    th = {'side': [(0.42, 0.85), (0.36, 0.8), (0.31, 0.76), (0.27, 0.72)],
          'up': [(0.45, 0.82), (0.43, 0.72), (0.42, 0.62), (0.42, 0.50)],
          'in': [(0.45, 0.85), (0.45, 0.80), (0.48, 0.77), (0.50, 0.76)]}[thumb]
    lm[1:5] = th
    for k, (name, x) in enumerate([('index', 0.44), ('middle', 0.5), ('ring', 0.56), ('pinky', 0.61)]):
        mcp = 5 + 4 * k
        lm[mcp] = (x, 0.7)
        if extended.get(name):
            lm[mcp + 1], lm[mcp + 2], lm[mcp + 3] = (x, 0.6), (x, 0.53), (x, 0.47)
        else:   # gập: đầu ngón quay về gần lòng bàn tay
            lm[mcp + 1], lm[mcp + 2], lm[mcp + 3] = (x, 0.64), (x, 0.70), (x, 0.74)
    return lm


def test_gesture_classify():
    all4 = dict(index=1, middle=1, ring=1, pinky=1)
    assert gestures.classify(_hand(all4, 'side')) == 'OPEN_PALM'
    assert gestures.classify(_hand({}, 'in')) == 'FIST'
    assert gestures.classify(_hand({}, 'up')) == 'THUMBS_UP'
    assert gestures.classify(_hand(dict(index=1), 'in')) == 'POINTING'


def test_gesture_filter_and_wave():
    f = gestures.GestureFilter(window=10, ratio=0.7, cooldown=2.0)
    out = [f.update(k * 0.1, 'FIST') for k in range(12)]
    assert out.count('FIST') == 1                          # phát một lần rồi cooldown
    f = gestures.GestureFilter(window=12, cooldown=2.0)
    xs = [0.5, 0.58, 0.66, 0.58, 0.5, 0.42, 0.5, 0.58, 0.66, 0.58, 0.5, 0.42]
    res = [f.update(k * 0.1, 'OPEN_PALM', x) for k, x in enumerate(xs)]
    assert 'WAVE' in res


def test_noisy_standing_person_no_direction_change(lab_map):
    """Người đứng yên, vận tốc ước lượng nhiễu ngẫu nhiên đôi lúc vượt 0.3 m/s: không được báo 'đổi hướng'."""
    rng = random.Random(3)
    pol = Y.YieldPolicy()
    robot = Y.RobotState(0.0, 0.0, 0.0)
    for k in range(200):
        a = rng.uniform(-math.pi, math.pi)
        sp = abs(rng.gauss(0, 0.2))
        pol.step(k * 0.1, robot, [Y.Human(1, 1.5, 2.2, sp * math.cos(a), sp * math.sin(a))], None, lab_map)
        assert not pol.direction_changed(1, k * 0.1), k


def test_yield_holds_while_person_still_approaching(lab_map):
    """Đang YIELD ở cửa hành lang, /plan bị cũ (chỉ ra chỗ khác) nên find_conflicts không còn thấy xung đột,
    nhưng người vẫn đi thẳng tới robot -> KHÔNG được CLEAR cho tới khi người đã đi qua và rời xa."""
    pol = Y.YieldPolicy()
    robot = Y.RobotState(2.4, -3.43, 0.0)
    good = _straight(2.4, -3.43, 8.5, -3.43)
    stale = _straight(2.4, -3.43, 2.4, 0.5)            # plan cũ hướng lên phía bắc, không qua hành lang
    hp = scenarios.HumanPath('w', [(6.0, -3.43, 0), (3.0, -3.43, 0), (2.4, -2.6, 0), (0.5, -1.0, 0)], speed=0.6)
    seq, clear_d = [], []
    for k in range(250):
        t = k * 0.1
        x, y, vx, vy, *_ = hp.state(t)
        d = pol.step(t, robot, [Y.Human(1, x, y, vx, vy)], good if t < 1.0 else stale, lab_map)
        if not seq or seq[-1] != d.name:
            seq.append(d.name)
            if d.name == 'CLEAR_TO_RESUME':
                clear_d.append(math.hypot(x - robot.x, y - robot.y))
    assert seq.count('YIELD') == 1 and 'CLEAR_TO_RESUME' in seq, seq
    # chỉ CLEAR khi người đã đi qua và đang rời xa (không còn tiến lại)
    assert len(clear_d) == 1 and clear_d[0] > 1.0, clear_d


def test_wait_spot_steps_aside_at_corridor_mouth(lab_map):
    """Robot dừng nhường ở cửa hành lang hẹp, người đi ra theo hướng tây -> chỗ chờ phải cách quỹ đạo người
    xa hơn hẳn chỗ hiện tại, không nằm trong hành lang, và cách tường đủ."""
    p = Y.YieldParams()
    robot = Y.RobotState(1.93, -2.97, -0.6)
    hm = Y.Human(1, 5.0, -3.43, -0.5, 0.0)
    ws = Y.find_wait_spot(robot, [hm], lab_map, p)
    assert ws is not None
    x, y, c = ws
    assert abs(y + 3.43) >= 1.2 and abs(y + 3.43) >= abs(robot.y + 3.43) + 0.5, ws   # xa lối người đi ra
    assert c >= 0.9, ws
    assert x < 2.9 and lab_map.distance_to_obstacle(x, y) >= p.wait_wall_clearance
    assert math.hypot(x - robot.x, y - robot.y) <= p.wait_radius_max + 1e-6


def test_wait_spot_none_for_standing_or_without_map(lab_map):
    p = Y.YieldParams()
    robot = Y.RobotState(1.93, -2.97, 0.0)
    assert Y.find_wait_spot(robot, [Y.Human(1, 2.6, -3.43)], lab_map, p) is None        # người đứng yên
    assert Y.find_wait_spot(robot, [Y.Human(1, 5.0, -3.43, -0.5, 0.0)], None, p) is None


def test_policy_yield_gives_wait_pose_then_clears(lab_map):
    pol = Y.YieldPolicy()
    robot = Y.RobotState(2.4, -3.43, 0.0)
    path = _straight(2.4, -3.43, 8.5, -3.43)
    hp = scenarios.HumanPath('w', [(7.0, -3.43, 0), (2.2, -3.43, 0), (0.4, -3.35, 0)], speed=0.5)
    poses, names = [], []
    for k in range(300):
        t = k * 0.1
        x, y, vx, vy, *_ = hp.state(t)
        d = pol.step(t, robot, [Y.Human(1, x, y, vx, vy)], path, lab_map)
        names.append(d.name)
        if d.name == 'YIELD':
            poses.append(d.wait_pose)
        else:
            assert d.wait_pose is None
    assert poses and poses[0] is not None and len(set(poses)) == 1, set(poses)   # cố định suốt lúc YIELD
    assert 'CLEAR_TO_RESUME' in names


def test_wait_aside_no_clear_before_person_passes_anchor(lab_map):
    """Robot nhường ở cửa hành lang rồi đi tới chỗ chờ bên cạnh. Ở chỗ chờ, người không còn tiến về robot nữa,
    nhưng robot sẽ quay lại lối cũ -> chỉ CLEAR khi người đã qua điểm robot bắt đầu nhường."""
    pol = Y.YieldPolicy()
    rx, ry = 1.93, -2.97
    path = _straight(rx, ry, 2.4, -3.43, 10) + _straight(2.4, -3.43, 8.5, -3.43)[1:]
    hp = scenarios.HumanPath('w', [(7.0, -3.43, 0), (2.2, -3.43, 0), (0.4, -3.35, 0)], speed=0.5)
    clear_x = None
    for k in range(400):
        t = k * 0.1
        x, y, vx, vy, *_ = hp.state(t)
        d = pol.step(t, Y.RobotState(rx, ry, -0.6), [Y.Human(1, x, y, vx, vy)],
                     path if pol.state != Y.YIELD else None, lab_map)
        if d.wait_pose is not None:                       # robot tiến dần tới chỗ chờ, 0.26 m/s
            dx, dy = d.wait_pose[0] - rx, d.wait_pose[1] - ry
            n = math.hypot(dx, dy)
            if n > 0.03:
                rx, ry = rx + dx / n * 0.026, ry + dy / n * 0.026
        if d.name == 'CLEAR_TO_RESUME' and clear_x is None:
            clear_x = x
    assert clear_x is not None and clear_x < 1.93 - 0.3, clear_x       # người đã qua điểm nhường
    assert math.hypot(rx - 1.93, ry + 2.97) > 0.5                         # robot thật sự đã tránh sang bên


@pytest.mark.parametrize('vy', [-0.12, -0.06, 0.06, 0.12])
def test_wait_spot_robust_to_heading_noise(lab_map, vy):
    """Vận tốc người trong hành lang lệch vài độ (nhiễu định vị/tracker) -> chỗ chờ vẫn ở phía xa lối người đi ra
    (phía bắc), không được chọn khe giữa lối người và tường phía nam."""
    ws = Y.find_wait_spot(Y.RobotState(2.0, -3.06, -0.6), [Y.Human(1, 5.3, -3.43, -0.48, vy)], lab_map, Y.YieldParams())
    assert ws is not None and ws[1] > -2.4, ws


def test_occluded_person_kept_as_ghost(lab_map):
    """Robot nhường rồi sang chỗ chờ phía bắc; góc tường che hành lang nên người mất khỏi danh sách track ->
    vẫn chưa CLEAR (bóng ma); người ra khỏi hành lang, thấy lại với ID mới -> bóng ma được thay bằng track thật.
    Còn nếu đáng lẽ thấy (không bị che) mà không thấy quá ghost_visible_grace -> bỏ bóng ma."""
    pol = Y.YieldPolicy()
    path = _straight(1.93, -2.97, 2.4, -3.43, 10) + _straight(2.4, -3.43, 8.5, -3.43)[1:]
    rx, ry = 1.93, -2.97
    names = []
    for k in range(200):
        t = k * 0.1
        x = 6.0 - 0.5 * t
        if pol.state == Y.YIELD:
            rx, ry = 1.93, -1.97                        # đã đứng tránh sang bên
        occluded = 1.0 <= t < 6.0
        hs = [] if occluded else [Y.Human(1 if t < 1.0 else 9, x, -3.43, -0.5, 0.0)]
        d = pol.step(t, Y.RobotState(rx, ry, -0.6), hs, path, lab_map)
        names.append(d.name)
        if t >= 0.9 and occluded:
            assert d.name == 'YIELD', (t, d.name, d.reason)
            assert pol.ghosts, t
        if t >= 6.1:
            assert not pol.ghosts, t
    assert 'CLEAR_TO_RESUME' in names
    # không bị che: robot ở cửa hành lang nhìn thẳng vào trong, mất dấu -> bóng ma bị bỏ sau grace
    pol2 = Y.YieldPolicy()
    for k in range(60):
        t = k * 0.1
        hs = [] if t >= 1.5 else [Y.Human(1, 5.0 - 0.5 * t, -3.43, -0.5, 0.0)]
        pol2.step(t, Y.RobotState(1.93, -2.97, -0.6), hs, path, lab_map)
    assert pol2.state == Y.YIELD or not pol2.ghosts
    assert not pol2.ghosts


def test_wait_spot_keeps_away_from_standing_people(lab_map):
    """Người gọi robot đứng gần cửa hành lang -> chỗ chờ không được sát người đó (>= wait_person_clearance)."""
    p = Y.YieldParams()
    caller = Y.Human(2, 1.2, -1.6)
    ws = Y.find_wait_spot(Y.RobotState(1.92, -2.97, -0.6), [Y.Human(1, 5.3, -3.43, -0.5, 0.0), caller], lab_map, p)
    assert ws is not None and math.hypot(ws[0] - caller.x, ws[1] - caller.y) >= p.wait_person_clearance, ws


def test_no_wait_spot_when_person_already_close(lab_map):
    """Dừng khẩn cấp vì người đã sát robot -> không di chuyển sang bên (đứng yên)."""
    ws = Y.find_wait_spot(Y.RobotState(2.5, 2.675, 0.0), [Y.Human(1, 3.1, 2.9, -0.6, 0.0)], lab_map, Y.YieldParams())
    assert ws is None


def _avoid_cases(lab_map):
    """Path cong ở cửa hành lang rộng (sau một lần lệch làn) + người đi ngược chiều ở làn bắc, nhiều vị trí."""
    p = Y.YieldParams()
    path = _straight(1.2, 0.4, 2.0, 1.3, 10) + _straight(2.0, 1.3, 2.9, 3.35, 20)[1:] + \
        _straight(2.9, 3.35, 7.5, 2.675, 40)[1:]
    robot = Y.RobotState(1.2, 0.4, math.atan2(0.9, 0.8))
    rp = Y.remaining_path(path, robot, 50.0)
    for hx in np.arange(3.0, 6.0, 0.25):
        for s in np.arange(1.0, 5.0, 0.25):
            px, py, ph = Y.point_along(rp, s)
            hu = Y.Human(1, hx, 3.2, -0.7, 0.0)
            c = Y.Conflict(hu, 2.0, 0.5, 2.0, True, True, conflict_point=(hx, 3.2), pass_point=(px, py, ph),
                           pass_s=float(s))
            yield p, robot, c, path, hu


def test_avoid_path_never_enters_person_lane_on_curved_path(lab_map, monkeypatch):
    """Lỗi gặp trên sim (FSM, wide_headon): path cong làm 'lệch xa người' thành lệch vào đúng làn người đi tới
    -> YIELD gấp, cách 0.37 m. Mọi điểm lệch làn phải cách quỹ đạo dự đoán của người >= passing + nửa robot."""
    measure = Y._dist_to_segment

    def violations():
        n = 0
        for p, robot, c, path, hu in _avoid_cases(lab_map):
            ap = Y.find_avoid_path(robot, c, path, lab_map, p)
            seg = ((hu.x, hu.y), (hu.x + hu.vx * p.horizon, hu.y))
            need = p.passing_distance + p.robot_width / 2
            n += bool(ap) and any(measure(q, *seg) < need - 1e-6 for q in ap)
        return n
    assert violations() == 0
    monkeypatch.setattr(Y, '_dist_to_segment', lambda *a: math.inf)   # bỏ kiểm tra mới -> lỗi cũ phải xuất hiện
    assert violations() > 0


def test_avoid_path_points_must_be_ahead_of_robot(lab_map):
    """Robot quay lưng với chỗ gặp (/plan cũ) -> không trả điểm lệch làn ở phía sau."""
    p = Y.YieldParams()
    path = _straight(2.5, 2.675, 8.5, 2.675)
    hu = Y.Human(1, 5.0, 3.2, -0.7, 0.0)
    rp = Y.remaining_path(path, Y.RobotState(2.5, 2.675, 0.0), 50.0)
    px, py, ph = Y.point_along(rp, 2.0)
    c = Y.Conflict(hu, 2.0, 0.5, 2.5, True, True, conflict_point=(5.0, 3.2), pass_point=(px, py, ph), pass_s=2.0)
    assert Y.find_avoid_path(Y.RobotState(2.5, 2.675, 0.0), c, path, lab_map, p) is not None
    assert Y.find_avoid_path(Y.RobotState(2.5, 2.675, math.pi), c, path, lab_map, p) is None
