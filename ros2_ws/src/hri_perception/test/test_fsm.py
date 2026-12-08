"""Unit test cho Behavior Manager (core/fsm.py) với Nav giả lập."""
import math

from hri_perception.core import fsm as F


class FakeNav:
    def __init__(self):
        self.calls = []

    def send_route(self, token, pts, final_yaw):
        self.calls.append(('route', token, [tuple(p) for p in pts], final_yaw))

    def cancel(self):
        self.calls.append(('cancel',))

    def clear_costmaps(self):
        self.calls.append(('clear',))

    def backup(self, dist):
        self.calls.append(('backup', dist))

    def undock(self):
        self.calls.append(('undock',))

    def spin(self, angle):
        self.calls.append(('spin', angle))

    def kinds(self):
        return [c[0] for c in self.calls]

    def last(self, kind):
        return [c for c in self.calls if c[0] == kind][-1]


VPS = [F.Viewpoint('Storage Room', 7.8, 1.2, -0.5), F.Viewpoint('Storage Room', 7.8, -1.2, 0.5)]
ZONES = F.parse_zones(['Workspace:-2:-4:3:4', 'Storage Room:7:-4:10.5:4'])


def make(**kw):
    nav = FakeNav()
    status, signals = [], []
    fsm = F.BehaviorFSM(nav, F.FsmParams(**kw), status_cb=status.append, signal_cb=signals.append,
                        zones=ZONES, viewpoints=VPS, user_xy=(1.5, 2.2),
                        routes={'narrow': [(2.4, -3.43), (7.5, -3.43), (8.6, -1.0)]})
    fsm.tick(0.0, (0.0, 0.0, 0.0))
    return fsm, nav, status, signals


def go(fsm, nav, route='narrow'):
    fsm.on_command('go_to', route)
    return nav.last('route')[1]


def test_go_to_completes():
    fsm, nav, status, signals = make()
    tok = go(fsm, nav)
    assert fsm.state == F.NAVIGATING and nav.last('route')[2] == [(2.4, -3.43), (7.5, -3.43), (8.6, -1.0)]
    assert 'ack' in signals
    fsm.tick(50.0, (8.6, -1.0, 0.0))
    fsm.on_nav_result(tok, 'succeeded')
    assert fsm.state == F.IDLE and fsm.detail.startswith('Hoàn thành') and fsm.task is None
    assert status[-1].startswith('IDLE | Hoàn thành')


def test_go_to_coordinates_and_invalid():
    fsm, nav, *_ = make()
    fsm.on_command('go_to', '1, 2, 3, 4')
    assert nav.last('route')[2] == [(1.0, 2.0), (3.0, 4.0)]
    fsm2, nav2, *_ = make()
    fsm2.on_command('go_to', 'khong_co')
    assert fsm2.state == F.IDLE and 'route' not in nav2.kinds()


def test_undock_first_and_retry():
    fsm, nav, *_ = make()
    fsm.set_docked(True)
    fsm.on_command('go_to', 'narrow')
    assert fsm.state == F.UNDOCKING and nav.kinds() == ['undock']
    fsm.tick(31.0, None)
    assert nav.kinds() == ['undock', 'undock']                 # treo -> gửi lại
    fsm.on_undock_done(True)
    assert fsm.state == F.NAVIGATING and nav.kinds()[-1] == 'route'


def test_yield_wait_aside_then_resume_via_passed_waypoint():
    fsm, nav, _, signals = make()
    tok = go(fsm, nav)
    fsm.tick(10.0, (2.3, -3.4, 0.0))                           # qua waypoint cửa hành lang
    assert fsm.task.last_passed == (2.4, -3.43)
    fsm.on_decision('YIELD', 4)
    assert fsm.state == F.YIELDING and 'cancel' not in nav.kinds() and 'yield' in signals
    fsm.on_wait_pose(1.94, -1.97, 0.0)                         # preempt bằng goal chỗ chờ, không cancel
    wait_tok = nav.last('route')[1]
    assert wait_tok != tok and nav.last('route')[2] == [(1.94, -1.97)] and 'cancel' not in nav.kinds()
    fsm.on_nav_result(tok, 'canceled')                         # kết quả goal cũ bị bỏ qua
    assert fsm.state == F.YIELDING
    fsm.tick(10.5, (1.94, -1.97, 0.0))                         # quá wait_pose_timeout nhưng đã có chỗ chờ
    assert 'cancel' not in nav.kinds()
    fsm.on_decision('CLEAR_TO_RESUME', 4)
    assert fsm.state == F.RESUMING and nav.kinds()[-2:] == ['cancel', 'clear']
    n_routes = nav.kinds().count('route')
    fsm.tick(10.7, None)
    assert nav.kinds().count('route') == n_routes              # chưa xong cancel / clear -> chưa gửi
    fsm.on_cancel_done()
    fsm.on_clear_done()
    fsm.tick(10.9, None)
    assert fsm.state == F.NAVIGATING
    assert nav.last('route')[2] == [(2.4, -3.43), (7.5, -3.43), (8.6, -1.0)]   # quay lại qua cửa hành lang


def test_yield_without_wait_pose_stops_in_place():
    fsm, nav, *_ = make()
    go(fsm, nav)
    fsm.tick(5.0, (1.0, -1.0, 0.0))
    fsm.on_decision('YIELD', 2)
    fsm.tick(5.1, None)
    assert 'cancel' not in nav.kinds()
    fsm.tick(5.4, None)
    assert nav.kinds()[-1] == 'cancel'                         # không có chỗ chờ -> đứng yên
    fsm.on_cancel_done()
    fsm.on_decision('CLEAR_TO_RESUME', 2)
    assert fsm.state == F.NAVIGATING and nav.kinds()[-1] == 'route'   # gửi lại ngay (không cần xoá costmap)


def test_yield_wait_aside_disabled_cancels_immediately():
    fsm, nav, *_ = make(wait_aside=False)
    go(fsm, nav)
    fsm.on_decision('YIELD', 2)
    assert nav.kinds()[-1] == 'cancel'
    fsm.on_wait_pose(1.0, 1.0, 0.0)
    assert nav.kinds()[-1] == 'cancel'


def test_blocked_signals_and_resumes():
    fsm, nav, _, signals = make()
    go(fsm, nav)
    fsm.on_decision('YIELD', 3)
    fsm.on_decision('BLOCKED', 3)
    assert fsm.state == F.BLOCKED and 'blocked' in signals
    fsm.tick(1.0, None)
    fsm.on_cancel_done()
    fsm.on_decision('CLEAR_TO_RESUME', 3)
    assert fsm.state == F.NAVIGATING


def test_avoid_inserts_lane_shift_once_per_person():
    fsm, nav, *_ = make()
    fsm.on_command('go_to', '2.4,2.675,7.5,2.675,8.6,1.0')
    fsm.tick(5.0, (2.5, 2.675, 0.0))
    fsm.on_decision('AVOID', 0)                                # không rõ người -> không lệch làn
    fsm.on_avoid_path([(3.4, 2.2), (4.6, 2.2)])
    assert fsm.state == F.NAVIGATING and fsm.stats['avoids'] == 0
    fsm.on_humans([(5, 5.0, 3.2)])
    fsm.on_decision('AVOID', 5)
    fsm.on_avoid_path([(3.4, 2.2), (4.6, 2.2)])
    assert fsm.state == F.AVOIDING and 'cancel' not in nav.kinds()
    assert nav.last('route')[2] == [(3.4, 2.2), (4.6, 2.2), (7.5, 2.675), (8.6, 1.0)]
    n = len(nav.calls)
    fsm.on_avoid_path([(3.5, 2.2), (4.7, 2.2)])                # cùng người -> không lệch chồng
    assert len(nav.calls) == n
    fsm.on_decision('CONTINUE', 0)
    assert fsm.state == F.NAVIGATING and fsm.stats['avoids'] == 1


def test_baseline_ignores_social_decisions():
    fsm, nav, *_ = make(react_to_yield=False)
    go(fsm, nav)
    fsm.on_decision('YIELD', 1)
    fsm.on_wait_pose(1.0, 1.0, 0.0)
    fsm.on_decision('AVOID', 1)
    fsm.on_avoid_path([(1, 1), (2, 2)])
    assert fsm.state == F.NAVIGATING and nav.kinds() == ['route']


def test_stop_resume_cancel():
    fsm, nav, *_ = make()
    go(fsm, nav)
    fsm.on_command('stop')
    assert fsm.state == F.PAUSED and nav.kinds()[-1] == 'cancel'
    fsm.on_cancel_done()
    fsm.on_command('resume')
    assert fsm.state == F.NAVIGATING and nav.kinds()[-1] == 'route'
    fsm.on_command('cancel')
    assert fsm.state == F.IDLE and fsm.task is None


def test_abort_backs_up_then_fails_after_limit():
    fsm, nav, *_ = make(max_aborts=2)
    tok = go(fsm, nav)
    fsm.on_nav_result(tok, 'aborted')
    assert fsm.state == F.RECOVERING and nav.kinds()[-1] == 'backup'
    fsm.on_backup_done()
    assert fsm.state == F.NAVIGATING
    for _ in range(2):
        tok = nav.last('route')[1]
        fsm.on_nav_result(tok, 'aborted')
        fsm.on_backup_done()
    assert fsm.state == F.IDLE and 'THẤT BẠI' in fsm.detail


def test_succeeded_far_from_goal_resends():
    fsm, nav, *_ = make()
    tok = go(fsm, nav)
    fsm.tick(3.0, (2.0, -3.0, 0.0))                            # còn cách đích xa
    fsm.on_nav_result(tok, 'succeeded')
    assert fsm.state == F.NAVIGATING and nav.last('route')[1] != tok


def test_find_package_scans_viewpoints_and_reports_zone():
    fsm, nav, _, signals = make()
    fsm.on_command('find_package', 'jetson')
    tok = nav.last('route')[1]
    assert fsm.state == F.SEARCHING and nav.last('route')[2] == [(7.8, 1.2)] and nav.last('route')[3] == -0.5
    fsm.tick(30.0, (7.8, 1.2, -0.5))
    fsm.on_nav_result(tok, 'succeeded')
    assert nav.kinds()[-1] == 'spin' and fsm.task.scanning
    fsm.on_decision('YIELD', 9)                                # đang quay quét tại chỗ -> không nhường
    assert fsm.state == F.SEARCHING
    fsm.on_spin_done(True)                                     # không thấy -> điểm quan sát 2
    assert nav.last('route')[2] == [(7.8, -1.2)]
    fsm.on_package('raspberry', 9.0, 0.0)                      # nhãn khác -> bỏ qua
    assert fsm.state == F.SEARCHING
    fsm.on_package('jetson', 9.2, 0.0)
    assert fsm.state == F.REPORTING and 'Package found in Storage Room' in fsm.detail
    assert nav.kinds()[-1] == 'cancel' and 'found' in signals


def test_find_package_not_found():
    fsm, nav, *_ = make()
    fsm.on_command('find_package', 'jetson')
    for _ in range(2):
        tok = nav.last('route')[1]
        vp = nav.last('route')[2][0]
        fsm.tick(fsm.t + 10, (vp[0], vp[1], 0.0))
        fsm.on_nav_result(tok, 'succeeded')
        fsm.on_spin_done(True)
    assert fsm.state == F.REPORTING and 'Không tìm thấy' in fsm.detail


def test_package_seen_while_yielding_reported_after_clear():
    fsm, nav, *_ = make()
    fsm.on_command('find_package', 'jetson')
    fsm.on_decision('YIELD', 3)
    fsm.on_package('jetson', 9.2, 0.0)
    assert fsm.state == F.YIELDING
    fsm.tick(1.0, None)
    fsm.on_cancel_done()
    fsm.on_decision('CLEAR_TO_RESUME', 3)
    assert fsm.state == F.REPORTING and 'Storage Room' in fsm.detail


def test_approach_goal_faces_caller_and_ignores_caller_as_obstacle():
    fsm, nav, *_ = make()
    fsm.on_command('come_here')
    assert fsm.state == F.APPROACHING
    tok, pts, yaw = nav.last('route')[1:]
    gx, gy = pts[-1]
    assert abs(math.dist((gx, gy), (1.5, 2.2)) - 1.0) < 1e-6   # dừng cách người 1 m
    assert abs(math.atan2(2.2 - gy, 1.5 - gx) - yaw) < 1e-6    # quay mặt về người
    fsm.on_humans([(1, 1.5, 2.2), (2, 0.8, 1.0)])
    fsm.on_decision('YIELD', 1)                                # chính người gọi -> bỏ qua
    assert fsm.state == F.APPROACHING
    fsm.on_decision('YIELD', 2)                                # người khác -> nhường
    assert fsm.state == F.YIELDING
    fsm.tick(1.0, None)
    fsm.on_cancel_done()
    fsm.on_decision('CLEAR_TO_RESUME', 2)
    tok = nav.last('route')[1]
    fsm.tick(20.0, (gx, gy, yaw))
    fsm.on_nav_result(tok, 'succeeded')
    assert fsm.state == F.WAITING_TASK


def test_parsers():
    assert F.parse_route('1,2;3,4') == [(1.0, 2.0), (3.0, 4.0)]
    assert F.parse_routes(['a:1,2,3,4'])['a'] == [(1.0, 2.0), (3.0, 4.0)]
    assert F.parse_viewpoints(['Kho:1:2:0.5'])[0] == F.Viewpoint('Kho', 1.0, 2.0, 0.5)
    assert F.zone_of(8.0, 0.0, ZONES) == 'Storage Room' and F.zone_of(20, 20, ZONES) == ''


def test_stall_resends_goal_then_fails():
    fsm, nav, *_ = make(stall_timeout=30.0, max_aborts=1)
    tok = go(fsm, nav)
    for t in range(0, 31, 5):
        fsm.tick(float(t), (0.0, 0.0, 0.0))                    # Nav2 treo: robot không nhích
    assert nav.last('route')[1] == tok
    fsm.tick(31.0, (0.0, 0.0, 0.0))
    tok2 = nav.last('route')[1]
    assert tok2 != tok and fsm.state == F.NAVIGATING            # gửi lại (preempt)
    fsm.tick(40.0, (0.5, 0.0, 0.0))                            # có nhích -> đặt lại mốc
    fsm.tick(65.0, (0.55, 0.0, 0.0))
    assert nav.last('route')[1] == tok2
    fsm.tick(71.0, (0.55, 0.0, 0.0))
    assert fsm.state == F.IDLE and 'THẤT BẠI' in fsm.detail


def test_no_stall_while_yielding():
    fsm, nav, *_ = make(wait_aside=False)
    go(fsm, nav)
    fsm.tick(1.0, (0.0, 0.0, 0.0))
    fsm.on_decision('YIELD', 1)
    for t in range(2, 80, 5):
        fsm.tick(float(t), (0.0, 0.0, 0.0))
    assert fsm.state == F.YIELDING and nav.kinds().count('route') == 1


def test_avoid_cooldown_and_same_person_new_id():
    fsm, nav, *_ = make()
    fsm.on_command('go_to', '2.4,2.675,7.5,2.675,8.6,1.0')
    fsm.tick(5.0, (0.5, 0.5, 0.0))
    fsm.on_humans([(3, 1.5, 2.2)])
    fsm.on_decision('AVOID', 3)
    fsm.on_avoid_path([(0.9, 0.3), (1.9, 1.0)])
    assert fsm.stats['avoids'] == 1
    fsm.tick(6.0, None)
    fsm.on_humans([(4, 1.6, 2.25)])                            # cùng người gọi, tracker đổi ID
    fsm.on_decision('AVOID', 4)
    fsm.on_avoid_path([(1.2, 0.0), (2.2, 1.0)])
    assert fsm.stats['avoids'] == 1                            # trong cooldown
    fsm.tick(12.0, None)
    fsm.on_avoid_path([(1.3, 0.1), (2.3, 1.1)])
    assert fsm.stats['avoids'] == 1                            # hết cooldown nhưng là cùng người (gần vị trí cũ)
    fsm.on_humans([(5, 5.0, 3.2)])                             # người khác
    fsm.on_decision('AVOID', 5)
    fsm.on_avoid_path([(3.4, 2.2), (4.6, 2.2)])
    assert fsm.stats['avoids'] == 2
