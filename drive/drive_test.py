#!/usr/bin/env python3
"""テスト走行（Gazebo・実機共通）：profiles.yaml の動きを、config/<target>.yaml の上限・トピックで走らせる.

  python3 drive_test.py <target> <動き> [--yes] [--phases <出力>]   走らせる（自己位置推定のコンテナで）
  python3 drive_test.py <target> manual [--phases <出力>]           速度指令を送らない（実機を手で動かして録画する）
  python3 drive_test.py <target> <動き> --simulate                  計算した軌跡の表示だけ（ROS 不要）
  python3 drive_test.py <target> --list                             動きの一覧
  python3 drive_test.py <target> --record-topics                    録画するトピック（run_test.sh が使う）
  --profiles <yaml> で動きのファイルを変える（既定 drive/profiles.yaml。推定用の動きは calibration/motion.py が作る）
    target：gazebo、実機の車椅子 red・blue・white（drive/config/<target>.yaml）、または設定の yaml のパス

走る前に確かめる（1 つのノードで。どれかが欠けたら走らずに止める）：姿勢（feedback）が 15 s 以内に届き新しいこと、
指令のトピックを受けるノード（実機は whill_driver。録画は数えない）が 5 s 以内に見つかること。録画するトピックで無いものは表示するだけ。
走る前に、出発時の姿勢を基準に計算した軌跡を表示する（走ってよい範囲の確認は 2026-11-07 にユーザー指示でやめた）。
走行中は次のどれかで止める（0 の指令を出して終わる。終了コード 1）：
  - feedback_timeout より新しい姿勢が無い（姿勢は feedback：Gazebo は真値 /wheelchair/pose、実機は自己位置推定の /tf の
    map -> base（type: tf。ekf_localizer が 50 Hz で出す。フレームは localization_bringup の param/<target>/ekf_localizer.yaml の
    map_frame_id・base_frame_id。1 つのメッセージに入っている刻みのうち、今の時刻以下で最も新しいもの）。実機で自己位置推定が止まった）
  - ジョイスティックが倒された（実機。whill_driver も手での操作を優先する）
  - 1 区間が max_segment_time を超えた、Ctrl-C
confirm: true（実機）なら、計画を表示して Enter を押すまで走らない（何か入力して Enter なら取りやめ。--yes で省く）。
manual（動きのファイルには無い。実機用）は指令の publisher を作らず、Enter か Ctrl-C（SIGTERM）まで待つ。始めに自己位置推定の姿勢が
届いているかと、publish するノードが無い録画のトピックを表示する（欠けていても録画は続ける）。<phases> は manual と stop。
動作の開始時刻を <phases>（既定 /tmp/drive_phases.txt）に「<区間の名前> <時刻 [s]>」で書く（最後は stop。止まる区間は
stop_<label>_start / _end）。時刻は Gazebo は sim time、実機は ROS の時刻（壁時計）。
"""
import argparse
import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)   # localization_tools

MANUAL = 'manual'   # 速度指令を送らない（手で動かす）。動きのファイルには書かない
MANUAL_DESCRIPTION = '手で動かして録画（速度指令は送らない。Enter か Ctrl-C で終える。実機用）'
RAMP_DIRECTIONS = ('up', 'down')   # ランプの区間の向き：up は 0 から指令の値へ、down は指令の値から 0 へ
HEADING_SETTLE = 2.0   # 向きを合わせる終わりのランプ（heading）：指令が区間の w に届いてから、応答が落ち着いたとみなすまで [s]
HEADING_CMD_TOL = 1e-3   # 向きを合わせる終わりのランプ：指令が区間の w に届いたとみなす差 [rad/s]


def load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)


def config_path(target):
    return target if target.endswith('.yaml') else os.path.join(HERE, 'config', f'{target}.yaml')


def load_config(target):
    """設定（drive/config/<target>.yaml かそのパス）を読む."""
    path = config_path(target)
    if not os.path.isfile(path):
        names = sorted(f[:-5] for f in os.listdir(os.path.join(HERE, 'config')) if f.endswith('.yaml'))
        raise SystemExit(f'設定が無い：{path}（使えるのは {"・".join(names)}、または設定の yaml のパス）')
    return load_yaml(path)


# ---------------------------------------------------------------------------
# 動き（profiles.yaml）を、上限を掛けた区間の列にする
# ---------------------------------------------------------------------------

def expand(segments, i=None):
    """repeat を展開し、name・label の {i} を埋める."""
    out = []
    for s in segments:
        if 'repeat' in s:
            for k in range(int(s['repeat'])):
                out += expand(s['segments'], k)
        else:
            s = dict(s)
            for key in ('name', 'label'):
                if key in s and i is not None:
                    s[key] = str(s[key]).format(i=i)
            out.append(s)
    return out


def resolve(s, lim):
    """区間を {name, label, v, w, w_func, ramp, end: (種類, 値), expected} にする（速さは絶対値 m/s・rad/s）.

    入力：s 動きのファイルの区間 1 つ（dict）、lim 上限（config の limits）
    出力：区間（dict）。ramp は None か 'up'・'down'（time の間、v・w を 5 次の多項式で 0 から・0 へ変える）。
      heading [deg] のある ramp: down は、走り出してからの向きの変化の合計が heading で止まるようにランプを始める
      （end は ('heading', [rad])、ramp_time はランプの時間）
    """
    def frac(x, key):
        if abs(x) > 1.0 + 1e-9:
            raise ValueError(f'{key} は上限に対する割合（-1〜1）: {x}（区間 {s}）')
        return x

    seg = {'name': s.get('name', ''), 'label': s.get('label'), 'v': 0.0, 'w': 0.0, 'w_func': None, 'ramp': s.get('ramp')}
    if seg['ramp'] is not None and (seg['ramp'] not in RAMP_DIRECTIONS or 'time' not in s):
        raise ValueError(f'ramp は {"・".join(RAMP_DIRECTIONS)} のどれかで、終わりは time にする（区間 {s}）')
    if 'heading' in s and (seg['ramp'] != 'down' or float(s['heading']) * float(s.get('w', 0.0)) <= 0):
        raise ValueError(f'heading は ramp: down の区間だけで、符号は w と同じにする（区間 {s}）')
    if 'stop' in s:
        seg['name'] = seg['name'] or (f"stop {seg['label']}" if seg['label'] else 'stop')
        seg['end'] = ('time', float(s['stop']))
        seg['expected'] = float(s['stop'])
        return seg
    if 'slalom' in s:
        p = s['slalom']
        v = frac(float(p['v']), 'v') * lim['v_max']
        k = (2 * math.pi / p['wavelength']) ** 2 * p['amplitude']   # omega の振幅 = k v
        if k * v > 0.95 * lim['w_max']:
            v = 0.95 * lim['w_max'] / k   # omega が上限を超えないよう遅くする
        period = p['wavelength'] / v
        amp = k * v
        total = (int(p['cycles']) + 1) * period

        def w_func(t, amp=amp, period=period, total=total):
            a = amp / 2 if t < period / 2 or t >= total - period / 2 else amp
            return a * math.sin(2 * math.pi * t / period)

        seg.update(v=v, w_func=w_func, end=('time', total), expected=total, slalom=(amp, period))
        return seg
    w = frac(float(s.get('w', 0.0)), 'w') * lim['w_max']
    if 'radius' in s:
        v = float(s['radius']) * abs(w)
        vlim = lim['v_reverse_max'] if s.get('reverse') else lim['v_max']
        if v > vlim:
            w *= vlim / v
            v = vlim
        v = -v if s.get('reverse') else v
    else:
        fv = frac(float(s.get('v', 0.0)), 'v')
        v = fv * (lim['v_max'] if fv >= 0 else lim['v_reverse_max'])
    seg.update(v=v, w=w)
    if 'heading' in s:
        seg['end'] = ('heading', math.radians(float(s['heading'])))
        seg['ramp_time'] = float(s['time'])
        seg['expected'] = float(s['time'])   # ランプだけの時間（その前に w で回る時間は向きで決まる）
    elif 'time' in s:
        seg['end'] = ('time', float(s['time']))
        seg['expected'] = float(s['time'])
    elif 'yaw' in s:
        target = math.radians(float(s['yaw']))
        if w == 0 or target * w <= 0:
            raise ValueError(f'yaw と w の符号が合わない（区間 {s}）')
        seg['end'] = ('yaw', target)
        seg['expected'] = abs(target / w)
    elif 'distance' in s:
        if v == 0:
            raise ValueError(f'distance の区間は v が 0 でないこと（区間 {s}）')
        seg['end'] = ('distance', float(s['distance']))
        seg['expected'] = float(s['distance']) / abs(v)
    else:
        raise ValueError(f'区間の終わり（time・yaw・distance・stop・slalom）が無い（区間 {s}）')
    return seg


def build(cfg, profiles, name):
    if name not in profiles:
        raise SystemExit(f'動き {name} は無い。あるもの: {", ".join(profiles)}')
    return [resolve(s, cfg['limits']) for s in expand(profiles[name]['segments'])]


def smooth_step(x):
    """5 次の多項式 10x³ − 15x⁴ + 6x⁵（x = 0 で 0、1 で 1。両端で傾き・2 階微分が 0）.

    入力：x 0〜1 の割合（範囲の外は端の値にそろえる）
    出力：0〜1 の倍率
    """
    x = min(max(x, 0.0), 1.0)
    return x ** 3 * (10 - 15 * x + 6 * x * x)


def command_at(seg, t):
    """区間の開始から t 秒の指令.

    入力：seg 区間（resolve の出力）、t 区間の開始からの時間 [s]
    出力：(v [m/s], omega [rad/s])。ランプの区間は v・omega に smooth_step(t / time)（down は 1 − t / time）を掛ける
    """
    v, w = seg['v'], seg['w_func'](t) if seg['w_func'] else seg['w']
    if seg['ramp'] is None:
        return v, w
    x = t / seg['expected']
    k = smooth_step(x if seg['ramp'] == 'up' else 1.0 - x)
    return k * v, k * w


class HeadingRamp:
    """向きを合わせる終わりのランプ（heading のある ramp: down の区間）の指令.

    w で回り、ランプに入ってから止まるまでに回る角度の見込み g x |w| x (ramp_time / 2 + response_time) が、heading までの
    残りに届いたら、ramp_time 秒で u_ref (10s³ − 15s⁴ + 6s⁵)（s = 1 − 経過 / ramp_time）で 0 へ下げる
    （g x |w| x ramp_time / 2 はランプの指令の積分 x 倍率、g x |w| x response_time は応答の遅れの分で、指令が 0 になった後に回る）。
    倍率 g は、走り出してからの omega の指令の積分 C と向きの変化 θ の記録（track）から、
      基準 = 指令が w に届いてから HEADING_SETTLE 秒後（応答が落ち着いた定速の始め）、g = (θ − θ_基準) / (C − C_基準)
    で求める（長い区間の比なので角速度のばらつきに強く、走り出しで動かなかった分も入らない）。
    応答の遅れ response_time は姿勢からは分けられない（走り出しで動かなかった分と同じに見える）ので、設定で与える。
    """

    def __init__(self, seg, response_time):
        self.seg = seg
        self.response_time = response_time   # 車椅子の応答の遅れ（1 次遅れの時定数 + 姿勢の遅れ）[s]
        self.ref = None     # 基準の (C, θ)
        self.start = None   # ランプを始めた時刻（区間の開始から [s]）

    def find_ref(self, track):
        """track から基準（指令が w に届いてから HEADING_SETTLE 秒後の最初の記録）の (C, θ) を探す（無ければ None）."""
        reached = next((r[0] for r in track if abs(r[3] - self.seg['w']) <= HEADING_CMD_TOL), None)
        if reached is None:
            return None
        return next(((r[1], r[2]) for r in track if r[0] >= reached + HEADING_SETTLE), None)

    def __call__(self, t, track):
        """入力：t 区間の開始からの時間 [s]、track 走り出してからの記録 [(時刻, C, θ, 送った omega の指令)]
        出力：(v [m/s], omega の指令 [rad/s], 区間が終わったか)
        """
        s, ramp_time = self.seg, self.seg['ramp_time']
        if self.start is None:
            self.ref = self.ref or self.find_ref(track)
            _, c_now, th_now, _ = track[-1]
            if self.ref is not None and abs(c_now - self.ref[0]) > 0:
                g = (th_now - self.ref[1]) / (c_now - self.ref[0])
                excess = (g * abs(s['w']) * (ramp_time / 2 + self.response_time)
                          - (s['end'][1] - th_now) * math.copysign(1.0, s['w']))
                if excess >= 0:   # 届いた。行き過ぎた分（1 周期の刻みの分）だけランプを早く始めたことにする
                    self.start = t - excess / (g * abs(s['w']))
        if self.start is None:
            return s['v'], s['w'], False
        x = (t - self.start) / ramp_time
        k = smooth_step(1.0 - x)
        return k * s['v'], k * s['w'], x >= 1.0


def commander(seg, response_time):
    """区間の指令を返す関数を作る.

    入力：seg 区間（resolve の出力）、response_time 応答の遅れ [s]（config の heading_response_time。heading の区間だけが使う）
    出力：f(t, track) -> (v, omega の指令, 区間が終わったか)。t は区間の開始からの時間 [s]、track は走り出してからの記録
      [(時刻, omega の指令の積分, 向きの変化, 送った omega の指令)]（heading の区間だけが使い、終わりを決める）
    """
    if seg['end'][0] == 'heading':
        return HeadingRamp(seg, response_time)
    return lambda t, track: (*command_at(seg, t), False)


# ---------------------------------------------------------------------------
# 計算した軌跡
# ---------------------------------------------------------------------------

def simulate(segs, w_scale, dt=0.01):
    """出発時の姿勢を原点・x 軸前向きとした一輪車モデル（omega は w_scale 倍、遅れなし）。(区間ごとの要約, 軌跡)."""
    x = y = yaw = 0.0
    pts = [(0.0, 0.0)]
    rows = []
    t_all = commanded = w_cmd = 0.0   # 走り出してからの時間・omega の指令の積分・直前の omega の指令
    track = []   # 走り出してからの記録（heading の区間が使う）
    for s in segs:
        kind, target = s['end']
        t = dyaw = dist = 0.0
        cmd = commander(s, 0.0)   # 計画のモデルには遅れが無い
        while True:
            track.append((t_all, commanded, yaw, w_cmd))   # yaw は走り出してからの向きの変化
            v, w_cmd, done = cmd(t, track)
            if done:
                break
            if kind == 'time' and t >= target - 1e-9:
                break
            if kind == 'yaw' and abs(dyaw) >= abs(target):
                break
            if kind == 'distance' and dist >= target:
                break
            if t > 600:
                raise RuntimeError(f'区間 {s["name"]} が終わらない')
            w = w_cmd * w_scale
            commanded += w_cmd * dt
            t_all += dt
            x += v * dt * math.cos(yaw + 0.5 * w * dt)
            y += v * dt * math.sin(yaw + 0.5 * w * dt)
            yaw += w * dt
            dyaw += w * dt
            dist += abs(v) * dt
            t += dt
            pts.append((x, y))
        rows.append((s, t, x, y, math.degrees(yaw)))
    return rows, np.array(pts)


def plan_report(cfg, segs, name):
    rows, pts = simulate(segs, cfg.get('sim_omega_scale', 1.0))
    lines = [f"動き {name}（{cfg['target']}、上限 v {cfg['limits']['v_max']} m/s・後退 {cfg['limits']['v_reverse_max']} m/s・"
             f"omega {cfg['limits']['w_max']} rad/s）"]
    for s, t, x, y, yaw in rows:
        kind, target = s['end']
        end = {'time': f'{target:.1f} s', 'yaw': f'{math.degrees(target):+.0f} deg', 'distance': f'{target:.2f} m',
               'heading': f'total {math.degrees(target):+.0f} deg'}[kind]
        w = f"slalom ±{s['slalom'][0]:.2f}" if s.get('slalom') else f"{s['w']:+.2f}"
        w = f"ramp {s['ramp']} {w}" if s['ramp'] else w
        lines.append(f"  {s['name']:<20} v {s['v']:+.2f} m/s  w {w:>12} rad/s  until {end:<9} "
                     f"({t:5.1f} s) -> 前 {x:+5.2f} m, 左 {y:+5.2f} m, 向き {yaw:+6.0f} deg")
    total = sum(r[1] for r in rows)
    lines.append(f"  計 {total:.1f} s、前 {pts[:, 0].min():+.2f}〜{pts[:, 0].max():+.2f} m、"
                 f"左 {pts[:, 1].min():+.2f}〜{pts[:, 1].max():+.2f} m（出発時の車体の中心を基準）")
    return '\n'.join(lines)


# ---------------------------------------------------------------------------
# 走らせる（ROS）
# ---------------------------------------------------------------------------

def yaw_of(q):
    """クォータニオンの yaw [rad]（Z-Y-X のオイラー角の Z）."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def record_manual(node, cfg, fb_name, phases_path):
    """manual：指令は送らず、Enter か Ctrl-C まで待つ（録画は run_test.sh がしている）。区間は manual と stop."""
    import select
    import time as _time

    import rclpy

    # 指令と /initialpose は、手で動かすときは publish するノードが無いのがふつうなので調べない
    topics = [t for t in cfg.get('record_topics', []) if t not in (cfg['command']['topic'], '/initialpose')]
    phases = []
    watch_stdin = True
    reported = False
    t_start = _time.monotonic()
    print('速度指令は送らない（録画だけ）。手で動かし、終えるときは Enter か Ctrl-C。', flush=True)
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)
            if not phases and node.now() > 0.0:
                phases.append((MANUAL, node.now()))
            if not reported:
                fresh = node.pose is not None and _time.monotonic() - node.pose_mono <= cfg['feedback_timeout']
                missing = [t for t in topics if node.count_publishers(t) == 0]
                if (fresh and not missing) or _time.monotonic() - t_start > 5.0:
                    reported = True
                    print(f"自己位置推定の姿勢（{fb_name}）：{'届いている' if fresh else '届いていない（録画は続ける）'}")
                    if missing:
                        print(f"publish するノードが無いトピック（録画は続ける）：{', '.join(missing)}")
                    print('録画中', flush=True)
            if watch_stdin and select.select([sys.stdin], [], [], 0)[0]:
                if sys.stdin.readline():
                    break
                watch_stdin = False   # 入力が閉じている（端末でない）。Ctrl-C・SIGTERM で終える
    except KeyboardInterrupt:
        pass
    finally:
        if phases:
            phases.append(('stop', node.now()))
        with open(phases_path, 'w') as f:
            f.writelines(f'{n} {t:.3f}\n' for n, t in phases)
        node.destroy_node()
        rclpy.shutdown()
    print(f'録画を終える（{_time.monotonic() - t_start:.1f} s）', flush=True)
    return 0


def run(cfg, segs, name, args):
    """segs（速度指令の区間の列）を走らせる。segs が None なら manual（指令を送らない）."""
    import time as _time

    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy

    fb_cfg, cmd_cfg, joy_cfg = cfg['feedback'], cfg['command'], cfg.get('joystick')
    if fb_cfg['type'] == 'tf':   # 自己位置推定の /tf の map -> base
        sys.path.insert(0, os.path.join(ROOT, 'common'))
        from env_files import node_params
        ekf = node_params(cfg['target'], 'ekf_localizer')
        frames = (ekf.get('map_frame_id', 'map'), ekf.get('base_frame_id', 'base_link'))
        fb_name = f'/tf の {frames[0]} -> {frames[1]}'
    else:
        fb_name = fb_cfg['topic']

    class Driver(Node):

        def __init__(self):
            super().__init__('drive_test', parameter_overrides=[
                Parameter('use_sim_time', value=bool(cfg.get('use_sim_time', False)))])
            if cmd_cfg['type'] == 'twist_stamped':
                from geometry_msgs.msg import TwistStamped as CmdType
            else:
                from geometry_msgs.msg import Twist as CmdType
            self.cmd_type = CmdType
            # manual は指令の publisher を作らない
            self.pub = None if segs is None else self.create_publisher(CmdType, cmd_cfg['topic'], 10)
            self.pose = None        # (x, y, yaw) 車体
            self.pose_time = None   # 受け取った時刻（このノードの時計）
            self.pose_mono = None   # 受け取った時刻（壁時計。sim time の時計が止まっても古さを測れるように）
            if fb_cfg['type'] == 'pose':
                from geometry_msgs.msg import Pose
                self.create_subscription(Pose, fb_cfg['topic'], lambda m: self.on_pose(m), qos_profile_sensor_data)
            elif fb_cfg['type'] == 'tf':
                from tf2_msgs.msg import TFMessage
                self.create_subscription(TFMessage, '/tf', self.on_tf,
                                         QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
            else:
                raise SystemExit(f"feedback の type は pose か tf：{fb_cfg['type']}")
            self.joy = 0.0
            if joy_cfg:
                from geometry_msgs.msg import Vector3Stamped
                self.create_subscription(Vector3Stamped, joy_cfg['topic'], self.on_joy, qos_profile_sensor_data)

        def on_pose(self, p):
            """車体の姿勢（geometry_msgs/Pose）."""
            if self.now() == 0.0:
                return   # sim time の時計が動き出す前。受け取った時刻が分からない
            self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))
            self.pose_time = self.now()
            self.pose_mono = _time.monotonic()

        def on_tf(self, m):
            """/tf の map -> base。ekf_localizer は 1 つのメッセージで前後の刻みを送り直すので、今の時刻以下で最も新しい stamp を使う."""
            now = self.now()
            if now == 0.0:
                return
            best = None
            for tr in m.transforms:
                if tr.header.frame_id != frames[0] or tr.child_frame_id != frames[1]:
                    continue
                st = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
                if st <= now and (best is None or st > best[0]):
                    best = (st, tr.transform)
            if best is None:
                return
            t = best[1]
            self.pose = (t.translation.x, t.translation.y, yaw_of(t.rotation))
            self.pose_time = now
            self.pose_mono = _time.monotonic()

        def on_joy(self, m):
            self.joy = max(abs(m.vector.x), abs(m.vector.y))

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def send(self, v, w):
            msg = self.cmd_type()
            tw = msg
            if cmd_cfg['type'] == 'twist_stamped':
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = cmd_cfg.get('frame_id', 'base_link')
                tw = msg.twist
            tw.linear.x, tw.angular.z = float(v), float(w)
            self.pub.publish(msg)

    # Ctrl-C で rclpy が通信を閉じると、止めるための 0 の指令を送れない。rclpy には Ctrl-C を処理させず、
    # KeyboardInterrupt を受けてから 0 を送って終わる
    from rclpy.signals import SignalHandlerOptions
    import signal

    def on_term(signum, frame):   # docker の停止（SIGTERM）でも 0 を送って終わる
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, on_term)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Driver()
    if segs is None:
        return record_manual(node, cfg, fb_name, args.phases)
    dt = 1.0 / float(cmd_cfg.get('rate', 50.0))
    phases = []
    reason = None

    def stop_robot(n=25):
        for _ in range(n):
            node.send(0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.02)

    def stale():
        """姿勢の古さ [s]（壁時計）."""
        return _time.monotonic() - node.pose_mono

    try:
        wall_limit = 15.0
        t_wait = _time.monotonic()
        while (node.now() == 0.0 or node.pose is None) and _time.monotonic() - t_wait < wall_limit:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.pose is None:
            raise RuntimeError(f"姿勢（{fb_name}）が {wall_limit:.0f} s 届かない。自己位置推定（実機）・Gazebo が動いているか確かめる")
        t_wait = _time.monotonic()   # 新しい姿勢が届き続けていること（止まった推定の最後の値で走り出さない）
        while stale() > cfg['feedback_timeout'] and _time.monotonic() - t_wait < 3.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        if stale() > cfg['feedback_timeout']:
            raise RuntimeError(f"姿勢（{fb_name}）が {stale():.1f} s 更新されていない")

        def receivers(topic=cmd_cfg['topic']):
            """指令を受けるノード（録画の ros2 bag record も購読するので数えない）."""
            return [i.node_name for i in node.get_subscriptions_info_by_topic(topic)
                    if not i.node_name.startswith('rosbag2')]
        t_wait = _time.monotonic()   # 見つかるまで（ふつう 0.1 s 以内、ときどき 1 s 余り）
        while not receivers() and _time.monotonic() - t_wait < 5.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        names = [t for t, _ in node.get_topic_names_and_types()]
        if not receivers():
            found = ', '.join(t for t in names if t.endswith('whill_node/cmd_vel') and receivers(t)) or 'なし'
            raise RuntimeError(f"{cmd_cfg['topic']} を受けるノードが無い（実機は whill_driver。車椅子の色（run_test.sh <red|blue|white>）"
                               f"と自己位置推定の env:=<色> を確かめる）。見つかった車椅子の指令：{found}")
        missing = [t for t in cfg.get('record_topics', []) if t not in names]
        if missing:
            print(f"まだ無いトピック（録画は続ける）：{', '.join(missing)}", flush=True)
        if joy_cfg and node.joy > joy_cfg['threshold']:
            raise RuntimeError('ジョイスティックが倒れている')
        print(plan_report(cfg, segs, name), flush=True)
        if cfg.get('confirm') and not args.yes:
            print(f"\n指令のトピック {cmd_cfg['topic']}、姿勢 {fb_name}。周りの安全を確かめ、"
                  "ジョイスティックですぐ止められるようにしてから、Enter を押すと走り出す（何か入力して Enter なら取りやめ）：",
                  flush=True)
            if input().strip():
                raise RuntimeError('取りやめた')
            for _ in range(10):   # 入力を待つ間に溜まった姿勢を読む
                rclpy.spin_once(node, timeout_sec=0.02)
            if stale() > cfg['feedback_timeout']:
                raise RuntimeError(f"姿勢（{fb_name}）が {stale():.1f} s 更新されていない")
        turned = commanded = 0.0   # 走り出してからの向きの変化・omega の指令の積分 [rad]（heading の区間が使う）
        w_sent, t_sent = 0.0, node.now()   # 最後に送った omega の指令とその時刻
        track = []   # 走り出してからの記録 [(時刻, commanded, turned, w_sent)]（heading の区間が使う）
        for s in segs:
            cmd = commander(s, float(cfg['heading_response_time']))
            t0 = node.now()
            m0 = _time.monotonic()          # 区間の打ち切りは壁時計でも測る
            last_now, last_now_mono = t0, m0   # 時計（sim time）が止まっていないか
            if s['label']:
                phases.append((f"stop_{s['label']}_start", t0))
            else:
                phases.append((s['name'], t0))
            kind, target = s['end']
            prev = node.pose
            dyaw = dist = 0.0
            while True:
                rclpy.spin_once(node, timeout_sec=dt)
                now = node.now()
                el = now - t0
                mono = _time.monotonic()
                if now != last_now:
                    last_now, last_now_mono = now, mono
                elif mono - last_now_mono > 1.0:
                    raise RuntimeError('時計（/clock）が 1 s 進んでいない（Gazebo が止まった）')
                if node.pose is not prev and node.pose is not None:
                    d = math.atan2(math.sin(node.pose[2] - prev[2]), math.cos(node.pose[2] - prev[2]))
                    dyaw += d
                    turned += d
                    dist += math.hypot(node.pose[0] - prev[0], node.pose[1] - prev[1])
                    prev = node.pose
                commanded += w_sent * (now - t_sent)
                t_sent = now
                track.append((now, commanded, turned, w_sent))
                v_cmd, w_cmd, done = cmd(el, track)
                if done:
                    break
                if kind == 'time' and el >= target:
                    break
                if kind == 'yaw' and abs(dyaw) >= abs(target):
                    break
                if kind == 'distance' and dist >= target:
                    break
                if stale() > cfg['feedback_timeout']:
                    raise RuntimeError(f"姿勢が {stale():.2f} s 届いていない（{fb_name}）")
                if joy_cfg and node.joy > joy_cfg['threshold']:
                    raise RuntimeError('ジョイスティックが倒された（手での操作）')
                if el > cfg['max_segment_time'] or mono - m0 > cfg['max_segment_time']:
                    raise RuntimeError(f"区間 {s['name']} が {cfg['max_segment_time']} s で終わらない")
                node.send(v_cmd, w_cmd)
                w_sent = w_cmd
            if s['label']:
                phases.append((f"stop_{s['label']}_end", node.now()))
            print(f"{s['name']}: {node.now() - t0:.2f} s, yaw {math.degrees(dyaw):+.1f} deg, {dist:.2f} m", flush=True)
        phases.append(('stop', node.now()))
    except (RuntimeError, KeyboardInterrupt) as e:
        reason = str(e) or 'Ctrl-C'
    finally:
        stop_robot()
        with open(args.phases, 'w') as f:
            f.writelines(f'{n} {t:.3f}\n' for n, t in phases)
        node.destroy_node()
        rclpy.shutdown()
    if reason:
        print(f'止めた：{reason}', file=sys.stderr)
        return 1
    print('\n'.join(f'{n} {t:.3f}' for n, t in phases))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('target')
    ap.add_argument('profile', nargs='?')
    ap.add_argument('--profiles', default=os.path.join(HERE, 'profiles.yaml'))
    ap.add_argument('--simulate', action='store_true')
    ap.add_argument('--yes', action='store_true', help='確認を省く（confirm: true でも）')
    ap.add_argument('--phases', default='/tmp/drive_phases.txt')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--record-topics', action='store_true')
    ap.add_argument('--describe', action='store_true', help='動きと設定を 1 行で（録画の情報ファイル用）')
    # parse_args は省略できる位置引数（動き）がオプションの後にあると受け取れない（unrecognized arguments になる）ので、
    # オプションと位置引数が混ざっていても読めるようにする
    args = ap.parse_intermixed_args()
    cfg = load_config(args.target)
    profiles = load_yaml(args.profiles)
    if args.record_topics:
        print(' '.join(cfg['record_topics']))
        return 0
    if args.list or not args.profile:
        for k, p in profiles.items():
            print(f"{k:<10} {p.get('description', '')}")
        print(f'{MANUAL:<10} {MANUAL_DESCRIPTION}')
        return 0
    segs = None if args.profile == MANUAL else build(cfg, profiles, args.profile)
    if args.describe:
        lim = cfg['limits']
        who = f"車椅子 {cfg['target']}。" if cfg['target'] != 'gazebo' else ''
        if segs is None:
            print(f'{who}{MANUAL_DESCRIPTION}')
            return 0
        print(f"{who}{profiles[args.profile].get('description', '')}。上限 v {lim['v_max']}・後退 {lim['v_reverse_max']} m/s・"
              f"omega {lim['w_max']} rad/s")
        return 0
    if args.simulate:
        if segs is None:
            print(f'{MANUAL}：{MANUAL_DESCRIPTION}')
        else:
            print(plan_report(cfg, segs, args.profile))
        return 0
    return run(cfg, segs, args.profile, args)


if __name__ == '__main__':
    sys.exit(main())
