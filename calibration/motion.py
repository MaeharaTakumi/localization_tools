#!/usr/bin/env python3
"""パラメータ推定用の動き（param/motion.yaml）を、drive/drive_test.py の動きのファイル（profiles.yaml と同じ形）にする.

  python3 calibration/motion.py <gazebo|red|blue|white> --out <profiles の yaml>   # 動き calibration を書く（run_calibration.sh が使う）
  python3 calibration/motion.py <gazebo|red|blue|white> [--simulate]               # 走る前の計画（計算した軌跡）を表示する

速さは m/s・rad/s の値を drive/config/<target>.yaml の上限に対する割合に直す（上限を超えたら止める）。
"""
import argparse
import math
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(os.path.dirname(HERE), 'drive')]
from drive_test import build, config_path, load_config, plan_report  # noqa: E402
from params import load  # noqa: E402

NAME = 'calibration'


def profile(cfg, m):
    lim = cfg['limits']

    def frac(key, limit_key):
        x = float(m[key])
        if not 0 < x <= lim[limit_key] + 1e-9:
            raise SystemExit(f'param/motion.yaml の {key} {x} は 0 より大きく、上限 {limit_key} {lim[limit_key]} 以下にする'
                             f'（{config_path(cfg.get("target", ""))}）')
        return x / lim[limit_key]

    w, v = frac('spin_omega', 'w_max'), frac('straight_v', 'v_max')
    stop, turns, t_straight = float(m['stop_time']), int(m['spin_turns']), float(m['straight_time'])
    t_ramp, t_ramp_v = float(m['spin_ramp_time']), float(m['straight_ramp_time'])
    ramp_yaw = math.degrees(float(m['spin_omega']) * t_ramp / 2)   # ランプ 1 つで回る角度 [deg]（多項式の 0〜1 の積分は 1/2）
    segs = [{'name': 'left turn ramp up', 'w': w, 'ramp': 'up', 'time': t_ramp}]   # 旋回の始まり：0 から spin_omega へ
    for k in range(turns - 1):   # その場で左に 1 周ずつ（spin5 と同じ名前）。始まりのランプの分を最初の周から引く
        segs.append({'name': 'left turn' + (f' lap {k + 1}' if k else ''), 'w': w, 'yaw': 360.0 - (ramp_yaw if k == 0 else 0.0)})
    # 最後の周：走り出してからの向きの変化が spin_turns 周ちょうどで止まるよう、実際の角速度からランプを始める時刻を決めて 0 へ
    # （直進を出発時と同じ向きにする。drive_test.py の heading）
    segs += [{'name': f'left turn lap {turns} + ramp down', 'w': w, 'ramp': 'down', 'time': t_ramp, 'heading': 360.0 * turns},
             {'stop': stop, 'label': 'spin'},
             {'name': 'straight ramp up', 'v': v, 'ramp': 'up', 'time': t_ramp_v},   # 直進の始まり：0 から straight_v へ
             # ランプで進む straight_v x straight_ramp_time / 2 の分だけ定速を短くし、道のりを straight_v x straight_time のままにする
             {'name': 'straight', 'v': v, 'time': t_straight - t_ramp_v / 2},
             {'stop': stop, 'label': 'end'}]
    desc = (f"パラメータ推定用（calibration/param/motion.yaml）：その場で左に {turns} 周（{m['spin_omega']} rad/s。"
            f"前後に {t_ramp:g} s のランプ）→ "
            f"止まる → 直進 {m['straight_v']} m/s x {t_straight:g} s（始まりに {t_ramp_v:g} s のランプ） = {float(m['straight_v']) * t_straight:.1f} m（片道）→ 止まる")
    return {'description': desc, 'segments': segs}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('target', help='gazebo・red・blue・white（drive/config/<target>.yaml）か設定の yaml のパス')
    ap.add_argument('--out', default='', help='動きのファイル（drive_test.py の --profiles）を書く')
    ap.add_argument('--simulate', action='store_true', help='走る前の計画を表示する（--out が無いときの既定）')
    args = ap.parse_args()
    cfg = load_config(args.target)
    prof = {NAME: profile(cfg, load('motion')['motion'])}
    if args.out:
        with open(args.out, 'w') as f:
            yaml.safe_dump(prof, f, sort_keys=False, allow_unicode=True)
        print(f'wrote {args.out}')
    if args.simulate or not args.out:
        print(plan_report(cfg, build(cfg, prof, NAME), NAME))
    return 0


if __name__ == '__main__':
    sys.exit(main())
