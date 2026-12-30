#!/usr/bin/env python3
"""阶段五 L9 实验驱动：每组重启 Nav2，保证 DWB 静态参数（sim_time、
BaseObstacle.scale）真正生效。

用法（先确保没有手动启动的仿真）：
    source /opt/ros/humble/setup.bash && source install/setup.bash
    python3 experiments/run_l9.py --pilot              # 基线 3 任务 × 5 次
    python3 experiments/run_l9.py --all                # L9 × 3 任务 × 5 次
    python3 experiments/run_l9.py --combo 3            # 只跑第 3 组

每组流程：生成临时 params 文件 -> ros2 launch（headless）-> 等待 Nav2 就绪
-> 逐任务调用 run_experiment.py（--append）-> 关闭 launch。
"""

import argparse
import copy
import os
import signal
import socket
import subprocess
import sys
import time

import yaml

from params import L9, combo_from_row, nav2_yaml_overrides

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
BASE_PARAMS = os.path.join(ROOT, 'diff_chassis_nav', 'config', 'nav2_params.yaml')
TMP_PARAMS = '/tmp/nav2_params_combo{}.yaml'
NAV_LOG = '/tmp/l9_combo{}.nav.log'

TASKS = ['straight_channel', 'corner', 'narrow_passage']


def deep_merge(dst, src):
    for k, v in src.items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            deep_merge(dst[k], v)
        else:
            dst[k] = copy.deepcopy(v)
    return dst


def write_params(combo, path):
    with open(BASE_PARAMS) as f:
        cfg = yaml.safe_load(f)
    deep_merge(cfg, nav2_yaml_overrides(combo))
    with open(path, 'w') as f:
        yaml.safe_dump(cfg, f, sort_keys=False, allow_unicode=True)


def gazebo_port_free(port=11345):
    """检查 Gazebo master 端口是否空闲（残留 gzserver 会静默占用）。"""
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(('0.0.0.0', port))
        return True
    except OSError:
        return False
    finally:
        s.close()


def wait_port_free(port=11345, timeout=60):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if gazebo_port_free(port):
            return True
        time.sleep(2)
    return False


def launch_nav(params_file, log_path, extra=()):
    cmd = [
        'ros2', 'launch', 'diff_chassis_nav', 'nav.launch.py',
        'gui:=false', 'use_rviz:=false', 'enable_pedestrians:=true',
    ]
    if params_file:
        cmd.append('params_file:=' + params_file)
    cmd += list(extra)
    log = open(log_path, 'w')
    print(f'  launch: {" ".join(cmd)}')
    return subprocess.Popen(cmd, start_new_session=True,
                            stdout=log, stderr=subprocess.STDOUT), log


def _cli(args):
    try:
        r = subprocess.run(args, capture_output=True, text=True, timeout=20)
        return r.stdout
    except subprocess.TimeoutExpired:
        return ''


def wait_ready(proc, timeout=180):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if proc.poll() is not None:
            print('  ! launch 进程已退出，检查 /tmp/l9_combo*.nav.log')
            return False
        actions = _cli(['ros2', 'action', 'list'])
        topics = _cli(['ros2', 'topic', 'list'])
        services = _cli(['ros2', 'service', 'list'])
        if ('/navigate_to_pose' in actions and '/amcl_pose' in topics
                and '/set_entity_state' in services):
            print(f'  Nav2 就绪，用时 {time.time() - t0:.0f}s')
            return True
        time.sleep(2)
    print('  ! 等待 Nav2 就绪超时')
    return False


def stop_nav(proc, log):
    if proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=25)
    except subprocess.TimeoutExpired:
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        proc.wait(timeout=10)
    log.close()


def run_tasks(combo_id, repeats, seed_base, output, settle, baseline):
    for task in TASKS:
        cmd = [
            sys.executable, os.path.join(HERE, 'run_experiment.py'),
            '--task', task, '--repeats', str(repeats),
            '--seed-base', str(seed_base), '--output', output,
            '--settle', str(settle), '--append',
        ]
        if baseline:
            cmd.append('--baseline')
        else:
            cmd += ['--combo', str(combo_id)]
        print(f'  task={task}: {" ".join(cmd[-6:])}')
        subprocess.run(cmd, check=False)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--all', action='store_true', help='跑全部 9 组')
    ap.add_argument('--combo', type=int, default=None)
    ap.add_argument('--pilot', action='store_true', help='基线 3 任务 × N 次')
    ap.add_argument('--repeats', type=int, default=5)
    ap.add_argument('--seed-base', type=int, default=1000)
    ap.add_argument('--settle', type=float, default=2.0)
    ap.add_argument('--output', default='')
    args = ap.parse_args()

    if not gazebo_port_free():
        print('! Gazebo master 端口 11345 被占用（可能有残留 gzserver），'
              '请先清理进程后重跑')
        sys.exit(2)

    if args.pilot:
        combos = [-1]
        output = args.output or 'results/pilot.csv'
    else:
        combos = list(range(len(L9))) if args.all else (
            [args.combo] if args.combo is not None else [0])
        output = args.output or 'results/l9.csv'

    os.makedirs(os.path.dirname(output) or '.', exist_ok=True)

    for cidx in combos:
        if cidx < 0:
            print('\n===== baseline（nav2_params.yaml 当前参数） =====')
            params_file = ''
            log_path = NAV_LOG.format('baseline')
        else:
            combo = combo_from_row(L9[cidx])
            print(f'\n===== 组合 {cidx}: {combo} =====')
            params_file = TMP_PARAMS.format(cidx)
            write_params(combo, params_file)
            log_path = NAV_LOG.format(cidx)

        proc, log = launch_nav(params_file, log_path)
        ok = wait_ready(proc)
        if ok:
            run_tasks(cidx, args.repeats, args.seed_base + max(cidx, 0) * 1000,
                      output, args.settle, baseline=(cidx < 0))
        stop_nav(proc, log)
        if not ok:
            sys.exit(1)
        if not wait_port_free():
            print('! 等待 Gazebo 端口释放超时')
            sys.exit(1)
        time.sleep(2)

    print(f'\n完成，结果写入 {output}')


if __name__ == '__main__':
    main()
