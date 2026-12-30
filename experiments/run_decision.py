#!/usr/bin/env python3
"""阶段六决策层阶梯实验驱动。

一次启动仿真 + Nav2，按"决策档位"逐档启动监督节点并跑 3 个基准任务，
得到 D0（仅代理、全关）→ D1（减速）→ D2（+停等）→ D3（+绕行）→ D4（+脱困）
的阶梯曲线。每档的导航参数固定为阶段五推荐组合 #4，行人种子与 l9.csv
中组合 #4 完全一致（seed_base=5000），保证与"无决策基线"可逐次对比。

用法：
    source /opt/ros/humble/setup.bash && source install/setup.bash
    python3 experiments/run_decision.py --pilot          # 每档每任务 1 次（调参用）
    python3 experiments/run_decision.py                  # 每档 3 任务 × 5 次
"""

import argparse
import os
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

import run_l9  # 复用 launch / 就绪检测 / 端口清理

RECOMMENDED = os.path.join(ROOT, 'diff_chassis_nav', 'config', 'nav2_params_recommended.yaml')
SUPERVISOR = os.path.join(HERE, 'decision_supervisor.py')
TASKS = ['straight_channel', 'corner', 'narrow_passage']
COMBO = 4            # 阶段五推荐组合
SEED_BASE = 5000     # 与 run_l9 中组合 #4 的种子（5020-5024）一致

# 阶梯配置：逐档打开一类决策；第 6 列 = E1 预测式停等恢复，第 7 列 = 该臂附加参数
CONFIGS = [
    ('D0', False, False, False, False, False, {}),   # 仅代理链路，四类决策全关（对照）
    ('D1', True,  False, False, False, False, {}),   # +减速
    ('D2', True,  True,  False, False, False, {}),   # +停等（阈值版恢复）
    ('D3', True,  True,  True,  False, False, {}),   # +绕行
    ('D4', True,  True,  True,  True,  False, {}),   # +脱困
    # E1：D2 + 预测式恢复（无上限、一直生效）→ 负结果，见 results/decision_e1_*.csv
    ('E1', True,  True,  False, False, True,  {}),
    # E1′：同一预测判据 + 限幅 0.25 m + 每冲突片段只否决一次 + 放行后锁定 1.5 s
    ('E1B', True, True,  False, False, True,
     {'predict_cap': 0.25, 'predict_once': True, 't_resume_lock': 1.5}),
    # E4：D2 + 预测触发式侧向让行（TTC 触发靠边 + 到位驻留等到行人通过）
    ('E4', True,  True,  False, False, False, {'enable_yield': True}),
]


def _cli(args, timeout=20):
    try:
        r = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
        return r.stdout + r.stderr
    except subprocess.TimeoutExpired:
        return ''


def start_supervisor(cfg, log_path):
    name, slow, wait, bypass, escape, predict, extra = cfg
    cmd = [sys.executable, SUPERVISOR, '--ros-args',
           '-p', 'use_sim_time:=true',
           '-p', f'enable_slow:={str(slow).lower()}',
           '-p', f'enable_wait:={str(wait).lower()}',
           '-p', f'enable_bypass:={str(bypass).lower()}',
           '-p', f'enable_escape:={str(escape).lower()}',
           '-p', f'enable_predict:={str(predict).lower()}']
    for k, v in (extra or {}).items():
        cmd += ['-p', f'{k}:={v}']
    if os.environ.get('DECISION_DEBUG', '0') == '1':
        cmd += ['-p', 'debug_log:=true']
    log = open(log_path, 'w')
    print(f'  supervisor {name}: slow={slow} wait={wait} bypass={bypass} '
          f'escape={escape} predict={predict} {extra or ""}')
    return subprocess.Popen(cmd, start_new_session=True,
                            stdout=log, stderr=subprocess.STDOUT), log


def wait_supervisor(timeout=40):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if '/decision_supervisor' in _cli(['ros2', 'node', 'list']):
            return True
        time.sleep(1.0)
    return False


def stop_proc(proc, log):
    if proc.poll() is not None:
        if log:
            log.close()
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        proc.wait(timeout=10)
    if log:
        log.close()


def restore_smoother():
    """把速度闸门恢复成巡航限速，避免上一档的停等限速残留到下一档。"""
    _cli(['ros2', 'param', 'set', '/velocity_smoother', 'max_velocity', '[0.3, 0.0, 1.5]'])
    _cli(['ros2', 'param', 'set', '/velocity_smoother', 'min_velocity', '[-0.3, 0.0, -1.5]'])


def run_tasks(tag, repeats, output, settle, timeout, tasks):
    for task in tasks:
        cmd = [
            sys.executable, os.path.join(HERE, 'run_experiment.py'),
            '--task', task, '--repeats', str(repeats),
            '--combo', str(COMBO), '--seed-base', str(SEED_BASE),
            '--output', output, '--settle', str(settle), '--append',
            '--decision', '--dec-config', tag, '--timeout', str(timeout),
        ]
        print(f'  task={task}: {" ".join(cmd[-8:])}')
        subprocess.run(cmd, check=False)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pilot', action='store_true', help='每档每任务只跑 1 次')
    ap.add_argument('--repeats', type=int, default=5)
    ap.add_argument('--settle', type=float, default=2.0)
    ap.add_argument('--timeout', type=float, default=180.0)
    ap.add_argument('--output', default='results/decision.csv')
    ap.add_argument('--tasks', default=','.join(TASKS))
    ap.add_argument('--configs', default='', help='只跑指定档位，如 D1,D2')
    ap.add_argument('--scenario', default='',
                    help='行人场景名（cross / headon），空 = restaurant_sim 默认 scenarios.yaml')
    args = ap.parse_args()

    tasks = [t.strip() for t in args.tasks.split(',') if t.strip()]
    configs = CONFIGS
    if args.configs:
        keep = {c.strip() for c in args.configs.split(',')}
        configs = [c for c in CONFIGS if c[0] in keep]
    repeats = 1 if args.pilot else args.repeats
    suffix = ''
    if args.scenario:
        suffix += '_' + args.scenario
    if args.pilot:
        suffix += '_pilot'
    args.output = args.output.replace('.csv', suffix + '.csv')

    if not run_l9.gazebo_port_free():
        print('! Gazebo master 端口 11345 被占用，请先清理残留 gzserver')
        sys.exit(2)

    os.makedirs(os.path.dirname(args.output) or '.', exist_ok=True)

    extra = []
    if args.scenario:
        path = os.path.join(ROOT, 'restaurant_sim', 'config', f'scenarios_{args.scenario}.yaml')
        if not os.path.exists(path):
            print(f'! 找不到场景文件 {path}')
            sys.exit(2)
        extra.append('scenario_file:=' + path)
        print(f'行人场景：{path}')

    proc, log = run_l9.launch_nav(RECOMMENDED, '/tmp/decision_nav.log', extra=extra)
    if not run_l9.wait_ready(proc):
        run_l9.stop_nav(proc, log)
        sys.exit(1)

    ok = True
    try:
        for cfg in configs:
            tag = cfg[0]
            print(f'\n===== 决策档位 {tag} =====')
            sup, sup_log = start_supervisor(cfg, f'/tmp/decision_sup_{tag}.log')
            if not wait_supervisor():
                print('  ! 决策层未就绪')
                stop_proc(sup, sup_log)
                ok = False
                break
            restore_smoother()
            run_tasks(tag, repeats, args.output, args.settle, args.timeout, tasks)
            stop_proc(sup, sup_log)
            restore_smoother()
            time.sleep(1.0)
    finally:
        run_l9.stop_nav(proc, log)

    print(f'\n完成，结果写入 {args.output}')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
