#!/usr/bin/env python3
"""협동 범퍼 운반 단독 GPU 검증 (관제 · Nav2 없이 Isaac CoopTaskRunner 에 직접 명령).

GUI 와 같은 서브스텝 구조(렌더 30Hz · 물리 240Hz → 렌더 1회당 물리 8회)를 재현하려고
--no-render 없이 헤드리스 렌더 모드로 run_sim.py 를 띄운다.

  python3 tools/integration/coop_direct_check.py --out <dir> [--label A]
  제어 조건은 환경변수로 준다: COOP_POSE_SOURCE, COOP_IK_HZ, COOP_PROFILE, COOP_MERGE, COOP_DROP_GUARD_DZ

출력(<out>): result.json · coop_trace.csv · telemetry.json · isaac.log · coop_result.log
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
LOOPBACK_XML = REPO / 'tools' / 'integration' / 'fastdds_loopback_only.xml'


def ros_env() -> dict:
    env = os.environ.copy()
    env.pop('DISPLAY', None)
    env.pop('WAYLAND_DISPLAY', None)
    env['ROS_DOMAIN_ID'] = env.get('COOP_CHECK_DOMAIN', '142')
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
    env['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(LOOPBACK_XML)
    env['COBOT3_SEG13_ASSET'] = env.get('COBOT3_SEG13_ASSET', os.path.expanduser('~/Downloads/asset'))
    return env


def isaac_env(base: dict, isaac_dir: str) -> dict:
    env = base.copy()
    for k in ('PYTHONPATH', 'AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'ROS_PACKAGE_PATH'):
        env.pop(k, None)
    ld = ':'.join(p for p in env.get('LD_LIBRARY_PATH', '').split(':') if p and '/opt/ros' not in p)
    bridge = f'{isaac_dir}/exts/isaacsim.ros2.bridge/jazzy/lib'
    env['LD_LIBRARY_PATH'] = f'{ld}:{bridge}' if ld else bridge
    env['ROS_DISTRO'] = 'jazzy'
    return env


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--label', default='')
    ap.add_argument('--isaac', default=os.environ.get(
        'ISAAC_DIR', os.path.expanduser('~/Documents/Codex/2026-12-12/new-chat-2/isaacsim')))
    ap.add_argument('--receiving', default='lift_1_tray')
    ap.add_argument('--timeout', type=float, default=2400.0, help='명령 후 결과 대기 wall 초')
    ap.add_argument('--boot-timeout', type=float, default=240.0)
    ap.add_argument('--gui', action='store_true', help='시연과 같이 Isaac GUI 창(뷰포트 렌더)을 띄워 실행')
    args = ap.parse_args()

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    telem = out / 'telemetry.json'
    telem.unlink(missing_ok=True)
    renv = ros_env()
    ienv = isaac_env(renv, args.isaac)
    ienv['COOP_TRACE_CSV'] = str(out / 'coop_trace.csv')
    ienv['COOP_DIAG_JSON'] = str(out / 'coop_diag.json')
    if args.gui:
        for k in ('DISPLAY', 'WAYLAND_DISPLAY', 'XAUTHORITY'):
            if os.environ.get(k):
                ienv[k] = os.environ[k]

    result = {
        'label': args.label,
        'conditions': {k: os.environ.get(k) for k in (
            'COOP_POSE_SOURCE', 'COOP_IK_HZ', 'COOP_PROFILE', 'COOP_MERGE', 'COOP_DROP_GUARD_DZ', 'COOP_RAMP_S',
            'COOP_STOP_AFTER_LIFT', 'COOP_FINGER_MAX_F', 'COOP_PRELOAD_RAD', 'COOP_TRACK_GOV_MM')},
        'render_mode': ('gui_viewport_render' if args.gui else 'headless_render')
                       + ' (physics 240Hz, rendering_hz from sim_config)',
        'gif_dir': os.environ.get('COOP_GIF_DIR'), 'snap_dir': os.environ.get('COOP_SNAP_DIR'),
        'status': 'NOT_FINISHED',
    }
    cmd = [f'{args.isaac}/python.sh', 'isaacpjt/repair_shop/run_sim.py'] + ([] if args.gui else ['--headless']) + [
           '--play-on-start', '--robots', 'robot1,robot2', '--sim-telemetry-file', str(telem)]
    result['isaac_cmd'] = cmd
    log_f = open(out / 'isaac.log', 'w', encoding='utf-8')
    proc = subprocess.Popen(cmd, cwd=str(REPO), env=ienv, stdout=log_f, stderr=subprocess.STDOUT,
                            start_new_session=True)
    t_launch = time.monotonic()
    code = 1
    try:
        while not telem.exists():
            if proc.poll() is not None:
                raise RuntimeError(f'Isaac 조기 종료 code={proc.returncode}')
            if time.monotonic() - t_launch > args.boot_timeout:
                raise RuntimeError('Isaac 부팅 텔레메트리 시간 초과')
            time.sleep(1.0)
        time.sleep(4.0)
        snap0 = json.loads(telem.read_text(encoding='utf-8'))
        result['boot_wall_s'] = round(time.monotonic() - t_launch, 1)
        result['bumper_initial_xyz'] = snap0['items'].get('coop_bumper')

        import rclpy
        from std_msgs.msg import String
        os.environ.update({k: renv[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE',
                                                'RMW_IMPLEMENTATION', 'FASTRTPS_DEFAULT_PROFILES_FILE')})
        rclpy.init()
        node = rclpy.create_node('coop_direct_check')
        pub = node.create_publisher(String, '/coop_cmd', 10)
        events = []
        rlog = open(out / 'coop_result.log', 'w', encoding='utf-8')

        def on_res(msg):
            ev = {'wall_s': round(time.monotonic() - t_launch, 2), 'data': msg.data}
            events.append(ev)
            rlog.write(json.dumps(ev, ensure_ascii=False) + '\n')
            rlog.flush()
            print('[coop_result]', ev, flush=True)

        node.create_subscription(String, '/coop_result', on_res, 50)
        t_wait = time.monotonic()
        while pub.get_subscription_count() == 0:
            rclpy.spin_once(node, timeout_sec=0.2)
            if time.monotonic() - t_wait > 60.0:
                raise RuntimeError('/coop_cmd 구독자(Isaac) 미발견')
        time.sleep(1.0)
        cmd_txt = f'c1 start t1 robot1 robot2 bumper_pickup {args.receiving} charge_A charge_B'
        pub.publish(String(data=cmd_txt))
        t_cmd = time.monotonic()
        result['coop_cmd'] = cmd_txt
        final = None
        max_z = (result['bumper_initial_xyz'] or [0, 0, 0])[2]
        while time.monotonic() - t_cmd < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.5)
            if proc.poll() is not None:
                raise RuntimeError(f'Isaac 실행 중 종료 code={proc.returncode}')
            try:
                sn = json.loads(telem.read_text(encoding='utf-8'))
                bz = sn['items']['coop_bumper'][2]
                max_z = max(max_z, bz)
            except (OSError, ValueError, KeyError, TypeError):
                pass
            done = [e for e in events if e['data'].split()[1:2] in (['ok'], ['fail'], ['nav2_return'])]
            if done:
                final = done[-1]
                break
        result['events'] = events
        result['wall_after_cmd_s'] = round(time.monotonic() - t_cmd, 1)
        time.sleep(2.0)
        snap1 = json.loads(telem.read_text(encoding='utf-8'))
        result['sim_time_end_s'] = snap1.get('sim_time')
        result['bumper_final_xyz'] = snap1['items'].get('coop_bumper')
        result['bumper_peak_z_m'] = round(max_z, 4)
        diag_p = out / 'coop_diag.json'
        if diag_p.exists():
            result['diag'] = json.loads(diag_p.read_text(encoding='utf-8'))
        if final is None:
            result['status'] = 'TIMEOUT'
        elif os.environ.get('COOP_STOP_AFTER_LIFT') == '1' and '진단 모드' in final['data']:
            result['status'] = 'DIAG_DONE'
            result['final'] = final['data']
        else:
            result['status'] = 'PASS' if final['data'].split()[1] == 'ok' else 'FAIL'
            result['final'] = final['data']
        code = 0 if result['status'] in ('PASS', 'DIAG_DONE') else 1
        rlog.close()
        node.destroy_node()
        rclpy.shutdown()
    except Exception as exc:  # noqa: BLE001
        result['status'] = 'ERROR'
        result['error'] = str(exc)
        code = 2
    finally:
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=30)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except Exception:  # noqa: BLE001
                pass
        log_f.close()
        (out / 'result.json').write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding='utf-8')
        print(json.dumps({k: result.get(k) for k in ('label', 'status', 'final', 'error', 'wall_after_cmd_s',
                                                     'bumper_peak_z_m', 'bumper_final_xyz')}, ensure_ascii=False))
    return code


if __name__ == '__main__':
    sys.exit(main())
