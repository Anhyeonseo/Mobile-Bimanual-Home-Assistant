#!/usr/bin/env python3
"""One-command presentation run: cabinet drive -> white eraser pick (demo mode).

Laptop side. Stops the old station, SWD-resets the STM32 (sudo password asked
once), starts the demo station on the Jetson, waits until ready, counts down
for hands-off, submits the job and prints progress until it finishes.
"""
import argparse
import json
import re
import subprocess
import sys
import time
import urllib.request

HOST = 'hyper@192.168.35.2'
RELEASE = '/home/hyper/robot/releases/trial-demo-00208043b6a12f73'
PORT = 18780
RESET = ("sudo sh /home/hyper/robot/releases/s1-inventory-reader-r2/reset.sh; "
         "sudo rm -f /run/user/1000/so101-backend.lock")
BASE = f'http://127.0.0.1:{PORT}'


def ssh(command, *, tty=False):
    if tty:  # interactive: sudo password prompt
        return subprocess.run(['ssh', '-t', HOST, command], check=True)
    return subprocess.run(['ssh', '-o', 'BatchMode=yes', HOST, command],
                          check=True, text=True, capture_output=True).stdout


def say(text):
    print(f'[{time.strftime("%H:%M:%S")}] {text}', flush=True)


def stop_station():
    pids = ssh('pgrep -f "[t]ools/run/pick_service.py" || true').split()
    if not pids:
        return
    say('기존 시험기 서버 종료 중 (정상 종료 절차)')
    ssh('pkill -INT -f "[t]ools/run/pick_service.py" || true')
    for _ in range(60):
        time.sleep(.5)
        if not ssh('pgrep -f "[t]ools/run/pick_service.py" || true').split():
            say('서버 종료 완료')
            return
    raise SystemExit('서버가 30초 안에 종료되지 않았습니다. 서버 터미널에서 Ctrl+C 후 다시 실행해 주세요.')


def start_station():
    say('시연 서버 시작 (시연 모드 · GPU 탐지)')
    ssh(f'cd {RELEASE} && mkdir -p output && (HOME_ROBOT_DEMO=1 HOME_ROBOT_WHEEL_RAW={WHEEL_RAW} PICK_DEVICE=cuda PICK_GRASP_DEVICE=cpu '
        f'PICK_WEB_PORT={PORT} setsid nohup bash tools/run/pick_kit.sh web > output/demo-server.log 2>&1 < /dev/null &)')


def open_tunnel():
    for _ in range(20):
        tunnel = subprocess.Popen(['ssh', '-N', '-o', 'BatchMode=yes', '-o', 'ExitOnForwardFailure=yes',
                                   '-L', f'127.0.0.1:{PORT}:127.0.0.1:{PORT}', HOST],
                                  stderr=subprocess.DEVNULL)
        time.sleep(1.5)
        if tunnel.poll() is None:
            return tunnel
        time.sleep(1)  # an old tunnel may still be releasing the local port
    raise SystemExit(f'로컬 포트 {PORT}를 열지 못했습니다. 이전 서버 터미널을 닫고 다시 실행해 주세요.')


def get(path):
    with urllib.request.urlopen(BASE+path, timeout=5) as r:
        return r.read().decode()


def status():
    return json.loads(get('/api/status'))


def wait_ready(timeout=180):
    say('모델 준비 대기 중')
    end = time.monotonic()+timeout
    while time.monotonic() < end:
        try:
            s = status()
            if s.get('accepting') and s.get('phase') == 'READY':
                say('서버 준비 완료')
                return
            if s.get('phase') in ('BLOCKED', 'FAULT'):
                raise SystemExit('서버가 준비 전에 차단됐습니다: '+str(s.get('blocked_reason')))
        except (OSError, ValueError):
            pass
        time.sleep(1)
    raise SystemExit(f'{timeout}초 안에 서버가 준비되지 않았습니다. Jetson {RELEASE}/output/demo-server.log 확인')


def submit(target):
    token = re.search(r"const token='([^']+)'", get('/')).group(1)
    body = json.dumps(dict(text=target, operation='cabinet-pick', supported_empty_bottom=False,
                           supported_empty_top=True, supported_startup_release=True)).encode()
    request = urllib.request.Request(BASE+'/api/requests', data=body, method='POST', headers={
        'Content-Type': 'application/json', 'X-Pick-Token': token})
    with urllib.request.urlopen(request, timeout=5) as r:
        return json.loads(r.read())['id']


def follow(request_id):
    seen = set()
    while True:
        try:
            s = status()
        except (OSError, ValueError):
            time.sleep(1)
            continue
        for e in s.get('events', []):
            key = (e['at'], e['message'])
            if key not in seen and e['at'] >= start_utc:
                seen.add(key)
                say(e['message'])
        current = s.get('current') or {}
        if current.get('id') != request_id and s.get('phase') in ('READY', 'BLOCKED', 'FAULT'):
            result = s.get('last_result') or {}
            print()
            if result.get('status') in ('SUCCEEDED', 'UNVERIFIED'):
                say('완료: '+str(result.get('reason') or result.get('status')))
                return 0
            say('중단: '+str(result.get('reason') or s.get('blocked_reason')))
            return 1
        time.sleep(1)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--target', default='흰 지우개')
    p.add_argument('--no-reset', action='store_true', help='skip the SWD reset (server restart only)')
    p.add_argument('--wheel-raw', type=int, default=400, choices=(100, 200, 400),
                   help='must not exceed the flashed limit: CRC 1234194733 -> 400, 3026452955 -> 200, older -> 100')
    a = p.parse_args()
    WHEEL_RAW = a.wheel_raw
    stop_station()
    if not a.no_reset:
        say('STM32 리셋 · Jetson sudo 비밀번호를 입력해 주세요')
        ssh(RESET, tty=True)
    start_station()
    tunnel = open_tunnel()
    try:
        wait_ready()
        print('\n  받침 확인 · 그리퍼 비움 · 지우개는 상판 위 · 녹화 시작\n')
        for n in range(5, 0, -1):
            say(f'로봇에서 손을 떼 주세요 · {n}초 후 시작')
            time.sleep(1)
        start_utc = time.strftime('%Y-%m-%dT%H:%M:%S', time.gmtime())
        request_id = submit(a.target)
        say(f'작업 시작 ({a.target}) · 웹 화면: {BASE}')
        sys.exit(follow(request_id))
    except KeyboardInterrupt:
        say('스크립트만 종료합니다. 로봇 작업은 웹 화면의 «작업 중단» 또는 비상 정지로 멈춰 주세요.')
        sys.exit(130)
    finally:
        tunnel.terminate()
