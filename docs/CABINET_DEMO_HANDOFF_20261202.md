# 수납장 주행→흰 지우개 집기 시연 인계 (2026-12-02)

**12월 2일 14:47 실물에서 출발→주행→수납장 앞 정차→지우개 탐지→집기→들기를 사람 개입 없이 한 번에 수행했고, 지우개가 들린 것을 현장에서 확인했다. 발표 영상은 이 실행으로 확보했다.** 이후 주행 속도·끊김·계획 시간을 줄이는 작업을 이어 했고, 그중 일부는 아직 실물 주행으로 확인하지 못했다. 이 문서는 지금 로봇 상태, 실행 방법, 바뀐 코드, 검증된 것과 아닌 것을 정리한다.

## 1. 지금 상태 한눈에

| 항목 | 상태 |
|---|---|
| STM32 펌웨어 | `0x24930`, 프로필 CRC **`1234194733`** (바퀴 상한 raw 400). 15:50 설치·검증 완료. **raw 400으로 주행한 적은 아직 없다.** |
| 젯슨 시연 배포본 | `/home/hyper/robot/releases/trial-demo-00208043b6a12f73` (브랜치 최신 코드 반영) |
| 기존 배포본 | `trial-align-b9008562f6124d1c`(12/1), `trial-align-d2a1fa39ec2b5e00`(12/2 오전) 그대로 보존 |
| 시험기 서버 | 꺼져 있음 |
| 브랜치 | `cabinet-slam-nav2-pick` |

## 2. 실행 방법 (명령 하나)

노트북에서 저장소 폴더 기준으로 실행한다. 서버 종료 → STM32 SWD 리셋(젯슨 sudo 비밀번호 입력) → 시연 서버 시작 → 준비 대기 → 5초 카운트다운 → "흰 지우개" 작업 요청까지 자동으로 한다. 진행 상황은 터미널과 [127.0.0.1:18780](http://127.0.0.1:18780)에서 본다.

```bash
python3 tools/run/demo_run.py
```

| 옵션 | 용도 |
|---|---|
| `--wheel-raw 400` (기본) / `200` / `100` | 바퀴 속도 상한. **설치된 펌웨어 상한을 넘으면 안 된다** (CRC `1234194733`→400, `3026452955`→200, 그 외→100) |
| `--no-reset` | 제어기를 건드리기 전에 실패했을 때(예: 출발 위치 추정 실패) 리셋 없이 재시작 |
| `--target` | 대상 물체 이름 (기본 `흰 지우개`) |

시작 전 현장 확인:
- 로봇을 **수납장 정면에 반듯하게, 앞끝 20~25 cm**에 둔다. 비스듬하거나 멀면 정차 간격이 크게 잡히고(19 cm 사례), 팔이 닿지 않아 재배치 계산으로 시간이 오래 걸린다.
- 양팔·리프트 받침, 그리퍼 비움, 리프트 최상단, **왼팔 손목 굽힘 raw 900–3180 안** (범위 밖이면 시작 전에 거절되며 펌웨어에도 같은 범위가 있어 소프트웨어로 풀 수 없다).
- 사람은 로봇에서 1 m 이상 떨어진다. 라이다가 다리를 잡는다.
- 지우개는 상판 앞쪽, 로봇 정면.

수동으로 할 때의 순서(스크립트가 하는 일과 같다): **서버 종료 → 리셋 → 서버 시작**. 리셋 뒤에 서버를 끄면 서버 종료 절차가 STOP을 다시 걸어 다음 요청이 `stop_latched=true`로 거절된다.

```bash
ssh -t -L 127.0.0.1:18780:127.0.0.1:18780 hyper@192.168.35.2 'cd /home/hyper/robot/releases/trial-demo-00208043b6a12f73 && HOME_ROBOT_DEMO=1 HOME_ROBOT_WHEEL_RAW=400 PICK_DEVICE=cuda PICK_GRASP_DEVICE=cpu PICK_WEB_PORT=18780 bash tools/run/pick_kit.sh web'
```

## 3. 성공 실행 기록 (14:47, 펌웨어 raw 100)

| 단계 | 시간 |
|---|---|
| 출발 위치 확인·제어기 준비 | 약 1분 25초 |
| 주행 → 9.2 cm 정차 | 1분 50초 |
| 촬영·탐지 (GPU) | 4초 |
| 파지 후보 (GraspNet, CPU) | 14초 |
| 경로 계획 | 1분 35초 |
| 열기→접근→닫기→접촉 확인→들기 | 45초 |

기록: 젯슨 `trial-demo-…/output/pick-station/20261202-144652-272770/3214612ede7b49cbb3748a5906cd4ce4/`.

## 4. 시연 모드 (`HOME_ROBOT_DEMO=1`)

설정 상수는 [demo_mode.py](../ros2_ws/src/home_robot_tasks/home_robot_tasks/demo_mode.py)에 모여 있다. 환경변수를 켜지 않으면 모든 동작이 기존과 같다.

| 기존에 막힌 곳 | 시연 모드 동작 |
|---|---|
| 라이다 신선도 0.35 s (5 Hz 라이다에 0.4 s 간격이 섞여 약 300회 정지) | 0.6 s |
| 센서·장애물 대기 2 s 후 운영자 재개 필요 | 15 s 후 종료. 대기 중 정차 허용 범위 안이면 2 s 뒤 정차로 인정 |
| 반복 근접 반사 → 즉시 중단 | 바퀴 정지 후 재확인, 반사가 사라지거나 새 경로가 확인되면 재개 |
| 정차 후 8 s 안 라이다 재확인 (앞면 각도 0.101 rad > 0.1 rad로 실패한 사례) | 정차 1 s 뒤 목표 간격 ±5 cm면 인정 |
| 촬영 직전·정렬 단계의 간격 재검사 ±2 cm | ±5 cm |
| 경로가 있어도 재배치 검토(후보당 약 2분) | 첫 완성 경로가 있으면 바로 집기. 경로가 없을 때만 상위 2곳 검토 |
| 들기 후 운반 전환 재계획 요구 → 실패 | 들어 올린 자세 유지로 완료 |
| 바퀴 명령: 검사한 속도와 Nav2 최신 속도가 정확히 같아야 함 (명령의 40%가 0) | 다음 속도를 검사하는 동안 직전에 검사한 속도를 유지. Nav2 순번 차이 3 이내 허용 |
| 계획 장면 박스 7,694개 (대부분 1 m 이상 떨어진 벽·배경) | 지우개에서 수평 60 cm 밖 장애물 박스 제외. 지지면은 유지 |
| 출발 위치 전역 검색이 수납장 앞 자세를 후보로 내지 못함 → 2 m 떨어진 비슷한 곳과 헷갈려 실패 | 출발 구역을 2단계로 촘촘히 추가 검색 (약 +11 s). 같은 자리 후보는 하나로 묶고 먼 곳과는 기존 규칙으로 비교 |
| 바퀴 상한 raw 100 | `HOME_ROBOT_WHEEL_RAW`(최대 400). raw 200 초과는 raw 200 실측 직선 모델을 외삽 |

유지한 것: 비상 정지, 펌웨어 바퀴 상한·통신 감시·STOP, 경로 앞 실제 장애물 정지, 팔 MoveIt 충돌 검사와 실행 프로그램 검증, 실행 직전 리프트·관절 확인, 닫기 접촉 확인, 관절 등록 범위.

기타: 탐지는 GPU(`PICK_DEVICE=cuda`), GraspNet은 CPU(`PICK_GRASP_DEVICE=cpu`, 젯슨에 `pointnet2` CUDA 확장이 빌드되어 있지 않음). 탐지 29 s → 약 3 s, 결과는 CPU와 동일.

## 5. 펌웨어 바퀴 속도

바퀴 상한은 STM32 보드 프로필(`max_velocity_raw`)에 컴파일되어 있고, 펌웨어는 상한을 넘는 바퀴 명령을 거절한다([mobile_supervisor.c](../firmware/stm32_actuator/src/mobile_supervisor.c)). 호스트는 (펌웨어 버전, 프로필 CRC) 쌍을 허용 목록으로 검사한다.

| 이미지 | 바퀴/리프트 상한 | 프로필 CRC | hex SHA-256 앞 12자 | 비고 |
|---|---|---|---|---|
| base (`firmware-profiles/base-e13e22ff`) | 100/100 | 3399362976 | d614c03a468f | 11/27 `wheel-thermal` 설치본 |
| `wheel-raw200` | 200/100 | 3026452955 | 5c9275d0d71c | 15:18 설치, 실물 주행 확인 |
| `wheel-raw400` | 400/100 | 1234194733 | db552d129aaf | 15:50 설치, **주행 미확인** |

- 세 이미지는 바퀴 상한 바이트만 다르다. 프로필 원본은 [config/home_assistant/firmware-profiles](../config/home_assistant/firmware-profiles)에 있다.
- 재현 빌드: `tools/setup/firmware/build_unified_image.sh <프로필 폴더> <새 빌드 폴더>` (hex SHA-256과 CRC 출력). CRC만 볼 때는 `tools/setup/firmware/profile_crc.py <elf>`.
- 호스트 허용 목록: [unified_commissioning.py](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/unified_commissioning.py)의 `PICK_BOARD_ALTERNATES`, [pick_calibration.py](../ros2_ws/src/home_robot_tasks/home_robot_tasks/pick_calibration.py)의 `RISE_BOARDS`, [platform_preparation.py](../ros2_ws/src/home_robot_tasks/home_robot_tasks/platform_preparation.py). 세 CRC 모두 같은 리프트 환산(87287 µm/rev)을 쓴다.
- 정책 파일 `s4_unified.policy.json`의 `maximum_wheel_speed_raw`는 100 그대로다. 시연 모드에서만 `HOME_ROBOT_WHEEL_RAW`로 올린다.

설치·되돌리기 패키지는 젯슨 `/home/hyper/robot/releases/`에 있고 팀 기존 방식과 같다. 설치 전 현재 이미지를 `expected-before.hex`로 확인하고, 다르면 지우기 전에 멈춘다. 전체 플래시 백업, 쓰기 후 검증, 부트 기록 보존 확인을 한다. 백업은 `/home/hyper/robot/shared/diagnostics/<패키지>/install/`.

| 패키지 | 전 → 후 |
|---|---|
| `wheel-raw200-5c9275d0d71c` | base → 200 (사용 완료) |
| `wheel-raw400-db552d129aaf` | 200 → 400 (사용 완료) |
| `wheel-raw200-rollback-5c9275d0d71c` | 400 → 200 |
| `wheel-raw100-rollback-d614c03a468f` | 200 → base |

설치 절차: 받침 → 서버 종료 → **모터 전원 차단** → 아래 명령 → sudo 비밀번호 → 모터 전원 복구. 같은 패키지는 로그 폴더가 이미 있으면 아무것도 하지 않고 종료한다.

```bash
ssh -t hyper@192.168.35.2 'sudo -v && /home/hyper/robot/releases/<패키지>/install.sh --motor-power-off-confirmed'
```

## 6. 검증 상태

| 변경 | 로컬 테스트 | 실물 |
|---|---|---|
| 주차 전환, 간격 ±5 cm, 재배치 생략, 들기 후 완료, GPU 탐지 | 통과 | **14:47 전체 성공** |
| raw 200 펌웨어 | 재현 빌드 일치 | CRC 확인, 수납장 앞 도착까지 약 90 s |
| 도착 후 무한 대기 수정 (`demo_wait_arrival`) | 통과 | **미확인**. 직전 실행이 목표 7 mm 앞에서 라이다 재확인으로 3분 정지해 원인을 고친 것 |
| 바퀴 끊김 수정 (검사한 속도 유지) | 통과 | 부분 확인. raw 200 실행 초반에도 RUNNING 중 0 명령 32~50%. 원인은 아직 모른다 → `demo_command_reasons` 기록 확인 필요 |
| 장면 박스 60 cm 자르기 | 통과 | 미확인 (계획 시간 단축 기대) |
| 출발 구역 2단계 위치 추정 | 통과, 젯슨에서 실제 스캔으로 (0.89, −0.715, 1.135) 확정 | 실행 경로로는 미확인 |
| raw 400 펌웨어·호스트 | 재현 빌드 일치, 설치 검증 | **주행 미확인** |

로컬 전체 테스트: 5,287 통과 / 6 건너뜀.

## 7. 다음에 할 일

1. **raw 400 첫 주행.** 비상 정지를 들고 출발·정지 때 흔들림, 바퀴 온도(11/27 온도 보호), 실제 속도가 Nav2 기대치와 맞는지 본다. 문제가 있으면 `wheel-raw200-rollback-5c9275d0d71c`로 되돌리고 `--wheel-raw 200`.
2. **바퀴 끊김 원인.** 주행 기록 `navigation/cabinet-front/*.jsonl`의 `demo_command_reasons`에서 RUNNING 중 0 명령 사유(`no_proposal_twist_changed`, `nav_command_old`, `proposal_expired`, `sequence_gap` 등)를 집계해 가장 큰 원인부터 줄인다.
3. **계획 시간.** 장면 자르기 효과를 `checked/` 파일 시각으로 확인한다. 남은 큰 항목은 GraspNet CPU 14 s(젯슨에 `pointnet2` CUDA 확장 빌드)와 MoveIt 검증 약 28 s.
4. **지우개 끝단 파지.** 계획은 길이 중심을 노렸는데(오차 0.1 mm) 실제로 끝단을 잡은 사례가 있다. 카메라·팔 보정 오차 쪽 문제로 보인다.
5. **들기 후 운반 전환 재계획.** 11/26부터 같은 지점에서 재계획을 요구한다. 시연 모드는 들기에서 끝내 우회했을 뿐이다.
6. **문서 규칙 정리.** 발표용으로 실내 지도를 `data/cabinet-map/`에 올렸다(공개 저장소). 기존 "지도는 Git에 올리지 않는다" 규칙과 맞춰야 한다.

## 8. 현장에서 자주 막힌 것

| 메시지·증상 | 원인 | 조치 |
|---|---|---|
| `컨트롤러 준비 거절 · STOP 잠금 해제 필요` | 리셋 후 서버를 껐거나 리셋 없이 재시작 | 서버 종료 → 리셋 → 서버 시작 (`demo_run.py`가 이 순서) |
| `commissioning rejected … reason=7` | 시작 시 토크 해제 전 16개 서보 정지 검사(0.4 s 이상, 2 카운트 이내) 실패 | 받침 확인, 손 떼고 5초 뒤 시작. 다시 리셋부터 |
| `왼팔 손목 굽힘 관절이 등록 범위 밖` | 접힌 자세가 범위 끝(3180)을 넘음 | 손목을 약 10° 편다 |
| 리셋 후에도 토크가 남음 | 이 장비에서 알려진 현상 | 요청 시작 때 받침 확인으로 해제됨. 물건을 든 상태면 모터 전원을 잠깐 끈다 |
| `라이다 출발 위치를 확정하지 못했습니다` | 비슷한 곳과 혼동, 주변 사람 | 1 m 이상 떨어지기, 시연 모드 출발 구역 검색 사용, `--no-reset`으로 재시도 |
| 계획이 수 분 걸림 | 정차가 멀어(17 cm) 팔이 닿지 않아 재배치 후보마다 약 2분 | 출발을 정면 20~25 cm로 |

관련 문서: [현재 진행 상황](CURRENT_STATUS.md), [픽스테이션 실행 방법](pick_station_tutorial.md), [11/18 인계](PICK_STATION_HANDOFF_20261118.md), [수납장 지도](../data/cabinet-map/README.md).
