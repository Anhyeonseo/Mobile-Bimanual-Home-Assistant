# Mobile Bimanual Home Assistant

**STM32G474RE · Jetson Orin Nano 전신 제어 개발 브랜치**

[수납장 접근부터 이송과 복귀까지](docs/CABINET_TRANSFER.md) · [전신 동작 영상](data/g474-orin-sim/cabinet-transfer/transfer.mp4) · [시험별 기록](data/g474-orin-sim/cabinet-transfer/results.json). 정면 접근과 주차, 하중 감시, D415 위치 재확인, 정지 중 지도 갱신을 한 시뮬레이션에 연결했다. 실물 구동은 비활성 상태다.

[기존 STEP 6 · 전신 통합 동작과 정책 호환성](docs/STEP6_VALIDATION.md) · [수납부터 이송·복귀까지](data/g474-orin-sim/step6/transfer.mp4) · [양팔 공동 운반](data/g474-orin-sim/step6/tray/transfer.mp4) · [정책 응답과 위치 오차](data/g474-orin-sim/step6/summary.png) · [시험 기록](data/g474-orin-sim/step6/results.json). 합성 정책 시험 16건을 통과했다. 이동 이송 12건, 양팔 이송 3건을 완료했다. 별도 고장 5건은 예상한 단계에서 중단했다. 실물 구동은 비활성 상태다.

[기존 지우개 작업을 새 손으로 집어 50 mm 옮기기](docs/ERASER_PICK.md) · [눕힌 지우개와 세운 지우개 비교 영상](data/g474-orin-sim/eraser/transfer.mp4) · [기본 검증](data/g474-orin-sim/eraser/results.json) · [무작위 위치 검증](data/g474-orin-sim/eraser/randomized.json). 시뮬레이션에서 이송 64건을 완료했다. 최종 수평 오차는 중앙값 1.15 mm, 최대 3.67 mm였다. 별도 고장 4건은 완료 처리하지 않고 정지를 확인했다.

[D415로 손끝 수평 정렬 후 상판 접촉](docs/SURFACE_VISION.md) · [보정 전후 그림](data/g474-orin-sim/tape/surface_vision.png) · [시험별 결과](data/g474-orin-sim/tape/surface_vision.json). 시뮬레이션에서 접촉 35건을 완료했고, 관측이 불충분한 5건은 하강 전에 중단했다.

[STS3215 피드백을 이용한 상판 접촉](docs/SURFACE_CONTACT.md) · [하강 거리와 접촉력](data/g474-orin-sim/tape/surface.png) · [시험별 결과](data/g474-orin-sim/tape/surface_contact.json). 정렬된 왼팔에서 상판 높이를 ±8 mm 바꾸고 접촉, 유지, 후퇴, 정지 확인을 검증했다.

[기존 실물 작업 21건의 경로·손목·충돌 검증](docs/TAPE_REPLAY.md) · [6개 대표 장면](data/g474-orin-sim/tape/comparison.mp4) · [지우개 파지 40번의 동역학 비교](data/g474-orin-sim/tape/grasp-40.mp4). 접촉 미달과 낮은 마찰에서의 파지 실패를 별도로 기록했다.

[작업대 이송 안정성 검증](docs/STATION_ROBUSTNESS.md) · [시작 자세 3종과 고정 경로 대조 영상](data/g474-orin-sim/station/comparison.mp4) · [측정 기록](data/g474-orin-sim/station/results.json). 정렬된 작업대에서 깊이 영상 세 장과 엔코더를 사용한다. `python3 -B tools/run/verify_robustness.py --workers 8`로 확인할 수 있다.

[STEP 4 · 하중 정지, 파지·이송, 장시간 운전과 복합 고장](docs/STEP4_VALIDATION.md) · [시험별 측정값과 경고](data/g474-orin-sim/step4.json). `python3 -B tools/run/verify_parity.py --step4 --workers 8`로 재현한다. 모터 정지 확인과 물체 유지 여부를 따로 기록한다.

[40g 블록 이송 시뮬레이션](data/g474-orin-sim/raised-pick.mp4) · [ParaFlex 오버슈트 비교](data/g474-orin-sim/rack-response/overshoot.png) · [통합 검증 기록](data/g474-orin-sim/parity-report.json)

[실물 제어와 새 시뮬레이터 비교](docs/CONTROL_PARITY.md)에서 리프트, 바퀴, 양팔 보호, 라이다와 정지 확인의 변경 사항을 확인한다. 예제 실행은 `parity`가 기본이다. `python3 -B tools/run/verify_parity.py`로 새 설정을 검증한다. 실물 구동은 잠겨 있다.

[센서·위치·모터 지연 시험](docs/SIMULATION_REALISM.md)은 `python3 -B tools/run/verify_realism.py`로 실행한다. 같은 시드와 정책 입력으로 기존 제어와 지연 대응 설정을 비교한다. 조립 전의 실측 자료와 가정값을 구분해 기록한다.

조립 전 개발은 [공통 시뮬레이션 환경](docs/SIMULATION_SYSTEM.md)에서 시작한다. `python3 -B tools/run/simulate_robot.py --backend mujoco`로 예제 정책을 실행하고 `python3 -B tools/run/verify_system.py`로 통합 검증한다. 처음 CAD 캐시를 준비할 때는 `--fetch`를 붙인다. 새 경로에서는 장치에 연결하지 않는다.

[STEP 3 · 파지 경보와 규칙 기반 복구](docs/RULE_RECOVERY.md)는 `python3 -B tools/run/verify_recovery.py`로 이전 단계부터 검증한다. 즉시 정지와 복구를 103개 조건에서 비교한다. 복구는 가상 작업대에서만 명시적으로 선택한다.

[STEP 2 · Jetson 정책 실행과 중단 검증](docs/POLICY_EXECUTOR.md)은 `python3 -B tools/run/verify_executor.py`로 STEP 1부터 실행한다. 경보로 잔여 동작을 취소할 수 있다. 파지 상실 방지와 하중 정지는 미해결 상태다.

[STEP 1 · 18모터 피드백과 정지 검증](docs/REGISTER_FEEDBACK.md)은 `python3 -B tools/run/verify_feedback.py`로 실행한다. 패킷 경로는 검증했고, 하중 상태의 정지 확인과 실제 UART 시간 측정은 남아 있다.
조립 전에는 `python3 -B tools/run/verify_upgrade.py`로 [SO-101 팔꿈치 롤과 TPU 95A ParaFlex 시험](docs/ELBOW_PARAFLEX.md)을 실행한다. 새 환경에서는 처음에 `--fetch`를 붙여 CAD와 손가락 모델을 준비한다.
[BOM별 팔 길이와 캘리브레이션 재사용](docs/ELBOW_CALIBRATION.md)은 `python3 -B tools/run/check_upgrade_calibration.py`로 확인한다.

[구형 고정 손끝 → ParaFlex 손끝 중점 변환본](config/robot/elbow_paraflex.fingertips.json) · [기존 양팔 13쌍과 왼팔 목표 재현 결과](data/g474-orin-sim/fingertip_replay.json). `python3 -B tools/run/convert_fingertips.py --verify`로 검증한다. 조립 전 무부하 모델 기준이다.
Bambu Lab TPU 95A HF 손가락과 [STS3215 파지 상태 추정기](docs/GRASP_OBSERVER.md)는 `python3 -B tools/run/verify_grasp.py`로 검증한다.
단순 강체 패드와 전신 정책 형식은 `python3 tools/run/verify_physics.py`로 [별도 검증](docs/WHOLE_BODY_PHYSICS.md)한다.
제어기만 확인하려면 `python3 tools/run/verify_runtime.py`로 [4단계 무장치 검증](docs/WHOLE_BODY_SIL.md)을 실행한다.
6자유도 양팔과 ParaFlex를 적용한 18모터 구성은 가상 장치 전용이다. 아래 실물 기록과 실행 도구는 기존 기구 기준이다.

[처음 실행하는 팀원을 위한 리모컨 집기 튜토리얼](docs/pick_station_tutorial.md) · 노트북 준비부터 Jetson 무장치 예행연습, 첫 실기 점검까지.

ALOHA Mini 1 기반으로 사용자의 요청에 따라 집 안에서 물건을 찾아 집고, 지정한 곳에 옮기는
홈 어시스턴트를 개발한다. **최종 목표는 온디바이스에서 전체 작업을 정확히 끝내고,
사용자의 대기 시간과 중간 개입을 줄이는 것**이다.

예: “책상 위 리모컨을 침대의 지정한 곳으로 옮겨줘.”

## 현재 방향

기존 기구에서는 11월 20일 고정 위치에서 흰 지우개를 집었고, 12월 1일 수납장 앞 8 cm까지 주행했다.
12월 2일에는 주행부터 흰 지우개를 들어 올릴 때까지 한 번에 성공했다. [실물 시험 기록과 보정 조건](docs/CURRENT_STATUS.md)에 당시 설정을 남겼다.
Pick Station은 촬영, 탐지·분할, GraspNet 후보 생성, MoveIt 계획과 실행을 연결한다. 최상단 실물 파지 성공은 사용자가 확인한다.
온디바이스에서 이동, 파지, 운반, 내려놓기 전 과정을 반복하는 실물 시험은 남아 있다.

개발은 **수납장 앞 고정 위치 자동 집기 → 좌우 이동 후 집기 → 지정 목적지까지 전체 작업**
순서로 진행한다. TF·캘리브레이션, 5DOF·고정 손가락 집기, 베이스 정차, 오른팔 통신을
전체 성공률·시간·개입 관점에서 개선한다. 실제 하드웨어의 측정 편차와 구동 반복성에 맞는
허용 오차를 사용하며 계산 정밀도를 실물 성능으로 표현하지 않는다.

| 읽을 문서 | 내용 |
|---|---|
| [개발 로드맵](docs/ROADMAP.md) | 합의한 목표, 해결할 문제, 현실적인 오차·평가 기준과 개발 순서 |
| [현재 상태](docs/CURRENT_STATUS.md) | 마지막 실물 결과, 미검증 범위, 로컬/GitHub·배포 상태 |
| [제품 설계](docs/MOBILE_MANIPULATION_DESIGN.md) | 사용자 흐름, 온디바이스 실행과 계층별 책임 |

## 문서 구조

README가 유일한 안내 입구다. 목표·현재 상태·설계는 위 세 문서에서 관리하고, 필요한 기술
참고는 아래에서 바로 연다. 과거 실험은 `docs/history/` 한 폴더에 모으며 하위 폴더를 더 나누지 않는다.

| 필요한 내용 | 바로가기 |
|---|---|
| 통신·상태·구성 | [시스템 구조](docs/ARCHITECTURE.md), [프로토콜](protocol/README.md), [하드웨어](hardware/README.md) |
| 센서·좌표·지도 | [카메라](docs/REALSENSE.md), [팔 Home](docs/ARM_HOME_CALIBRATION.md), [방 스캔](docs/ROOM_SCAN_CAPTURE.md), [생활 지도](docs/S4_LIVING_MAP_DESIGN.md) |
| 실행·진단·배포 | [도구](tools/README.md), [장치 조회](docs/DEVICE_INVENTORY_PROTOCOL.md), [텔레옵](docs/WHEEL_HOLD_TELEOP.md), [저장소 관리](docs/REPOSITORY_MANAGEMENT.md) |
| 기술 비교·의존성 | [인지·지도 참고](docs/PERCEPTION_MAPPING_DECISIONS.md), [설치 의존성](requirements/README.md) |
| 집기·주행 실험 이력 | [S3 집기](docs/history/S3_STATIONARY_LAB.md), [S4 주행](docs/history/S4_PREEXPERIMENT.md), [S4b 정렬·집기](docs/history/S4B_EXECUTION_PLAN.md) |
| 이전 판단·실행 근거 | [문제·보정 기록](docs/history/PROJECT_HISTORY_AND_DECISIONS_2026-11-15.md), [11월 16일 상태 원문](docs/history/EXECUTION_STATUS_THROUGH_2026-11-16.md), [이력 폴더](docs/history/) |

과거 문서의 승인·대기 상태는 현재 지시가 아니다. 긴 참고 문서는 첫 요약과 접을 수 있는
목차로 필요한 부분만 읽는다. 왼팔 시연 안내 세 개는 [기존 시연 문서](docs/history/FIXED_PICK_DEMO.md)에
합쳤으며, 오프라인 실행 예시는 [도구 안내](tools/README.md#하드웨어-없는-실행-예시)로 모았다.

## 실행 흐름

```text
요청 이해·필요한 확인 → 대상 위치로 이동 → 관측 → 정차·집기 결정
→ 집기·집힘 확인 → 운반·놓기 → 실제 결과 확인·응답
```

현재 장비는 Jetson Orin Nano Super, STM32G474, 3륜 베이스·리프트·양팔 SO101,
RealSense D415와 LDS-01이다. PC 로컬 언어 모델은 현재 개발 구성이며 최종 온디바이스
완료를 뜻하지 않는다. 사용 중인 인식·계획 기술은 전체 작업에 도움이 되는지 측정해 유지하거나 교체한다.

## 하드웨어 없이 시작하기

저장소 루트에서 Python 3.12로 실행한다. 로컬 실행 기록과 빌드는 Git에서 제외한다.

```bash
python3 -m venv .venv-host
source .venv-host/bin/activate
python -m pip install -r requirements/offline.lock.txt
python tools/run/home_assistant.py demo
python tools/run/home_assistant.py demo --fail-skill pick
python tools/run/home_assistant.py serve
```

앱은 `http://127.0.0.1:18766/assistant`, 접속 키는 로컬 `output/home-assistant/access-key.txt`에
생성된다. 위 명령은 모의 장치를 사용하며 모델 다운로드나 모터 동작을 시작하지 않는다.
상세 재생·ROS·펌웨어 검사는 [기존 도구 안내](tools/README.md#하드웨어-없는-실행-예시)를 따른다.

소스는 `firmware/`, `ros2_ws/src/`, `tools/`, 설정은 `config/`, 검사는 `tests/`에 둔다.
실내 영상·지도·접속 키·실측 원본은 Git에 넣지 않는다. [파일·배포 관리](docs/REPOSITORY_MANAGEMENT.md)를 따른다.

## License

자체 코드와 문서는 [Apache License 2.0](LICENSE), 로봇 모델·STM32 구성 요소는
[제3자 고지](docs/THIRD_PARTY_NOTICES.md)를 따른다.
이전 수건 접기 개발은 [SO101-Towel-Folding](https://github.com/Anhyeonseo/SO101-Towel-Folding/tree/5b16fff82e400e4cca8cdcff96a6d1548058ef80)에 보관한다.
