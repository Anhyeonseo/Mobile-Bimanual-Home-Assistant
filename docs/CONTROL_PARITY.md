# 실물 제어에서 새 시뮬레이터로 옮긴 동작

**사용 범위는 조립 전 소프트웨어 시험이다.** STM32G474RE용 무장치 이미지와 PC의 동일한 C 코드에 Jetson 역할을 하는 Python 실행기를 연결한다. Jetson Orin Nano 보드, 실제 모터, USB·UART 포트는 사용하지 않는다. [새 프로필](../config/robot/g474_orin.json)의 보정과 실물 구동은 모두 꺼져 있다.

## 실행

일반 MuJoCo 예제는 [작업대 검증](STATION_ROBUSTNESS.md)의 구동 모형을 사용한다. `--dynamics reference`로 이전 모형을 지정할 수 있다. 아래 `verify_parity.py --step4`는 이전 조건의 회귀 시험을 유지하고, `verify_robustness.py`가 개선된 모형과 경로를 검증한다.

[개발 의존성](ELBOW_PARAFLEX.md#실행)을 설치한 저장소에서 실행한다. 최초 CAD 캐시가 없을 때만 MuJoCo 명령에 `--fetch`를 붙인다. 검증에는 ARM 교차 컴파일러, Unicorn, EGL과 기존 테스트 도구도 필요하다.

```bash
python3 -B tools/run/simulate_robot.py --backend mujoco --realism stress --seed 24 --seconds 3 --delay-ms 60
python3 -B tools/run/simulate_robot.py --backend registers --seconds 3 --async-policy
python3 -B tools/run/verify_parity.py --quick --workers 3
python3 -B tools/run/verify_parity.py --workers 8
python3 -B tools/run/verify_parity.py --step4 --workers 8
python3 -B tools/run/verify_parity.py --full --workers 8
```

- 예제 실행 명령은 기본적으로 `parity`를 선택한다. 기존 시험용 `standard`, `damped`도 명시적으로 선택할 수 있다. 라이브러리의 기존 호출은 재현성을 위해 기본값을 유지한다. 직접 사용할 때는 [create_simulator](../tools/lib/sim_runtime.py)에 `controller="parity"`를 명시한다. 전용 C 빌드가 필요하며 다른 모델과 섞으면 시작을 거부한다.
- 빠른 검사는 조건별 첫 시드와 1분 연속 운전을 쓴다. 일반 검사는 30분 가상 운전을 수행한다. [STEP 4](STEP4_VALIDATION.md)는 `--step4`로 추가하며 60분 가상 운전, 하중 정지, 파지·이송 변동과 복합 고장을 포함한다. `--full`은 이전 단계 전체와 기존 제어기 비교 시험까지 다시 수행한다. 두 옵션은 함께 사용할 수 있다.
- 실행하면 `output/parity/`에 측정값과 최초 오류(`report.json`), 리프트와 주행 시계열(`traces.json`), 12가지 정책 입력 리플레이(`replay.html`)가 생성된다. 이 브랜치에 [검증 기록](../data/g474-orin-sim/parity-report.json)과 [40g 블록 이송 영상](../data/g474-orin-sim/raised-pick.mp4)을 함께 보관했다. 리플레이는 무부하 혼합 동작만 보여 준다. 고장과 하중 시험은 JSON에서 별도로 확인한다.

## 비교 범위와 판단

[실물 시연 인계](CABINET_DEMO_HANDOFF_20261202.md)와 [설치 프로필](../config/home_assistant/firmware-profiles/wheel-raw400/mobile_profile.json)을 기준으로 시작, 명령 생성, 제한, 구동, 피드백, 실패 처리와 정지를 비교했다. 보드 소스에 있는 시험용 경로는 실제 시연에서 활성화된 기능과 구분했다. 새 시뮬레이터는 [7축씩의 양팔](ELBOW_PARAFLEX.md), 왼쪽 버스의 바퀴 7·8·9와 리프트 10을 쓴다. 두 팔의 순서는 1·2·3·11·4·5·6이며 버스 번호까지 포함해 구별한다.

| 구간 | 기존 실물 경로 | 새 시스템의 처리 |
|---|---|---|
| 기동과 장치 점검 | [장치 조사](../firmware/stm32_g474_single_arm/Core/Src/device_inventory.c), [기동과 구성](../firmware/stm32_g474_single_arm/Core/Src/binary_control.c) | 기존 18축 ID·모델·모드 검사에 전원·모드·토크 상태 확인을 추가했다. 시작 후 140ms 동안 버스를 읽고 리프트 유지, 정지된 최신 측정과 일치하는 첫 자세가 필요하다. 가상 모터는 구성이 끝난 상태로 시작한다. |
| 명령 소유권과 시간 | [v2 시퀀스 실행](../firmware/stm32_actuator/src/stream_executor_v2.c), [베이스 소유권](../ros2_ws/src/home_robot_tasks/home_robot_tasks/base_driver.py) | [실행기](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/policy_executor.py)와 [C 제어기](../firmware/whole_body_sil/controller.c)의 부팅 번호, 세션, 정책 교체, 단조 순번, 만료, 대기열, 100ms 통신 감시를 유지한다. 실물 v2와 가상 v3의 바이너리 호환은 가정하지 않는다. |
| 리프트 | [실물 리프트 제어기](../firmware/stm32_actuator/src/lift_controller.c), [이동 출력](../firmware/stm32_actuator/src/mobile_output.c) | 같은 C 소스를 [어댑터](../firmware/whole_body_sil/parity_lift.c)에 링크한다. 4096카운트 회전 누적, 상승 음수, 87.287mm/회전, 최고 100 raw, 남은 10mm 감속, 이동 오차 1.8mm 이내에서 영속도를 보낸 뒤 ±2mm 범위 안에서 유지를 확인한다. 이전 가상 모델은 절대 위치 한 단어와 단순 비례 속도만 사용했다. |
| 바퀴와 이동 | [실물 속도 생성](../ros2_ws/src/home_robot_tasks/home_robot_tasks/base_driver.py), [기록된 명령 모델](../config/home_assistant/s4_base.command-candidate.json), [Nav2 후보](../config/nav2.alohamini.candidate.yaml) | [바퀴 변환](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/parity_drive.py)으로 세 축을 함께 변환하고 [변화율 제한](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/motion_limits.py)을 둔다. 병진 각 축 0.03m/s², 회전 0.15rad/s², 바퀴별 20ms당 최대 8 raw다. 설치 한계 400 중 기록이 있는 200까지만 사용한다. C에서도 속도와 변화량을 검사한다. |
| 양팔과 그리퍼 | [동작 범위](../firmware/stm32_g474_single_arm/Core/Src/bimanual_operational_limits.c), [서보 감시](../firmware/stm32_g474_single_arm/Core/Src/servo_bus.c) | 6자유도용 논리 범위와 ParaFlex 폭 0~50mm를 적용한다. 기존 단일 팔 감시를 양팔 14축에 적용했다. 동일 축에서 부하 절댓값 950 또는 전류 절댓값 320 raw 이상이 6회 연속이면 중단한다. 기존 약 96ms를 새 읽기 주기로 환산한 값이다. 바퀴·리프트는 320 raw 초과 시 즉시 중단한다. |
| 센서와 경로 | [실물 주행 경로 검사](../ros2_ws/src/home_robot_tasks/home_robot_tasks/navigation_trial.py), [고정 차체 투영](../config/home_assistant/navigation_body.fixed.json) | 필수 라이다가 있는 MuJoCo에서는 [도착한 스캔](../tools/lib/parity_travel.py)을 차체 좌표로 변환해 기존 경로 검사 함수를 호출한다. 30mm 여유, 이동·회전 경로, 마지막 속도 0.5초 연장을 검사한다. 장애물, 빈 스캔, 기한 초과를 구분한다. [팔 충돌 검사](../tools/lib/sim_collision.py)는 목표 경로와 리프트가 아직 현재 높이에 있는 경우를 함께 본다. |
| 통신과 고장 | [이동부 피드백](../firmware/stm32_actuator/src/mobile_feedback.c), [상태 증거](../firmware/stm32_actuator/src/robot_evidence.c) | [버스 읽기](../firmware/whole_body_sil/sweep.c)의 5ms 슬롯, 20ms 전체 스캔, 서보 상태, 전압, 온도, 체크섬, 추종 오차를 유지한다. 모드 이상, 송신 완료 누락, 부하 이상, 엔코더 오류 등의 최초 발생 시각과 가능한 축·원시값을 가상 진단에 보존한다. 원래 상태 프레임 498바이트는 바꾸지 않았다. |
| 정지와 하중 | [전신 정지](../firmware/stm32_actuator/src/system_stop.c), [보드 유지 검사](../firmware/stm32_g474_single_arm/Core/Src/mobile_board.c), [하중 감시](../ros2_ws/src/home_robot_tasks/home_robot_tasks/payload_monitor.py) | STOP은 예약을 폐기하고 바퀴와 리프트부터 0으로 만든다. 이후 새 측정으로 양팔 유지 자세를 한 번 고정한다. 실제 구성과 별개로 가상 버스별 전송 완료, 리프트 유지, 32카운트 이내의 팔 위치, 100ms 이상 정지한 새 표본과 호스트의 연속 세 번 확인을 요구한다. 파지 유지 여부는 별도 결과로 기록한다. |

## 코드를 수정할 때

정책 모듈은 기존처럼 [RobotRuntime](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/robot_runtime.py)에서 `Action`, `Ticket`, `Observation`을 가져온다. 입력·출력 형식, 타임아웃, 리프트와 바퀴의 제한 값은 그대로다. 모듈별 책임은 다음과 같다.

| 확인하려는 동작 | 담당 코드 |
|---|---|
| 관측 발행, 정책 교체, 20ms 주기와 종료 | [robot_runtime.py](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/robot_runtime.py) |
| 입력 형식, 부분 명령 확장, 비동기 결과의 순서와 유효성 | [policy_io.py](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/policy_io.py) |
| 센서 만료, 가장 오래된 모터 측정 시각, 차체와 전신 정착 | [observation_state.py](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/observation_state.py) |
| 정책 주기 변환과 리프트 목표 범위, 물리 단위와 모터 단위의 변화량 제한 | [policy_planning.py](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/policy_planning.py), [motion_limits.py](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/motion_limits.py) |
| 대기열 승인과 적용 확인, 복구와 STOP | [policy_executor.py](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/policy_executor.py) |
| v3 패킷, 가상 모터, 제어기와 버스의 시각 동기화 | [sil_protocol.py](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/sil_protocol.py), [virtual_plant.py](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/virtual_plant.py), [whole_body_sil.py](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/whole_body_sil.py) |
| C 제어 상태와 명령 검증, 버스 읽기, 과부하와 전송 완료, STS 출력 | [controller.c](../firmware/whole_body_sil/controller.c), [sweep.c](../firmware/whole_body_sil/sweep.c), [supervision.c](../firmware/whole_body_sil/supervision.c), [sts_output.c](../firmware/whole_body_sil/sts_output.c) |
| 시뮬레이터 조립과 모드별 PC·ARM 빌드 위치 | [sim_runtime.py](../tools/lib/sim_runtime.py), [sil_build.py](../tools/lib/sil_build.py) |

추론 스레드는 `get_observation()`과 `post_action()`만 쓴다. 제어 스레드는 입력을 승인한 뒤 해당 관측을 소진한다. 계획을 검증하는 동안 더 최신 응답이 도착하면 다음 주기에 처리한다. 정책 교체로 같은 모터 측정을 다시 발행해도 정착 표본 수는 늘지 않는다. [경계 조건 테스트](../tests/test_runtime_components.py)와 [보간 테스트](../tests/test_policy_planning.py)는 제어기를 빌드하지 않고도 이 규칙을 검사한다.

## 정책 작성 시 주의할 점

1. [관측과 동작](SIMULATION_SYSTEM.md)의 18개 제어 축, 49개 특징, 12가지 출력 형식은 그대로다. `anchor`는 승인해 보낸 목표, `applied`는 MCU가 적용했다고 보고한 목표, `measured`는 모터 피드백이다. 이 세 값은 서로 다를 수 있다.
2. 이동 중 팔 전용 입력을 보내면 팔은 움직이고 차체는 감속한다. 차체 정지 후 작업하려면 `base_velocity`에 0을 계속 보내고 `obs.base_at_rest`를 확인한다. 마지막 명령과 관측 속도가 모두 0이고 바퀴 엔코더가 안정된 6개 독립 표본이 필요하다. `obs.at_rest`는 마지막 적용 자세에 대한 전신 정착 신호다. 두 값 모두 STOP 확인이나 하중 보존을 대신하지 않는다.
3. 먼 높이로 이동할 때는 새 관측마다 `obs.action("lift", [[목표_미터]] * 5)`를 갱신한다. 한 번에 보낸 요청이 기한 뒤까지 계속 실행되지 않는다. 목표는 측정 위치보다 20mm 이상 앞서가지 않도록 제한하고 보정 시 `lift_follow`를 반환한다. MCU의 추종 오차 한계 30mm는 그대로다. 전신 궤적은 기존 연속성 조건도 만족해야 한다. 원래 요청 높이와 `measured[17]`의 차이를 별도로 확인한다.
4. 일반 속도 0은 감속 요청이다. 명시적 STOP과 고장 정지는 가속도 제한 없이 구동 0을 우선한다. 200ms 안에 확인되지 않으면 `UNCONFIRMED`가 되며 이후에도 계속 관측한다. 확인 후에도 움직이면 판정을 철회한다. `FAULT`는 자동으로 풀지 않는다. 40g 시험에서 쓴 `CarryGuard`는 고정된 피치 자세에 한정된다.

## 일시적인 측정 이상과 고장 구분

기본 검증 명령은 [72개 통신 시험](../tools/lib/safety_trials.py), [무부하 개폐](../tools/lib/safety_host_trials.py), [양손 랙의 목표 응답](../tools/lib/rack_response.py), [높인 테이블에서의 파지](../tools/lib/safety_pick.py)를 수행한다. 빠른 검사는 마지막 항목을 생략한다. 결과는 `transport_safety`, `free_racks`, `rack_response`, `raised_pick`에 있다. 재조회 횟수와 취소 횟수는 정해진 주입 시나리오의 결과이며 실물 고장률 추정에 사용하지 않는다.

| 관측 | 제어 동작과 확인 기준 |
|---|---|
| 실행 중 최초 응답 누락, 정상 길이·주소의 체크섬 오류, 유효한 901~1000µs 응답 | 한 UART에서 최대 두 슬롯을 쓰는 구간에 한해 최소 1ms 비운 뒤 남은 슬롯에서 실패 축과 건너뛴 축을 한 번 읽는다. 원 패킷은 폐기하고 900µs 기한을 새 응답에도 적용한다. 이 사이에는 다음 명령을 받지 않는다. |
| 재조회할 시간이 부족함 | 양쪽 대기열을 취소한다. MCU의 `STOP_LATCHED / RECHECK` 및 호스트의 `feedback_recheck`가 원인을 나타낸다. 불완전한 관측은 정책에 보내지 않는다. 다음 온전한 스캔이 성공해도 정지 잠금은 유지한다. 정지 확인 및 명시적 새 세션이 필요하다. |
| 재조회 실패, 250ms 안에 또 발생한 읽기 이상, 모드·토크·전송 확인 실패, 장치 오류, 과열, 전압 이상 | `FAULT`를 유지한다. 250ms는 반복 이상 판단 창이다. 20ms 스캔, 40ms 호스트 피드백 유효시간, 100ms MCU 명령 감시는 연장하지 않는다. |
| 정지 명령 후 팔·그리퍼·바퀴 위치가 이웃한 두 값 사이에서 변함 | [정지 확인](../firmware/whole_body_sil/parity_rest.c)은 축별 고정 범위가 1카운트 이내인 상태를 최소 400ms 관찰한다. 모든 속도와 Moving은 0이어야 한다. 리프트는 별도로 엄격하게 확인한다. 새 이동이 보이면 확인을 철회한다. |
| 속도 목표 0인 바퀴에서 ±50 raw가 연속 두 번 반대 방향으로 보고됨 | 시작 위치로 복귀하고 이동폭이 1카운트 이내면 한 번 허용한다. 같은 방향으로 오차가 반복되거나 세 번째 오차가 이어지면 추종 고장이다. STOP 판정에는 이 예외를 쓰지 않는다. |
| 리프트가 도달 경계에서 흔들림 | SIL에서만 진입 여유 0.2mm를 둔다. 유지 대기 중에도 ±2mm를 벗어나면 고장이다. 실물용 공통 코드에서 여유 기본값은 0이다. |
| 그리퍼가 늦게 따라오거나 걸림 | 랙의 전체 개폐 폭을 기준으로 20ms당 최대 0.5mm, 관측에서 4mm 앞까지 계획한다. 적용·예약 오차가 같은 방향으로 3mm 이상이고 120ms간 기준에서 3카운트 미만이면 `jaw_obstruction`으로 정지한다. 가속 중에는 아래의 진행 검사도 병행한다. 접촉과 기계적 걸림을 구별할 수 없어 자동으로 열지 않는다. MCU 추종 한계 6mm는 유지한다. |

`--async-policy`는 20ms 주기의 제어부와 별도 추론 스레드를 실행한다. 만료될 결과가 대기 중인 유효한 결과를 덮어쓰지 않게 한다. `--delay-ms`는 가상 지연을 주입하는 별도 시험이다. 두 옵션은 함께 사용하지 않는다. 두 경우 모두 관측의 원 시각과 명령 기한을 보존한다.

## ParaFlex 개폐 제어와 오버슈트

[호스트 계획기](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/policy_planning.py)는 좌우 각 랙에 대해 20ms마다 목표까지 남은 거리를 계산한다. 최고 속도 25mm/s, 가속도 60mm/s²를 적용하고, 남은 거리에 따라 제동 속도 상한을 낮춘다. 제동 계산에는 72mm/s²를 쓴다. 목표 근처에서는 매 주기 잔여 거리의 25%를 기준으로 접근하고 0mm와 50mm 부근에서는 더 감속한다. 마지막 미세 이동은 남은 거리까지만 허용한다. 이 계수는 무부하 모형에서 선정했다. 긴 동작은 새 관측마다 목표를 갱신한다.

[실행기](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/policy_executor.py)는 전송을 확인한 명령의 변화량만 다음 계획에 넘긴다. 미전송 예측을 교체해도 가속이 누적되지 않는다. 방향이 바뀌면 새로 가속한다. 명시적 STOP은 이 경로를 거치지 않는다. 가속 중 적용·예약 오차가 같은 방향으로 0.25mm 이상인 동안 최소 120ms간 모터 위치 변화가 기준에서 3카운트 미만이면 진행을 확인한다. 이 구간에서 적용 명령이 1mm 이상 움직였고 두 오차가 모두 1.5mm 이상일 때도 걸림으로 정지한다. 방향이 바뀌거나 관측이 누락되면 증거를 새로 모은다.

무부하 비교는 양손에 반대 방향 목표를 넣고 같은 기구, C 제어기, 지연·잡음 조건으로 반복했다. 랙 두 축의 이동량 합을 1ms마다 채점했다. 제어기는 이 물리량에 접근하지 않는다. STS 피드백은 20ms마다 읽고 TPU 손끝 간격은 측정하지 않는다. 목표를 지나친 최대 거리와 시험 종료 직전까지 연속 200ms 이상 유지한 ±0.2mm 정착 조건을 따로 검사한다. 이 수치는 시뮬레이션 회귀 기준이며 실물 공차나 보호 정지 한계로 쓰지 않는다.

| [동일 입력 전후 비교](../data/g474-orin-sim/rack-response/comparison.json) | 목표 수 | 이전 최대 초과량 | 개선 후 최대 초과량 |
|---|---:|---:|---:|
| 25→8→42mm 직접 요청 | 52 | 2.905mm | 0.061mm |
| 같은 경로를 20ms당 1mm씩 요청 | 52 | 2.905mm | 0.061mm |
| 25→23→27→25mm 미세 이동 | 78 | 1.531mm | 0.084mm |
| 400ms 후 반전해 새 목표로 이동 | 26 | 3.464mm | 0.183mm |

반전으로 취소한 첫 목표 26건은 정착 집계에서 제외했다. 반전 요청 뒤 기존 방향으로 더 움직인 최대 거리는 5.192mm에서 2.558mm로 줄었다. 이 값은 새 목표를 지나친 거리와 다르다. 208개 목표의 평균 최초 ±0.2mm 진입은 849ms에서 1,096ms로 늦어졌다. 정착은 199건에서 208건으로 늘었다. 직접 요청 52건의 평균 정착 시간은 1,674ms에서 1,557ms로 줄었다.

[반전 후 시계열](../data/g474-orin-sim/rack-response/overshoot.png)은 개선 전과 개선 후에 최대 초과량을 낸 두 조건을 각각 비교한다. 기본 검증은 위 208건과 0·50mm 양 끝단 52건을 함께 검사한다. 260건 모두 정착했고 끝단 최대 초과량은 0.013mm였다. [기준선](../data/g474-orin-sim/rack-response/before.json)과 비교하려면 저장소 루트에서 아래 명령을 실행한다. 이전 및 현재 버전의 모델, 가상 MCU, 입력과 시드가 일치해야 한다.

```bash
PYTHONPATH=".:build/physics_deps:build/sil_deps:ros2_ws/src/so101_arm_bridge:ros2_ws/src/home_robot_tasks" \
  python3 -B -m tools.lib.rack_response --scene output/upgrade/scene.xml --workers 8 \
  --seeds 24 5 61 101 207 3215 --baseline data/g474-orin-sim/rack-response/before.json
```

## 검증 결과와 남은 한계

- [동일 조건의 전후 비교](../data/g474-orin-sim/safety-comparison.json)에서 주행 중 단발성 이상 54건은 기존 C 제어기가 전부 고장으로 잠갔다. 개선판은 21건에서 재조회 후 같은 계획을 진행했고 33건에서 계획을 취소하고 정지를 확인했다. 두 번 연속 응답을 누락한 18건은 모두 35ms 이내에 고장으로 잠겼다. 이 72건의 PC와 Cortex-M4 에뮬레이터 통신 기록 20,945개가 일치했다.
- 기존 왼쪽 무부하 25→8→42mm 시험 9건에서 20ms 간격의 STS 환산 최대 초과량이 1.7233mm에서 0.0156mm로 줄었다. [추가 시드 4개](../data/g474-orin-sim/rack-response/holdout.json)의 양손 시험은 목표 144건이 모두 정착했고 최대 초과량은 0.159mm였다. 이상적 조건 4회는 기본 시험과 중복된다.
- [가상 레지스터 시험](../data/g474-orin-sim/rack-response/registers.json)에서 좌우 개폐와 지연 유무를 조합한 걸림 8건은 모두 240~260ms에 감지했다. 정상 8건은 보호 정지 없이 1.14~1.26초에 오차 0.1mm 미만에 진입했다. 가감속을 반영해 정상 접근은 1.10초에 1mm 미만, 1.30초에 0.1mm 미만으로 검사한다. 걸림 검출 시한은 그대로다.
- 높은 작업대 시험은 리프트에 332mm를 직접 요청하고 330.198mm에서 자세를 확인했다. 40g 블록을 옮기는 중 우측 팔꿈치 롤의 응답을 한 번 누락했다. 한 차례 재조회 후 최대 56.965mm 들고 수평으로 98.494mm 옮겼다. 작업대 지지 후 그리퍼를 열었고 STOP 요청 200ms 뒤 정지를 확인했다. 이때 리프트는 이송 중 0.041mm 범위에서 변했다.
- 가상 모터 30분 동안 90,000개 목표와 179회 정책 교체를 확인했다. 5·10·25·50Hz 입력을 번갈아 사용했다. 제어 시간은 가상 시계다.
- 13개 MuJoCo 조건에서 200→212mm 요청 후 약 8.8초에 제어 허용 범위에 진입했다. 9.40~9.42초에 유지가 확인됐다. 최종 높이는 210.198~210.218mm 범위였다. 마지막 1초간 모터의 반대 방향 명령은 없었다. 212mm의 정밀 도달 성능은 별도 과제다.
- 고지연 주행 21건에서 정·역주행, 정속, 제동, 입력 중단, 통신 상실, 팔 전용 입력을 비교했다. 16mm/s 주행에서 명시적 STOP 이후 0.66~0.67mm, 팔 전용 입력 이후 약 5.23mm 더 이동했다. 이는 가상 차체의 이동 거리다.
- 고장 12종을 PC와 Cortex-M4에서 재생했다. 라이다 장애물과 유효점 없는 스캔은 별도의 주행 중 주입 시험이다. 위험을 보고한 입력이 도착한 후 다음 제어 명령을 보내기 전에 대기열을 취소한다. 최초 물리적 발생에서 검출까지의 시간은 이 시험에 포함되지 않는다.
- 정상 40g 파지에서는 물체가 약 8.81mm 올라갔을 때 정지를 요청했다. 440ms에 정지를 확인했고 1.5초 뒤에도 물체는 초기보다 약 6.03mm 높았다. 두 시험에서 7.14초에 양쪽 접촉과 공중 유지 조건이 잠시 깨졌다. 8초 마찰 급락 주입 직전에는 양쪽 손가락이 물체를 들고 있었다. 8.04초에 물체가 다시 테이블에 닿았고 8.06초에 경보와 STOP이 발생했다. 바퀴 목표는 0이었으나 1.5초 동안 차체가 약 0.20mm 움직여 정지 확인에 실패했다. 접촉과 지지 여부는 시뮬레이터가 채점에만 사용한다.
- **모형 가정** · 200mm의 초기 높이와 엔코더 128은 가상 기준이다. [과거 리프트 기록](history/HOME_ASSISTANT_S2.md)을 참고해 100 raw를 초당 약 100카운트로 놓았다. 회전 관성 0.0012kg·m²를 변환하고 100 raw에서 80N의 가상 힘 한도를 쓸 수 있도록 속도 이득을 정했다. 구동 명령이 0이 아닌 동안 500ms간 목표 방향으로 한 카운트도 진행하지 않을 때 중단하는 조건은 새 시험용이다. 바퀴 속도와 위치는 명령 모델의 역변환과 누적값이다.
- **미이식·미실측** · 실제 전원 인가 및 토크 순서, 모드·속도·오프셋 레지스터 재확인, 원점 복귀, 새 팔의 raw 범위와 회전 경계, UART/DMA 시간과 복구, 장치별 전기적 특성, 바닥 마찰과 제동, 카메라 외부 보정, TPU 물성은 조립 뒤 확인해야 한다. 가상 전송 완료는 포트가 수신한 ACK가 아니다. 새 재조회 절차는 가상 버스에 한정된다. 실제 UART의 늦은 응답 분리와 슬롯 여유는 검증하지 않았다.
- **범위** · 라이다 한 평면과 고정 차체 투영은 사각지대, 팔과 운반 물체를 모두 덮지 못한다. 센서가 없는 시험은 이 검사를 수행하지 않는다. 구형 지도·Nav2 경로, 시연 전용 예외, MoveIt 실물 실행, 장치 설정과 웹 조작 화면은 공통 제어기 밖에 둔다. 이 결과는 실물 배포 승인이나 낙하 방지를 보증하지 않는다.
