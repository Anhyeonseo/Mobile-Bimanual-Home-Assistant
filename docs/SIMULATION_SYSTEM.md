# 조립 전 개발 환경

정책은 관측 하나를 받아 해당 관측에 연결된 동작을 반환한다. [RobotRuntime](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/robot_runtime.py)이 입력 형식, 시각, 정책 교체, 대기열과 정지를 관리한다. [실행기](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/policy_executor.py)가 목표를 20 ms 단위로 변환한다. 같은 STM32G474RE용 C 제어기가 두 가상 장치에서 STS3215 명령과 상태 패킷을 처리한다.

실물 포트, ROS 노드, 학습 가중치가 필요 없다. 프로필의 `calibrated`와 `motion_enabled`는 모두 꺼져 있어야 한다. 생성한 자체 시험용 ELF를 보드에 올리지 않는다.

예제 명령은 [실물 제어 동작을 반영한 설정](CONTROL_PARITY.md)을 기본으로 한다. Python에서 직접 호출할 때는 `controller="parity"`를 지정한다. 아래 `verify_system.py`는 이전 기준선에 해당한다. 새 설정은 `python3 -B tools/run/verify_parity.py`로 검증한다.

## 실행

이 개발 폴더의 최상위에서 실행한다. 새 PC에서는 [의존성 설치](ELBOW_PARAFLEX.md#실행)를 먼저 하고 첫 MuJoCo 실행에만 `--fetch`를 붙인다. 캐시가 있으면 네트워크가 필요 없다. Linux의 헤드리스 렌더링은 EGL을 사용한다. 통합 검증은 리플레이 동작을 검사하므로 Node.js도 필요하다. 이 개발 환경에서는 Node.js 22로 확인했다.

```bash
python3 -B tools/run/simulate_robot.py --seconds 5 --hz 10 --delay-ms 60
python3 -B tools/run/simulate_robot.py --backend mujoco --seconds 5 --hz 10 --delay-ms 60
python3 -B tools/run/verify_system.py --system-only --minutes 1
python3 -B tools/run/verify_system.py
```

- 첫 두 명령은 같은 예제 함수를 호출한다. 기본 `registers` 환경은 두 모터 버스, 가상 엔코더와 통신 지연을 빠르게 시험한다. 접촉과 간섭을 계산하지 않는다.
- `mujoco` 환경은 사용자가 지정한 BOM의 SO-101 팔꿈치 롤, 기존 손목과 ParaFlex, 리프트와 이동 베이스를 쓴다. 4개 손가락의 변형을 116개 수동 자유도로 근사한다. 장면에서 RGB-D와 라이다를 생성하고 경로를 검사한다. [기구와 모터 배치](ELBOW_PARAFLEX.md), [길이와 보정](ELBOW_CALIBRATION.md)을 참고한다.
- `simulate_robot.py --backend mujoco`의 기본 `parity` 설정은 [관측 기반 경로 검사](STEP6_DEPENDENCIES.md)를 사용한다. 결과의 `preflight`가 `measured + lidar`인지 확인한다. 자유 공간 예제에서 작업대는 진입 금지 구역이다. 작업대에 접촉하는 시험은 [별도 지도와 카메라를 사용한 STEP 6](STEP6_VALIDATION.md)에서 실행한다.
- 세 번째 명령은 제어기를 다시 빌드하고 새 시스템 시험만 수행한다. 마지막 명령은 기존 STEP 1~3 검증부터 새 시스템 시험과 30분 가상 연속 운전까지 실행한다. `--host-only`는 ARM 교차 빌드와 비교를 생략한다. `--minutes`는 가상 모터 시험 길이를 1~120분으로 지정한다.
- [통합 리플레이](../output/system/replay.html), [판정 결과](../output/system/report.json), [두 환경의 시계열](../output/system/traces.json)은 검증이 성공했을 때 교체된다. 예제 정책만 실행해도 이 파일들은 유지된다. 축별 측정과 명령을 선택하고 재생 막대를 움직이면 해당 시점에 도착한 센서 영상과 경과 시간이 보인다. 자세도는 근사 투영이고 RGB-D는 가상 카메라 영상이다.

센서 지연, 무작위 측정 오차와 장착·영점 오차, 모터별 지연은 [현실성 시험](SIMULATION_REALISM.md)에서 선택한다. 기존 명령은 추가 오차가 없는 설정을 유지한다.

## 정책을 붙이는 최소 예

이 폴더 최상위에 신뢰하는 로컬 Python 모듈 `my_policy.py`를 두고 다음 함수를 작성할 수 있다.

```python
def predict(obs):
    left = list(obs.anchor[:7])
    left[3] = 0.02
    return obs.action("left_arm", [left] * 5, dt_ms=20, ttl_ms=320)
```

```bash
python3 -B tools/run/simulate_robot.py --backend mujoco --policy my_policy:predict --hz 10 --delay-ms 60
```

[실행 도구](../tools/run/simulate_robot.py)는 함수를 같은 프로세스에 불러온다. 별도 격리가 없으므로 신뢰하는 함수만 지정한다. 5, 10, 25, 50 Hz 중 하나를 선택한다. 위 예제에서는 100 ms 간격으로 호출하고 결과를 가상 시간 60 ms 뒤에 전달한다. 한 번에 한 건만 처리하며 늦으면 다음 호출에서 최신 관측을 쓴다. 동기 함수 자체가 오래 걸려도 가상 시계는 멈춰 있다. 실행 결과의 가상 시간에는 초기화와 정지 확인 시간도 포함된다. 실제 추론 지연이나 처리량을 재는 명령은 아니다. 기본 예제가 5개 목표를 반환하므로 5 Hz로 실행하면 중간에 위치 유지와 베이스 제동이 들어간다.

### 관측과 동작

| 관측 필드 | 의미 |
|---|---|
| `now_ms`, `ticket` | 가상 MCU 시각과 원 관측의 식별 정보. 세션, 부팅, 프로필, 정책 세대, 표본 번호, 가장 오래된 모터 시각, 필수 센서 만료 시각을 묶는다. |
| `names`, `measured` | 18개 정책 채널의 순서와 가상 피드백. 좌우 팔 각 7개, 차체 속도 3개, 리프트 1개다. 바퀴별 원시 속도는 `motors`에서 본다. |
| `anchor`, `applied`, `applied_ms` | 제어기가 수락한 마지막 목표, 상태 패킷으로 적용까지 확인한 목표와 시각. 측정값과 구분한다. |
| `features` | 관절각 12, 추정 각속도 12, 폭 2, 베이스 속도 3, 리프트 높이와 속도 2, 직전 적용 동작 18을 합쳐 49개다. |
| `motors` | 두 버스의 18개 STS 가상 상태. 위치, 속도, 부하, 전류, 전압, 온도, 이동 여부와 시료 나이를 포함한다. |
| `sensors` | 채널별 `captured_ms`와 읽기 전용 `payload`. 주기가 다르므로 같은 제어 표본에 들어와도 촬영 시점은 다를 수 있다. |

동작의 모양은 `[행 수, 채널 수]`다. 순서가 있는 수치 배열이나 밀집 NumPy 배열을 받는다. 행 수는 1~128, 원래 간격은 1~200 ms다. 정책별 역정규화, 축 순서와 좌표계 변환은 해당 어댑터가 책임진다. [12종의 실제 입력 예제](../tools/lib/system_trials.py)와 [기본 변환 규칙](POLICY_EXECUTOR.md)을 참고한다.

| 형식 | 크기 | 한 행의 의미 |
|---|---:|---|
| `whole_body` | 18 | 왼팔 관절 6개와 폭, 오른팔 관절 6개와 폭, 차체 vx·vy·yaw rate, 리프트 높이 |
| `velocity`, `joint_delta` | 18 | 팔·폭·리프트의 속도 또는 증분. 베이스는 두 경우 모두 차체 기준 속도 |
| `joint_position`, `aloha` | 14 | 양팔과 그리퍼. aloha의 폭만 0~1을 0~50 mm로 변환 |
| `left_arm`, `right_arm` | 7 | 해당 팔의 관절각 6개와 폭 |
| `gripper`, `lift`, `base_velocity` | 2, 1, 3 | 양쪽 폭, 높이, 차체 속도 중 선택 |
| `tcp_pose`, `tcp_delta` | 18 | 좌우 각각 base_link 기준 xyz와 회전벡터, 폭. 뒤에 베이스 속도와 높이. delta에서도 폭과 높이는 절대값 |

길이는 m, 각도는 rad, 속도는 초 단위다. 한 팔의 관절 ID 순서는 1, 2, 3, 11, 4, 5이고 그리퍼가 6이다. 좌우 버스는 분리되어 있다. 왼쪽 버스의 7~9는 바퀴, 10은 리프트다. 생략한 위치축은 `anchor`를 유지하고 생략한 베이스는 0 속도를 요청한다. 지원 형식은 `robot.formats`로 조회한다. 영상이나 언어 지시만 출력하는 모델에는 이를 동작으로 바꿀 별도 정책이 필요하다.

### 추론 스레드와 제어 루프

`create_simulator()`로 만든 한 세션에서 소유 스레드가 `initialize()`, `arm()`, `step()`, `stop()`, `poll_stop()`을 호출한다. `get_observation()`과 `post_action()`은 추론 스레드에서도 사용할 수 있다. `post_action()`의 True는 수신함에 들어갔다는 뜻이다. 실제 승인은 제어 루프에서 이뤄지고 `submit_action()`은 승인된 20 ms 단위 목표점들을 반환한다.

추론을 분리할 때는 [PolicyWorker](../ros2_ws/src/so101_arm_bridge/so101_arm_bridge/policy_worker.py)에 `predict`를 넘긴다. `with PolicyWorker(predict) as worker` 안에서 소유 스레드가 최신 관측에 `worker.offer(obs)`를 호출하고 매 제어 주기 `worker.drain(robot)` 후 `robot.step()`을 호출한다. 추론 중 한 건과 대기 관측 한 건, 완료 결과 한 건만 둔다. `step()`이 None을 반환하면 새 추론을 요청하지 않는다. 별도 스레드에서도 모델 실행을 강제 취소할 수 없으므로 종료 시 늦은 결과를 버린다. 가상 시계를 실제 시간보다 빠르게 진행하면 추론이 끝나기 전에 만료할 수 있다.

- 정책 교체는 `switch_policy()`가 반환한 새 관측부터 시작한다. 이전 작업자와 미전송 구간을 무효화한다. 이미 STM32가 승인한 목표는 남으므로 즉시 취소해야 하면 `stop()`을 쓴다. 교체 자체는 만료 시각을 연장하지 않는다.
- 기본 정책 기한은 원 모터 관측부터 320 ms이고 최대 500 ms다. 필수 센서 기한과 요청 TTL 중 더 이른 한계를 적용한다. 전달 지연을 모사할 때는 40 ms 선행 예약과 마지막 수신 확인 20 ms까지 만료 전에 끝나는 부분만 승인한다. 긴 묶음은 전부 실행된다고 가정하지 않는다.
- 잘못된 후보는 앞선 계획과 만료 시각을 바꾸지 않는다. 새 명령이 잠깐 없으면 이전 자세 유지와 베이스 제동을 요청한다. 기한이 다하면 남은 승인분만 확인한 뒤 STOP을 보낸다. 미응답, 늦은 모터 상태, 제어 주기 이탈, 현재 정책의 비동기 추론 오류는 정지 또는 FAULT로 처리한다.
- STOP 응답과 기계적 정지를 구분한다. `poll_stop()`으로 최신 정지 피드백을 3회 연속 확인해야 STOPPED가 된다. 200 ms가 지나도 증거가 부족하면 UNCONFIRMED이며 이후 확인을 계속할 수 있다. FAULT는 자동으로 해제하지 않는다. STOP 자체가 유실되면 세션을 닫았다고 표시하지 않고 재시도를 허용한다. `close()`만으로 정지 확인을 대체할 수 없다.

## 검증 범위와 한계

1. 두 환경에서 같은 예제 정책으로 12개 형식과 120개 목표를 실행한다. 형식 전환 때마다 관측을 다시 발급하고 마지막 두 응답까지 대조한다. 18개 채널이 변하고 무부하 상태에서 정지가 확인되어야 한다.
2. [가상 센서](../tools/lib/sim_sensors.py)는 320×240 RGB와 광축 깊이(m)를 10 Hz로, 360방향 거리(m)를 5 Hz로 생성한다. 무효 거리는 0이며 `valid`가 거짓이다. 가상 장면의 실제 렌더링과 광선 교차를 사용한다. 카메라와 라이다 각각에 대해 첫 응답 대기 중 누락 및 이동 중 중단을 시험한다. 시간표에 따른 최신 관측 묶음이며 센서 융합이나 장애물 인식 성능을 검증하지 않는다.
3. [간섭 검사](../tools/lib/sim_collision.py)는 MuJoCo 내부의 기구와 장면 좌표를 사용한다. 정책에는 물체의 정답 위치나 접촉력을 전달하지 않는다. 목표 승인과 전송 직전, 남은 예약의 실행 직전에 경로를 검사한다. 2 mm 여유를 두고 이동 구간을 시간과 예상 이동량에 따라 나눈다. 손가락과 물체의 의도한 접촉은 허용한다. 케이블, 바퀴 외형, 모델 밖 장애물, 관성에 의한 초과 이동과 잡은 물체의 미래 궤적은 보증하지 않는다.
4. PC용 C와 Cortex-M4 에뮬레이터에서 동일한 가상 모터 시나리오와 장애를 재생해 패킷을 비교한다. 별도로 가상 모터에서 정책 주파수를 10초마다 바꾼다. 30분이면 90,000개 목표가 생성되며 종료 전 두 주기를 더 읽어 마지막 목표까지 적용 시각과 값을 대조한다. MuJoCo나 실물로 30분 운전했다는 의미는 없다.
5. Jetson의 실제 추론 시간, UART·DMA와 전원, 영점과 유격, 배선 간섭, 카메라 외부 파라미터, Bambu Lab TPU 95A HF 출력물의 강성과 마찰은 조립 후 실측해야 한다. 무부하 정지 결과로 물체를 든 상태의 정지를 판단할 수 없다. [파지 복구](RULE_RECOVERY.md)는 기본적으로 꺼져 있고 자동 재파지는 없다. 기존 실패 사례도 그대로 남긴다.
