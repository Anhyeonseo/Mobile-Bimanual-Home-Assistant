# Phase 3 · 양팔 모바일 매니퓰레이터의 물리 검증

이 모델은 조립 전 강체 패드 기준 시험용이다. 실제 출력 사양에 맞춘 [팔꿈치 롤과 TPU 손가락 시험](ELBOW_PARAFLEX.md)은 별도로 제공한다. 추가 팔꿈치, ParaFlex 체결 위치, 관절 한계와 모터 특성은 실물 보정이 필요하다. 장치 포트를 열거나 실제 모터에 명령을 보내지 않는다.

## 실행

저장소 최상위에서 `python3 tools/run/verify_physics.py`를 실행한다. 이전 SIL 검증을 포함한다. 결과는 `output/physics`에 생성된다. 모델 압축 파일을 풀었으면 `scene.xml`과 `robot.urdf` 옆에 `meshes` 폴더를 유지한다.

- `--through 1`은 PC용 제어기와 Cortex-M4 에뮬레이터의 기존 검증까지만 실행한다.
- `--through 2`는 MuJoCo 장면과 URDF를 만들고 좌표계, 관절 제한, 충돌 검사를 추가한다.
- `--through 3`은 18개 동작값으로 전신 정책 세 종류의 합성 궤적 400개를 실행한다.
- 기본 4단계는 파지, 이송과 놓기, 열린 그리퍼 대조 시험, 질량·마찰 변화 시험을 포함한다.
- `--no-video`는 수치 검증과 모델 내보내기만 수행한다. `--host-only`는 ARM 검증을 생략한다. 일부 단계만 실행하면 이전 단계의 파일이 남을 수 있다.

기준 시험이 실패하면 실행이 중단된다. 민감도 비교에서는 파지 실패 자체가 측정 결과이므로 조건별 결과를 별도로 읽는다.

## 설치와 산출물

Linux x86-64, Python 3.12, MuJoCo 3.3.7, CPU에서 실행했다. 현재 개발 폴더에는 `build/physics_deps`와 `build/sil_deps`에 의존성을 따로 설치했다. 다른 PC에서는 아래와 같이 준비한다.

```bash
sudo apt-get install build-essential cmake python3-venv gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi libegl1 libgl1-mesa-dri ffmpeg fonts-noto-cjk fonts-dejavu-core
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements/whole-body-physics.txt
.venv/bin/python tools/run/verify_physics.py
```

| 파일 | 확인할 내용 |
|---|---|
| `scene.xml` | 베이스 평면 이동, 양팔, 대칭 랙, 리프트, 테이블과 자유 물체가 있는 MuJoCo 장면 |
| `robot.urdf` | 로봇만 포함한 26링크 모델. 평면 베이스는 고정되며 양팔의 두 번째 턱은 각각 첫 번째 턱을 따라간다 |
| `robot_models.zip` | 위 두 모델과 상대경로 메시, 실험 설정, 결과, 출처 및 라이선스 |
| `report.json` | 수치 판정 및 질량·마찰별 결과 |
| `whole_body.json` | 8초간 400개 정책 명령, 49차원 관측, 측정값과 관절 상태 |
| `trace.json`, `open_control.json` | 파지 및 열린 그리퍼 대조 시험의 20 ms 간격 표본 |
| `compare_150g_mu0.1.json`, `compare_150g_mu0.3.json` | 같은 질량에서 마찰만 바꾼 두 궤적 |
| `demo.mp4`, `friction.mp4` | 실제로 계산한 자세를 두 시점 및 두 조건으로 재생한 무음 영상 |

### 설계와 가정

- Layer 2는 20 ms마다 목표를 전달한다. Layer 1이 5 ms마다 출력한 STS 동기 쓰기 패킷을 해석해 MuJoCo를 1 ms씩 다섯 번 실행하고, 측정 상태를 같은 제어기로 돌려준다. PC와 Cortex-M4 에뮬레이터에서 기준 파지 386개 표본의 일치를 확인한다. 에뮬레이터는 실제 주변장치나 통신 지연을 재현하지 않는다.
- URDF와 MJCF에 같은 SI 좌표를 쓴다. 기존 `s2_coordinates.development.json`의 양팔 장착 위치와 `s4_base.nominal.json`의 바퀴 7, 8, 9 순서를 유지했다. 양팔은 몸통에서 그리퍼까지 어깨 pan, 어깨 lift, 팔꿈치 굽힘, 팔꿈치 롤, 손목 피치, 손목 롤 순이다. 모터 ID 순서는 각각 1, 2, 3, 11, 4, 5, 6이다. 좌우 버스는 다르다. 양의 회전축은 중립 자세에서 대략 +Z, +Y, −Y, +X, −Y, +X 방향이다. 실기 부호와 영점은 미확정이다.
- 팔꿈치 롤을 포함한 6축 원점과 방향은 조립 CAD 기준이다. 이 기준 시험에서 팔과 그리퍼 외형은 단순화했다. `config/robot/physics_fixture.json`에 6축 간 거리와 방향, 손목 roll에서 부착면까지의 가정값 −1 mm, 부착면에서 TCP까지 119.725 mm, 핀 길이 55 mm와 최대 개구폭 50 mm 등을 분리했다. 다른 조립체의 장착 오프셋을 그대로 보장할 수 없다. 실제 TPU Fin Ray 변형, 기어 유격, 손목 케이블과 카메라는 모델링하지 않았다.
- 한 그리퍼에 모터 한 개와 대칭 슬라이드 두 개를 둔다. 랙 이동량은 힘 제한이 있는 위치 서보와 등거리 제약으로 연결했다. 팔과 승강부는 이상적인 중력 보상을 가정한다. 모터별 토크, 영점, 50 mm 폭과 임시 서보 값의 선형 대응은 실측치가 아니다. 모터의 위치 모드는 기존 SIL의 범위와 새 관절별 범위를 모두 만족해야 한다.
- 이동부는 기존 옴니휠 역기구학으로 얻은 명령을 평면 속도 구동기로 환산한다. 바퀴 회전은 별도로 표시하며 피드백은 측정한 베이스 속도에서 환산한다. 기존 CAD와 바닥 기준의 약 20.7 mm 차이 때문에 바퀴 중심 높이를 명목 반지름으로 놓았다. 롤러의 마찰·미끄럼과 전복은 검증하지 않는다.
- 기존 시각 메시와 충돌용 단순 형상을 구분한다. 교차 자세의 접촉을 검출하는 시험이 포함된다. 실시간 경로 회피 및 안전 정지 거리 검증은 별도 작업이다.

### 판정 방법

기준 물체는 테이블에 놓인 30 × 30 × 60 mm 강체 블록이다. 왼손을 미리 정렬하고 개구폭 목표를 44 mm에서 26 mm로 줄인다. 리프트에 60 mm 상승 명령을 주고 어깨를 0.16 rad 돌린 뒤 내려놓고 연다. 블록에는 중력과 접촉력이 작용하며 고정 제약이나 위치 덮어쓰기를 사용하지 않는다. 식별·접근이나 학습 정책을 포함하지 않는다.

이송 성공은 유지 구간 2.70~3.80초의 모든 20 ms 표본에서 양쪽 패드가 닿고, 물체가 상판에서 떨어져 45 mm를 초과해 올라가며, 마지막에 패드에서 분리된 채 상판에 놓이고 옆으로 50~75 mm 이동했을 때로 정했다. 대조 시험은 그리퍼를 44 mm로 열어 둔 채 같은 경로를 실행한다. 손가락을 열었을 때의 이동과 상승은 각각 0.5 mm 미만이어야 한다.

질량 40 g과 150 g, 패드 마찰계수 0.1, 0.3, 1.0을 조합한 여섯 조건은 각각 결정론적 시험 한 번이다. 150 g·0.1에서는 양쪽 패드가 닿아도 물체가 미끄러져 이송에 실패했다. 이 결과를 실제 적재 한계나 성공 확률로 해석하지 않는다.

### 모델 근거와 권리

- [SO-101 원본](https://github.com/TheRobotStudio/SO-ARM100)과 [Aloha Mini 원본](https://github.com/liyiteng/AlohaMini)의 Apache-2.0 시각 자료는 기존 저장소에서 축약한 메시를 OBJ로 다시 변환했다. 자세한 버전은 저장소의 `tools/diagnostics/s2_viewer/README.md`와 모델 묶음의 `MESH_SOURCES.md`에 있다.
- [ParaFlex 시뮬레이션](https://github.com/FrederikHasecke/paraflex-gripper/tree/1f6a93697720b8a239140b998c061faa5455a0cc/simulation)에서 공개한 기구 치수와 추정 질량을 참고했다.
- [SO-101 팔꿈치 롤 조립 CAD](https://github.com/rabhishek100/so101-6dof-and-extended-versions/tree/4431247328acc333ab40fc4b202ffda1646660d0)의 축을 사용했다. 팔꿈치 롤의 수치적 제한 시정수는 2 ms다. 이 수치는 시뮬레이션 설정이다.

조립 후에는 비구동으로 관절축 부호와 한계, 손목 결합 오프셋, 실제 개구폭, 패드 변형과 마찰, 승강부의 보정값을 측정한다. 계측 후 모델을 갱신하고 저속·단축 시험을 따로 통과해야 실기와 시뮬레이션의 차이를 비교할 수 있다.
