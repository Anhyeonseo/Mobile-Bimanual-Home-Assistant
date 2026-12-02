# 수납장 주행 SLAM 지도

발표 시각화용으로 보관한 지도 자료다. 폴더 구조는 [수납장 주행 설정](../../config/home_assistant/cabinet_navigation.json)의 `files` 경로와 같아서, 이 폴더를 지도 보관 위치로 지정하면 같은 파일을 읽는다. 아래 4개 파일의 SHA-256은 설정 값과 일치한다.

| 파일 | 내용 | 원본 |
|---|---|---|
| `s4-navigation-20261114/map/occupancy.json` | LDS-01 점유 지도 | 11월 13일 라이다 지도 `s4-room-mapping-20261113-lidar-final-v1` |
| `s4-navigation-20261114/map/visibility.json` | 지도 칸별 관측 여부 | `s4-obstacle-trial-20261115` |
| `s4-room-mapping-20261113-ray-depth-v1/ray-evidence.npz` | RGB-D 깊이 레이 기반 높이별 복셀 | 11월 13일 깊이 지도 |
| `s4-lift-width-20261114/movement-area.npz` | 차체·리프트 폭을 반영한 이동 가능 영역 | 11월 14일 리프트 폭 측정 |
| `s4-room-mapping-20261113-lidar-final-v1/localization.pgm`, `.yaml` | Nav2 위치 추정용 지도 이미지 (5 cm/칸) | 11월 13일 라이다 지도 |
| `s4-room-mapping-20261113-lidar-final-v1/slam-poses.json` | 지도 생성 중 SLAM 자세 궤적 | 11월 13일 라이다 지도 |

수납장 관측점(view 28)과 상판 기준점은 설정 파일의 `view_xy_yaw`, `support_anchor_xy_m`에 있다.
