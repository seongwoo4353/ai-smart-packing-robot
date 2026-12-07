# MuJoCo 손목 RealSense 장착 위치

- 파트: 제어
- 작업자: ysm0066
- 일시: 2026-12-01 08:58
- 사용 AI: Codex

## 목표
팀의 Gazebo 화면 네 장과 그 화면에 사용한 M0609 모델을 기준으로 MuJoCo의 손목 카메라 장착 모습을 맞춘다.

## 한 일
- 단순 상자로 표현했던 카메라 외형을 Gazebo D435 메시로 교체하고 장착 브래킷을 추가했다. 두 부품은 시각화 전용이다.
- Gazebo의 link_6 기준 브래킷과 본체 메시 원점, RGB 광학 중심을 각각 적용했다. 기존 광학 중심은 Gazebo 값과 0.001 mm 이내로 일치했다.
- MuJoCo에서 홈과 시연 시작 관절각으로 각각 RGB 및 깊이를 렌더링했다. 두 자세에서 Gazebo 센서의 로컬 변환을 손목에 적용한 결과와 MuJoCo 카메라의 위치 및 세 축이 일치했다. 장면 분할 영상에서 카메라 본체와 브래킷이 차지한 픽셀은 모두 0이었다.
- 같은 물체 배치에서 320×240 화면의 오레오 도형은 홈에서 1,690픽셀, 시연 시작 자세에서 10,293픽셀이었다. 도형이 화면에 보인다는 측정이며 ACT의 인식률은 측정하지 않았다.

## 결정한 것
Gazebo SDF의 장착 좌표를 기준으로 삼았다. 실제 장비와의 차이는 동일 자세의 실물 영상으로 확인한다.

## 산출물
- `ws/src/cobot2_sim/cobot2_sim/environment.py`와 `ws/src/cobot2_sim/assets/{d435_visual.stl,mount_bracket.stl}`
- [홈에서 장착부 확대](자료/2026-12-01_RealSense/home_mount.png), [홈에서 본 손목 영상](자료/2026-12-01_RealSense/home_wrist.png), [시연 시작 자세에서 본 손목 영상](자료/2026-12-01_RealSense/demostart_wrist.png)

## 참고 자료
- `ws/src/cobot2_gazebo/models/m0609_rg2.sdf`와 사용자가 제공한 Gazebo 스크린샷 네 장
- 저장소에 포함된 `realsense2_description/meshes/d435.dae`를 STL로 변환하면서 고밀도 부분의 면 수를 줄였다. `m0609_rg2_bringup/meshes/mount_bracket.stl`은 그대로 복사했다. 두 자산의 개별 라이선스는 이번 작업에서 확인하지 않았다.

## 다른 파트 영향
없음.

## 미해결 · 질문
실물 D435i 장착 오차와 ACT의 실제 집기 성능은 미검증이다.

## 다음 할 일
시연 시작 자세에서 같은 물체 배치로 찍은 실물 손목 RGB와 모의 영상에서 손끝과 물체의 픽셀 위치를 비교한다.
