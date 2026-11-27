# ws/src/test: 테스트 스크립트 (ROS 패키지 아님)

`COLCON_IGNORE`가 있어서 `colcon build`가 이 폴더를 건너뛴다. `python3`로 바로 실행한다.

## 공통 준비

```bash
source /opt/ros/humble/setup.bash          # 설치된 ROS 2 배포판 이름에 맞게
source ~/cobot2_ws/install/setup.bash      # DR_init, DSR_ROBOT2 (doosan-robot2)
# 로봇 bringup (실제 로봇), RealSense 노드 (/camera/color/image_raw, /camera/aligned_depth_to_color/image_raw)
```

- `common/`: `realsense.py`(ImgNode), `onrobot.py`(RG2), `T_gripper2camera.npy`(2026-11-24 보정), `geometry.py`(좌표 변환)
  - 원본: `~/corecode/Calibration_Tutorial/`

## 무게측정 → 온톨로지 `weight_g`

```bash
cd ws/src/test/무게측정
python3 weight_measure.py                     # 이름 입력 → 카메라 창 클릭 → y → 3회 측정
python3 weight_measure.py --repeat 5 --samples 30
```
- 결과: `data/ontology/items/<이름>.json` (`weight_g` + `weight_measure`, 다른 필드는 유지)
- 무게 = 같은 자세(JREADY)에서 빈 그리퍼 / 든 상태의 `get_tool_force` Z 차이 ÷ g. 오차가 수십 g일 수 있음
- 집는 높이는 `PICK_Z_OFFSET`(기본 25 mm, verify.py 값)으로 조정

## 다각도촬영 → 학습 이미지

```bash
cd ws/src/test/다각도촬영
python3 multiview_capture.py --name 우유 --user-coord 101 --dry-run    # 자세 · 장수만 확인
python3 multiview_capture.py --name 우유 --user-coord 101              # 기본 17장 (위 1 + 60° 8 + 40° 8)
python3 multiview_capture.py --name 우유 --user-coord 101 --shots 25   # 장수 지정
```
- 이 터미널에서 source 를 안 했으면 `~/cobot2_ws/install/setup.bash`를 자동으로 source 하고 다시 실행한다 (경로는 `COBOT2_WS_SETUP` 환경변수로 바꿈). 이름 · 장수를 안 주면 실행할 때 묻는다
- 실행하면 먼저 준비 점검(`preflight.py`)을 한다: ROS 2 · 두산 환경 → 로봇 연결 → RealSense → 촬영 위치. 단계마다 y/n으로 넘어가고, 실패하면 고치는 방법을 보여준 뒤 y = 다시 점검, n = 종료. `--yes`면 묻지 않는다
- 티칭 팬던트 사용자 좌표계 원점 = 물건 중심. 팬던트 없이 `--center X Y Z`(base mm)도 가능
- 결과: `data/images/<이름>/<시각>/color_000.png`, `depth_000.png`, `meta.json`
- 주의: TCP가 중심에서 약 `radius - 177` mm(기본 약 190 mm)까지 다가간다. 큰 물건은 `--radius`를 늘린다. 처음에는 `--dry-run`으로 확인한다

## 다각도영상 → 학습 영상 (컬러 + 깊이 + 프레임별 자세)

```bash
cd ws/src/test/다각도촬영
python3 multiview_video.py                                   # 이름 · 한 바퀴 시간을 물어봄
python3 multiview_video.py --name 우유 --dry-run              # 링 경로 계획만 (역기구학 때문에 로봇 연결 필요)
python3 multiview_video.py --name 우유 --user-coord 101 --ring-sec 40 --fps 15
```
- 고도(기본 60° · 40°)마다 물건 중심을 바라보며 원을 한 바퀴 돌며 녹화. 링 사이 이동은 녹화 안 함, 링마다 방향을 번갈아 돈다
- 준비 점검은 사진과 같고 관절값 토픽(`/dsr01/joint_states`) 점검이 하나 더 있다 (1/5 ~ 5/5, 단계마다 y/n)
- 결과: `data/videos/<이름>/<시각>/ring_00_el60.mp4`, `ring_00_el60_depth/000000.png`(16bit mm, 영상 프레임과 같은 번호), `meta.json`(프레임별 시각 · 관절값 · posx · base2camera)
- 용량: 기본 10 fps × 30 초 × 2 링 = 600 프레임, 깊이 png 때문에 수백 MB
