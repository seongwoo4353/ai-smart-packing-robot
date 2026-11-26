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
- 티칭 팬던트 사용자 좌표계 원점 = 물건 중심. 팬던트 없이 `--center X Y Z`(base mm)도 가능
- 결과: `data/images/<이름>/<시각>/color_000.png`, `depth_000.png`, `meta.json`
- 주의: TCP가 중심에서 약 `radius - 177` mm(기본 약 190 mm)까지 다가간다. 큰 물건은 `--radius`를 늘린다. 처음에는 `--dry-run`으로 확인한다
