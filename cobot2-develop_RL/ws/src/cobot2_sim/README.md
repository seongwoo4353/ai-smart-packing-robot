# M0609 · RG2 포장 MuJoCo 환경

모방학습 모델을 연결하기 위한 독립 Python 환경이다. ROS 2나 실물 로봇에는 명령을 보내지 않는다.

## 현재 들어 있는 것

- M0609 6관절과 RG2 1개 구동 관절·5개 종속 관절. 이전 Xacro 점검의 URDF/MJCF를 이 패키지 `assets/`에 복사해 경로 의존성을 없앴다.
- 작업대와 1호·2호·2-1호 상자. 계획 팀의 DB 내보내기 파일 `ws/src/packing_planner/config/mongo_seed.json`에서 선택된 상자의 내경과 BASE 기준 바닥 꼭짓점 4개를 읽는다. 상자 원점과 회전각은 `packing_planner.box_frame`과 일치한다.
- 물건 7종의 DB 치수를 읽을 수 있다. **기본 장면에는 오레오(P002) 한 개만** 작업대 실측 10번 홈 중심 `(426.49, -74.47) mm`에 놓는다. 다른 물건은 `--products`로 선택할 때만 장면에 들어간다.
- 손목 RGB + 같은 시점의 깊이 영상, 상자 위 고정 카메라, 관절·그리퍼·TCP 관측, 목표 인스턴스/상자 좌표, 6관절 + RG2 목표 명령, 초기화, 평가용 실제 물체 위치.

## 실행

저장소 최상위 폴더에서 사용자가 설치한 가상환경으로 실행한다. `colcon build`는 필요하지 않다.

### 3D 창에서 보기

**사용자 데스크톱의 터미널**에서 실행한다. 창을 닫거나 터미널에서 `Ctrl+C`를 누르면 종료된다. 마우스 드래그로 회전, 휠로 확대·축소, 스페이스로 일시정지할 수 있다.

```bash
PYTHONPATH=ws/src/cobot2_sim MUJOCO_GL=glfw \
  ~/cobot2_sim_venv/bin/python -m cobot2_sim.view
```

기본 뷰어는 홈 자세 `[0, 0, 90, 0, 90, 0]°`를 유지한다. `--probe`를 추가하면 6번 관절과 RG2가 조금 움직인다. `--products P004,P005,P006,P007`로 물건을 선택하면 다른 물건 장면도 볼 수 있다. 이 뷰어는 3D 장면을 보여 주는 용도다. 정책에 손목 RGB·깊이를 넣고 실행하는 경로는 아래 `cobot2_sim.run`이다. 화면 세션이 없는 SSH나 샌드박스 터미널에서는 창을 열 수 없다.

### 계획 팀용 혼합 적재

계획 파트가 주문에 맞는 상자를 선택한 뒤, 그 계획의 JSON을 `--plan`으로 전달한다. 뷰어·정책 실행기·배치 검사기는 `box_id`를 읽어 해당 상자 하나를 작업대의 DB 위치에 놓는다. 검사 결과 JSON의 `box_id`, `box_inner_mm`로 실제 사용된 상자와 내경을 확인할 수 있다. 정책 실행 결과의 `metrics.item_outside_box_mm`는 목표 물건 외곽이 각 축에서 내경을 넘어간 거리다.

| 상자 | 계획 box_id | 내경 길이 × 폭 × 높이 (mm) | 예제 |
|---|---|---|---|
| 1호 | B001 | 211 × 180 × 90 | [1호 배치](examples/b001_mixed.json) |
| 2호 | B002 | 260 × 170 × 150 | [2호 배치](examples/b002_mixed.json) |
| 2-1호 | B003 | 340 × 245 × 100 | [2-1호 배치](examples/b003_mixed.json) |

계획 없이 작업대를 열 때는 `--box B001`처럼 상자를 직접 고를 수 있다. 기본값은 오레오 시연에 사용한 B002다. 벽과 바닥 두께는 세 상자 모두 3 mm로 근사한다.

공유 ZIP을 풀었으면 `ws/`가 보이는 디렉터리에서 실행한다. 뷰어와 배치 검사는 Python 환경에 `mujoco==3.9.0`과 `numpy`가 있으면 사용할 수 있다.

```bash
export PYTHONPATH=ws/src/cobot2_sim
# 데스크톱에서 작업대의 7종 보기
MUJOCO_GL=glfw python -m cobot2_sim.view --products P001,P002,P003,P004,P005,P006,P007
# 주문 예제가 선택한 2-1호 상자와 혼합 배치 보기
MUJOCO_GL=glfw python -m cobot2_sim.view --plan ws/src/cobot2_sim/examples/b003_mixed.json
# 화면 없이 같은 배치를 2초 동안 가라앉힌 결과를 JSON으로 출력
python -m cobot2_sim.check_plan --plan ws/src/cobot2_sim/examples/b003_mixed.json --seconds 2
```

| ID | 포장 | 충돌 형상 · 크기(mm) |
|---|---|---|
| P001 | 아몬드 빼빼로 | 직육면체 164 × 88 × 25 |
| P002 | 오레오 | 직육면체 222 × 52 × 52 |
| P003 | 아이셔츄 | 얇은 직육면체 126 × 31 × 12 |
| P004 | 다이제 | 원기둥 지름 70, 높이 106 |
| P005 | 초코송이 | 직육면체 123 × 86 × 35 |
| P006 | 초코비 | 정육각기둥 한 변 45, 높이 129 |
| P007 | 초코픽 | 원뿔대 윗지름 65, 아랫지름 약 39, 높이 121 |

- **작업대**에서 `--products P002,P003,P003`처럼 수량을 지정한다. 첫 아이셔츄의 ID는 `P003`, 두 번째는 `P003_2`다. `cobot2_sim.run --products P002,P003,P003 --target P003_2`로 두 번째 물건을 목표로 삼는다.
- **상자 안**에서 계획을 재현하려면 예제처럼 `box_id`와 `items`를 JSON으로 전달한다. 각 행의 `instance_id`는 고유해야 한다. `place_center_mm`는 선택된 상자의 내부 바닥 모서리 기준의 **물건 바닥 중심**이며 `yaw_in_box_deg`는 상자 기준 각도다. `tipped=true`이면 메시지의 `tip_axis`와 `placed_size_mm`를 함께 넣는다. 기울이는 방향 부호는 메시지에 없으므로 선택한 로컬 축의 양의 방향을 위로 둔다. 재계획은 기존 물건과 남은 물건의 최종 배치를 한 목록으로 합쳐 입력한다.
- `check_plan.evaluate(plan, seconds=2)`를 Python에서 호출해 같은 검사를 할 수 있다. `initial_penetrations_over_1mm`는 시작 순간 충돌 형상이 1 mm보다 깊이 겹친 쌍이다. `initial_outside_mm`와 `final_outside_mm`는 각 축에서 **충돌 형상 전체**가 상자 내경을 넘은 거리다. `center_xy_shift_mm`와 `center_z_shift_mm`는 시작부터 마지막 프레임까지의 수평 이동량과 부호 있는 높이 변화다. 상자와 맞닿은 면에는 접촉 해석 때문에 1 mm 미만의 침투가 생길 수 있다.
- 배치 검사는 모든 물건을 지정한 자세에 놓고 중력을 적용한다. 로봇의 순차 집기·놓기, 그리퍼 진입 여유, 실제 적재 성공률은 별도 검증 대상이다. 물건 질량은 계획의 양수 `weight_g`를 사용하고 생략 또는 0이면 100 g이다. 마찰은 공통 근삿값이며 아이셔츄 포장은 강체다. 초코비의 실측 외곽은 90 × 약 77.94 mm여서 DB의 93 × 77 mm와 차이가 있다.
- 기존 오레오 외 여섯 품목의 텍스처 원본 번호와 면 선택 좌표는 `tools/build_product_textures.py`에 있다. 가려진 끝면은 같은 포장 면으로 근사했다. 재생성에는 저장소의 인지 원본 사진, OpenCV, Pillow, NumPy와 `heif-thumbnailer`가 필요하다. 뷰어와 물리 검사는 완성된 에셋을 읽는다.

### 정책 실행과 RGB-D 기록

```bash
PYTHONPATH=ws/src/cobot2_sim MUJOCO_GL=egl \
  ~/cobot2_sim_venv/bin/python -m cobot2_sim.run --policy probe --steps 20 \
  --output /tmp/cobot2_probe_rollout.npz
```

`--policy hold`는 현재 자세를 유지하고, `probe`는 시뮬레이터에서 6번 관절과 RG2에 작은 명령을 보내 연결을 점검한다. 기본 장면과 목표는 오레오(P002)다. `--products P004,P005,P006,P007`과 `--target P006`으로 장면과 목표를 바꿀 수 있다. 출력 `.npz`는 `rgb`, `depth_m`, `joint_pos_rad`, `arm_joint_targets_rad`, `rg2_target_rad`, `time_s`를 담는다.

### 손목 RealSense 영상으로 오레오 인식하기

가상 손목 카메라 `wrist_rgbd`는 같은 시점의 RGB와 깊이를 제공한다. 여기서는 로봇을 시연 시작 자세에 고정하고 RGB 한 장을 저장한 뒤 인지 팀의 YOLO 분할 모델로 검사한다. 실제 RealSense나 ROS 연결 없이 실행할 수 있다.

**1. 손목 영상 저장.** ZIP을 푼 곳에서 시뮬레이션 가상환경을 활성화한다. PNG 변환에는 Pillow가 필요하다(`python -m pip install Pillow`).

```bash
export PYTHONPATH=ws/src/cobot2_sim
MUJOCO_GL=egl python -m cobot2_sim.run --policy hold --start demo \
  --products P002 --image-size 640 --steps 1 --output wrist_oreo.npz

python - <<'PY'
import numpy as np
from PIL import Image

with np.load("wrist_oreo.npz") as data:
    Image.fromarray(data["final_rgb"]).save("wrist_rgb.png")
    depth_m = data["final_depth_m"]
    gray = (255 * (1 - np.clip(depth_m / 1.0, 0, 1))).astype("uint8")
    Image.fromarray(gray).save("wrist_depth.png")
PY
```

`wrist_rgb.png`는 검출 입력이다. `wrist_depth.png`는 가까울수록 밝게 표시하고 1 m 이상은 검게 표시한 미리보기다. 거리 계산에는 `wrist_oreo.npz`의 `final_depth_m[v, u]`를 사용한다. RGB의 같은 행·열에 대응하며 단위는 m다. `--start home`으로 바꾸면 홈 자세의 시야도 확인할 수 있다.

**2. 저장한 RGB에서 물품 검출.** 인지 팀의 Ultralytics 환경에서 아래 명령을 실행한다. 공유 ZIP에는 시뮬레이션 에셋이 들어 있다. YOLO 실행에는 별도의 `train_v8/weights/best.pt`가 필요하다. 팀 저장소에서는 `history/history_인지/train_v8-*.zip`에 있으며 아래는 팀 설정의 설치 경로다. 본인 환경에 맞춰 실행 파일과 가중치 경로를 바꾼다.

```bash
~/.venvs/yolo/bin/yolo segment predict model="$HOME/yolo_models/v8/best.pt" \
  source=wrist_rgb.png device=cpu conf=0.25 project="$PWD/wrist_yolo" name=oreo
```

터미널의 `Results saved to` 경로를 열면 품목명·신뢰도·마스크가 그려진 이미지를 볼 수 있다. 같은 설정으로 시연 시작 자세에서 `OREO_original` 1개(0.94), 홈 자세에서 0개가 검출됐다. 각각 한 프레임의 결과이며 촬영 자세에 따라 보이는 포장 면과 가림 정도가 달라진다.

**3. 품목과 집기 위치 해석.** v8의 클래스는 `peppero_almond`, `OREO_original`, `jelly_red`, `pie`다. 현재 7종 장면에서는 빼빼로·오레오·아이셔츄가 각각 앞의 세 클래스에 대응한다. 여기서 검출을 확인한 품목은 오레오다. 다이제·초코송이·초코비·초코픽을 품목별로 식별하려면 해당 클래스 가중치가 필요하다.

현재 뷰어의 ACT 손목 미리보기에는 RGB가 표시된다. 위 명령은 저장된 한 장을 별도로 분석한다. 실시간 검출 표시와 BASE 기준 집기 좌표 출력에는 프레임별 연결이 추가로 필요하다. 좌표를 검증할 때는 마스크 안의 유효 깊이와 `camera_intrinsics_px`로 보이는 표면의 3D 점을 구하고, 같은 시점의 카메라 자세로 BASE 좌표에 옮긴다. 포장이 화면 끝에서 잘리면 마스크 중심도 치우칠 수 있다. 물체 중심을 추정한 뒤 `metrics()["item_center_base_m"]`와의 오차를 mm로 비교한다. 실행 결과의 `target_product_id`는 사용자가 지정한 목표 ID다.

### 오레오 ACT 체크포인트를 3D 창에서 실행

`모방학습/`의 ACT 체크포인트를 직접 사용한다. 실행하는 Python 환경에 `torch`, `lerobot==0.7.0`, `opencv-python`, `mujoco`가 필요하다. 기존 `cobot2_sim_venv`에서는 체크포인트 로딩을 확인했다. 새로운 환경에서 LeRobot을 설치할 때는 다음 명령을 사용한다.

```bash
~/cobot2_sim_venv/bin/python -m pip install 'lerobot==0.7.0'
```

데스크톱 터미널에서 `cd /home/rokey/ws_cobot2_pjt/cobot2`로 이동한 뒤 시작 자세를 골라 한 줄만 실행한다.

**시연 시작 자세** — 시연 관절각으로 초기화하고 오레오에 접근하는 시행.

```bash
PYTHONPATH=ws/src/cobot2_sim MUJOCO_GL=glfw ~/cobot2_sim_venv/bin/python -m cobot2_sim.run --policy act --viewer --start demo
```

**홈 자세** — 기본 시작 자세에서 ACT를 실행하는 시행.

```bash
PYTHONPATH=ws/src/cobot2_sim MUJOCO_GL=glfw ~/cobot2_sim_venv/bin/python -m cobot2_sim.run --policy act --viewer --start home
```

큰 화면에는 로봇과 작업대, 오른쪽 위에는 같은 제어 시점의 손목 RGB가 표시된다. 왼쪽 드래그는 회전, 오른쪽 드래그는 시점 이동, 휠은 확대·축소다. ACT 창은 패널을 접어 둔다. Tab은 왼쪽 패널, Shift+Tab은 오른쪽 패널을 여닫는다. 기본 실행 길이는 450 제어 단계다. CPU 추론 속도에 따라 실제 재생 시간은 달라진다. 시행이 끝나면 마지막 화면이 유지되며 창을 닫으면 종료된다. 관절 명령과 RGB-D를 저장하려면 명령 뒤에 `--output /tmp/oreo_act_rollout.npz`를 붙인다.

모델은 손목 RGB `3×240×320`과 `[TCP x/y/z(mm), sin(yaw), cos(yaw), RG2 폭(mm), 이전 쥐기 명령]`을 받는다. 저장된 전처리·후처리 통계를 그대로 적용하고, 10개 행동마다 다시 추론한다. 출력 TCP 목표는 한 제어 주기당 최대 4mm, yaw는 최대 2°로 제한해 MuJoCo 역기구학으로 관절 목표를 만든다. 쥐기 신호는 0.6 초과에서 닫고 0.3 미만에서 연다. 이 정책은 계획 목표 좌표를 입력받지 않으므로 저장된 오레오 시연의 상자 위 이동까지만 평가할 수 있다.

홈이 기본값이며 `--start demo`는 시연 관절각에서 바로 시작한다. 두 시작 자세로 실제 체크포인트를 각각 450단계 실행한 [비교 영상과 기록](../../../history/history_제어/2026-12-01_1017_MuJoCo-ACT-시작자세비교.md)을 참고한다.

## 학습 모델 연결 규약

`--policy my_package.my_adapter:create_policy --checkpoint /path/to/model`로 연결한다. `create_policy(checkpoint_path)`는 `act(observation)` 메서드가 있는 객체를 반환해야 한다. `my_package`가 `PYTHONPATH`에 있어야 한다.

`observation`의 주요 필드:

| 이름 | 형식/단위 |
|---|---|
| `rgb` | `uint8[H,W,3]`, 손목 카메라 |
| `depth_m` | `float32[H,W]`, 같은 카메라의 거리 m |
| `camera_intrinsics_px` | `[fx,fy,cx,cy]` 픽셀 |
| `joint_pos_rad`, `joint_vel_rad_s` | `float32[6]`, M0609 관절 |
| `gripper_joint_rad` | `float`, RG2 구동 관절 |
| `tcp_pos_base_m` | `float32[3]`, BASE 좌표 |
| `tcp_yaw_base_rad` | `float`, 도구 x축의 BASE 평면 방향 |
| `target_product_id`, `target_instance_id`, `box_id` | 품목, 개체, 상자 식별자 |
| `place_center_box_m`, `place_center_base_m` | `float32[3]`, 물건 **바닥 중심**의 목표 |
| `time_s` | 시뮬레이션 시간 |

`act` 반환값:

```python
{
    "arm_joint_targets_rad": six_joint_targets,  # 6개, 절대 관절 각도(rad)
    "rg2_target_rad": gripper_target,           # RG2 구동 관절 각도(rad)
}
```

모델이 TCP 이동량이나 그리퍼 폭(mm)을 출력한다면 이 규약으로 바꾸는 어댑터가 필요하다. 관절 제한과 명령 변화량 제한은 환경에서 검사한다. `set_goal(product_id, [x,y,z])`로 계획 목표를 상자 좌표계 **m** 단위로 지정한다. `reset({"P006": [base_x_m, base_y_m, yaw_rad]})`로 물건 시작 자세를 바꿀 수 있다. `metrics()`의 실제 물체 위치는 평가용이며 정책 관측에는 들어가지 않는다.

## 검증 범위와 남은 일

- 관절 명령, RG2 명령, 손목 RGB·깊이 렌더링, 세 상자의 좌표와 목표 변경까지 확인했다. 실제 집기·놓기 성공률은 아직 검증하지 않았다.
- P002는 DB 크기와 사용자 사진에서 추출한 여섯 면을 사용한다. 기본 배치는 한글 쿠키 그림 면이 위를 향한다. 사진과 면 방향은 `tools/build_oreo_texture.py`에 있으며, 이 파일을 실행하면 `assets/oreo_pack.{png,obj}`가 재생성된다. 다른 여섯 품목도 인지 파트의 사진을 사용한다. 물체 접촉 계수와 상자 벽 두께는 근삿값이다.
- 손목 카메라의 장착 위치·방향은 기존 Xacro의 `link_6 → camera_color_optical_frame` 변환을 사용한다. 시야각은 RealSense `fy≈606 px`와 `480 px` 높이에 맞춰 약 43.2°로 조정했다. 실제 장착·Hand-Eye 보정값과 주점 차이는 실물 촬영 자료로 확인해야 한다.
- 이 환경은 **학습 모델 실행·데이터 기록의 접점**이다. 모방학습 훈련기, 강화학습 보상·리셋 절차, 실물 안전 실행기는 아직 연결하지 않았다.

## 모델 메시 출처

`assets/m0609_collision_*.obj`는 로컬 `dsr_description2`의 M0609 Collada 충돌 메시를 OBJ로 변환했다. 원본 프로젝트의 Apache 2.0 라이선스 사본은 `assets/licenses/doosan_apache2.txt`에 있다. `assets/{base_link,outer_knuckle,inner_knuckle,inner_finger}.stl`은 로컬 `onrobot_rg_description`의 RG2 충돌 메시를 복사했다. 원본 프로젝트의 MIT 라이선스 사본은 `assets/licenses/onrobot_mit.txt`에 있다. 기존 Doosan 그리퍼 관련 NOTICE도 같은 폴더에 보관했다.

`assets/visual/`에는 저장소의 Gazebo 모델에서 가져온 M0609 white 시각 메시(DAE → OBJ, 노드 변환과 법선 적용)와 RG2 시각 STL이 있다. 렌더링용 메시와 물리 충돌 메시를 분리했다.
