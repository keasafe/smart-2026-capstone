# smart — FabGuard 듀얼암 휴머노이드 모션 플래닝

**2026 캡스톤디자인 경진대회 · 최우수상 (2026-06-08)**

| 항목 | 내용 |
|---|---|
| 대회 | 2026 캡스톤디자인 경진대회 (주최: 확인 필요) |
| 기간 | 2026-01 ~ 2026-06 |
| 결과 | 최우수상 (2026-06-08) |
| 팀 / 작품 | 팀 SMART · **FabGuard**: 반도체 장비 유지보수용 VLA 로봇 |
| 이 저장소 | 로봇 "smart"의 URDF, MoveIt 2 설정, MoveGroup 구동 스크립트 (domon 담당 부분) |

한 줄 요약: 바퀴형 듀얼암 휴머노이드 smart를 URDF로 정리하고, MoveIt 2에서 7자유도 팔 두 개와 승강 몸통을 계획·구동하는 설정과 코드다.

---

## 1. 로봇 구성

| 부위 | 구성 (최종본 `src/smart`) |
|---|---|
| 베이스 | 차동구동 2륜 (`left_joint`, `right_joint`, continuous) + 2D 라이다 `lidar_link` (고정, CAD 부품명 YDLIDAR X4) |
| 몸통 | 승강축 `spine_joint` (prismatic, 0 ~ 0.25 m) |
| 머리 | `head_joint` (±60°) + Intel RealSense D435i `D435i_link` (고정) + 광학 프레임 `D435i_optical_link` |
| 팔 | 7자유도 × 2: `shoulder_joint1·2`, `elbow_joint`, `arm_joint`, `wrist_joint1·2·3` (L/R), 끝점 `L_end_link`, `R_end_link`. 그리퍼는 대회 이후에 붙여서 이 저장소에는 없음 |
| 전체 | 링크 24개, 관절 23개 (구동 18개) |
| MoveIt 그룹 | `dual_arm` (spine + 양팔 14축), `left_arm` (7축), `right_arm` (7축), `head_group` |
| IK / 플래너 | KDL (`kdl_kinematics_plugin`) / OMPL `RRTConnect` |
| 제어 | ros2_control `mock_components/GenericSystem` + JointTrajectoryController 4개 (`dual_arm`, `left_arm`, `right_arm`, `head_group`) + `joint_state_broadcaster` |
| 시뮬레이션 | Gazebo(gz-sim)용 `robot.sdf`, `world/depot.sdf` (모델 표시용) |

**내 역할 (domon): 모션 플래닝**

- SolidWorks에서 뽑은 URDF를 ROS 2 패키지로 정리하고 손으로 고침: 관절 type과 한계, 카메라 고정, 광학 프레임 추가
- MoveIt Setup Assistant 설정: 플래닝 그룹, 컨트롤러, 충돌 행렬, 센서
- MoveGroup 액션으로 목표 자세 이동, `/compute_cartesian_path`로 직선 이동, 플래닝 씬에 장애물 넣기, 컨트롤러 전환

비전, FabGuard 앱, 주행, 하드웨어 드라이버는 팀원 담당이라 여기에 넣지 않았다.

---

## 2. 폴더 구조

| 경로 | 내용 |
|---|---|
| `src/smart/` | 최종 URDF 패키지 (ament_python): `urdf/smart.urdf`, `urdf/robot.sdf`, 메시, `launch.py` (RViz 표시), `gz_simulator_launch.py` |
| `src/smart_moveit_config/` | 최종 MoveIt 2 설정 (`smart.srdf`, `kinematics.yaml`, 컨트롤러, `demo.launch.py` 등) |
| `scripts/ik_solver.py` | 좌표 입력 → 팔 자동 선택 → 자세 목표로 MoveGroup 이동 → 끝점 기준 직선 이동 |
| `scripts/ik_solver_node.py` | 위와 같고, 첫 직선 이동 뒤 직선 이동 5개를 더 실행 (집기 동작 시퀀스, 끝점 기준 z+, x−, z−, y+, y−) |
| `scripts/angle_solver.py` | `dual_arm` 관절공간 목표 (spine [m] + 양팔 각도 [deg]) |
| `scripts/collis.py` | `/planning_scene`에 박스 장애물(0.4 × 0.3 × 0.7 m) 하나 추가 |
| `history/` | 이전 버전 17개 (`COLCON_IGNORE` 있어서 빌드에서 빠짐) |
| `docs/SOURCES.md` | 파일별 출처, 소유, 날짜, 중복 목록, 뺀 것 |
| `docs/tf_frames_2026-05-29.gv` | 05-29 TF 트리 (`view_frames` 출력, Graphviz) |

---

## 3. 버전 계보

| 날짜 | 버전 | 변화 |
|---|---|---|
| 03-13 | `history/2026-03-13_trams` | 첫 로봇 trams: 고정 베이스에 6자유도 팔 두 개 + 머리 + D435i. MoveIt 그룹 4개, KDL |
| 03-26 | `history/2026-03-26_linear` | prismatic 관절 1개(0 ~ 0.3 m)로 MoveIt 직동축 테스트 (몸통 승강축 준비) |
| 04-08 | `history/2026-04-08_ik_solver_realtime_servo` | MoveGroup으로 다가간 뒤 MoveIt Servo로 `/vision/target_pose`를 따라가는 실험 |
| 05-17 ~ 05-31 | 아래 표 | smart 본체: 베이스 + 몸통 + 7자유도 팔 |
| **05-31** | **`src/`** | **최종본 `smart_LLLLLLLAst`** |

### 5월 스냅샷 몰아치기 — 날마다 바뀐 것

대회 직전 2주 동안 거의 매일 SolidWorks에서 다시 뽑고 MoveIt 설정을 다시 만들면서 zip으로 저장했다. 폴더 이름은 원래 zip 이름을 로마자로 옮긴 것이다. 원래 이름은 `docs/SOURCES.md`에 있다.

| 날짜·시각 | 폴더 (원래 이름) | 바뀐 것 |
|---|---|---|
| 05-17 23:00 | `chuk-chuga` (축 추가버전) | 첫 smart. 베이스, 승강축, 7자유도 팔 추가. 라이다 링크 철자 오류 `ridar_link`, `L_wrist_joint2` effort/velocity 0. 첫 `ik_solver.py`, `angle_solver.py` |
| 05-18 16:28 | `chapchu` (챱츄) | `ridar` → `lidar`. 승강축 범위 0 ~ +0.25 m. 팔·머리 관절을 모두 continuous로 바꿔 한계 없이 시험 |
| 05-18 17:40 | `jeongsin-charyeo1` (정신차려1) | 챱츄 + `sensors_3d.yaml` (Octomap). SRDF에 `default` 자세 (spine 0.125) |
| 05-27 18:40 | `jjinjjinmak` (찐찐막) | 관절을 다시 revolute로 돌려 한계 적용, `L_wrist_joint2` 값 고침. 메시 다시 뽑음 |
| 05-27 20:31 | `jjinjjinmak-last` (찐찐막_라스트) | D435i 링크·관절을 빼고 머리 메시에 합침 |
| 05-27 22:22 | `smart_last_last` | D435i를 다시 따로 뺐지만 `D435i_joint`가 한계 없는 continuous. 나머지는 찐찐막과 거의 같음 |
| 05-28 20:37 | `0529_teammate-uploaded` (0529, 팀원 업로드 사본) | D435i 고정 + 광학 프레임. 팔 한계를 좁힘 (shoulder1 −120° ~ 20°, 대부분 ±50°, 손목 2·3 ±40°). 승강축 원점 올림, 범위 −0.1 ~ 0.12. IK를 pick_ik로 시험 |
| 05-29 19:17 | `ik_solver_task` | 카르테시안 직선 이동 단독 시제품 |
| 05-30 17:39 / 18:24 | `smart_lidar`, `smart_lidar_prt` | 주행용 베이스만 (차동구동 + 라이다) |
| 05-30 17:54 | `jeongsin-charim` (정신차림) | 손목 메시가 바뀐 새 export. 팔 한계와 광학 프레임은 0529와 같음. 승강축 0 ~ 0.25 m, IK는 KDL |
| 05-30 20:06 | `ik_solver` | 자세 이동 + 직선 이동을 합친 `ik_solver.py` |
| 05-30 20:16 | `smart_sw-export` | 최종 메시를 만든 SolidWorks 원본 URDF. `src` URDF와 비교하면 손으로 고친 부분이 보임 |
| **05-31 05:42** | **`src/` (smart_LLLLLLLAst)** | 새 메시 적용. shoulder1 위쪽 한계 20° → 40°. **승강축을 `left_arm`·`right_arm` 그룹과 컨트롤러에서 빼서** 한 팔 그룹을 순수 7자유도로 만듦 (승강축은 `dual_arm`에만 남김) |
| 05-31 17:14 | `smart_moveit_config_pm` | Setup Assistant로 다시 만든 설정: `dual_arm`의 IK 항목 삭제, `head_group`에 광학 관절 추가, 충돌 행렬 다시 계산 |

IK 플러그인은 대회 기간 내내 KDL이었다 (0529 사본만 pick_ik 시험). TRAC-IK는 대회 이후(2026-08~) 작업에서 썼고, 이 저장소에는 없다.

---

## 4. 실행 방법

ROS 2 Humble 또는 Jazzy, MoveIt 2에서 썼다. `angle_solver.py` 주석과 팀 Jetson 설치 메모는 Humble 기준이고, Gazebo 런치는 gz-sim(Harmonic 계열) 템플릿이다.

```bash
source /opt/ros/humble/setup.bash        # 또는 jazzy
cd smart-2026-capstone                   # 저장소 루트를 그대로 워크스페이스로 씀
rosdep install --from-paths src --ignore-src -r -y
colcon build                             # src/의 smart, smart_moveit_config만 빌드됨
source install/setup.bash

ros2 launch smart launch.py                       # URDF + joint_state_publisher_gui + RViz
ros2 launch smart_moveit_config demo.launch.py    # MoveIt 데모 (mock 하드웨어)
```

MoveIt 데모를 띄운 뒤 다른 터미널에서:

```bash
python3 scripts/collis.py        # 장애물 박스를 플래닝 씬에 추가
python3 scripts/angle_solver.py  # dual_arm_controller만 켜고 관절공간 자세로 이동
python3 scripts/ik_solver.py     # x, y, z [m] 입력. x ≥ 0 이면 왼팔, 아니면 오른팔
```

- `ik_solver.py`: 고른 팔의 컨트롤러만 켠다 (`/controller_manager/switch_controller`). 끝점 자세를 rpy(−90°, 0, 0)로 고정하고 1 cm 박스와 0.05 rad 허용오차로 목표를 보낸다. 성공하면 끝점 기준 −z로 0.10 m 직선 이동한다. 축, 방향, 거리는 파일 위쪽의 `LINEAR_*` 상수로 바꾼다. 경로가 일부만 풀려도 5% 이상이면 실행한다.
- 세 팔 컨트롤러(`dual`, `left`, `right`)가 같은 관절을 공유해서 동시에 켤 수 없다. 그래서 스크립트가 직접 컨트롤러를 바꾼다.
- 이전 버전을 실행하려면 `history/<버전>/` 안의 패키지를 다른 워크스페이스의 `src/`에 복사해서 빌드한다. 패키지 이름이 모두 `smart`라서 한 번에 하나씩만 쓸 수 있다.

---

## 5. 알려진 문제·빠진 것

**설정과 URDF의 일치 여부**

- `src/` 설정과 URDF는 맞는다: 관절 이름, `$(find smart)`, `exec_depend smart` 모두 확인함.
- 바퀴 관절은 ros2_control에 없고, SRDF가 `world → base_link`를 고정한다. 그래서 MoveIt 데모에서 베이스는 움직이지 않는다.
- `dual_arm`은 끝점이 두 개인 그룹이라 KDL IK가 풀지 못한다. 관절공간 목표(`angle_solver.py`)에만 쓴다. 05-31 오후 설정에서는 이 IK 항목을 지웠다.
- `0529` 사본: URDF에서 `D435i_joint`를 fixed로 바꿨지만 `smart.ros2_control.xacro`에는 아직 들어 있다. pick_ik 패키지도 따로 필요하다.
- `smart_last_last`: `D435i_joint`가 한계 없는 continuous다.
- `smart_lidar_prt`: `resource/`와 파이썬 패키지 폴더가 없어 빌드되지 않는다.

**패키지와 런치**

- `smart/launch/launch.py`가 찾는 `rviz/view.rviz`가 없다. RViz는 기본 설정으로 뜬다.
- `gz_simulator_launch.py`: `robot.sdf`에 차동구동·ros2_control 플러그인이 없어서 Gazebo에서는 모델이 보이기만 한다. `urdf_file` 기본값 `assembly_robot.urdf`는 없는 파일이지만 쓰이지 않는다.
- `smart/package.xml`, `setup.py`의 maintainer와 description은 URDF→ROS 2 변환 템플릿 기본값 그대로다. URDF 머리 주석의 이메일은 SolidWorks 변환기 기본 문구다.
- 충돌 메시가 시각 메시와 같은 고해상도 STL이라 충돌 검사가 느릴 수 있다 (손목 링크3 1.4 MB).
- URDF의 effort·velocity는 1로 둔 값이다. `joint_limits.yaml`은 5 rad/s, 기본 스케일은 0.1이고, 스크립트는 스케일 1.0으로 요청한다.

**스크립트**

- 절대경로나 IP는 없다.
- 박스 위치·크기(`collis.py`), 준비 자세(`angle_solver.py`), 직선 이동 순서·거리(`ik_solver_node.py`)는 코드에 고정돼 있다.

**이 저장소에 없는 것**

- 실제 대회 통합 코드 (비전, FabGuard 앱, 주행, 실기 드라이버): 팀원 담당
- 그리퍼, 대회 이후 수정분 (카메라 TF 프레임, Gazebo ros2_control, TRAC-IK)
- SolidWorks 원본
