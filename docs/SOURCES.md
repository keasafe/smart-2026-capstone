# SOURCES — 파일 출처

시간은 모두 KST. "수정 시각"은 파일(또는 zip 안 항목)의 최종 수정 시각이다.
출처 약어:

- **EXPO**: 공유 드라이브 폴더 `2025EXPO` (이름과 달리 2026 작업이 들어 있음)
- **개인**: domon 개인 Google Drive 루트
- **BK**: 개인 드라이브의 `ros2_ws.zip` 백업 (2026-07-05 업로드) 안의 `ros2_ws/src/`
- **로컬**: 개발 PC `~/ros2_ws/src/`

zip은 저장소에 넣지 않고 압축을 푼 내용만 넣었다. 모든 코드는 원본 그대로이고 수정하지 않았다.

## 포함한 것

| 저장소 경로 | 출처 | 소유 | 수정 시각 | 비고 |
|---|---|---|---|---|
| `src/smart/`, `src/smart_moveit_config/` | EXPO `smart_LLLLLLLAst.zip` (id `1ZlvyvFjkCfNCtebgB1VxtPlEdPU77dvk`) | domon | 2026-05-31 05:42 | 최종 버전. 같은 zip이 BK에도 있음 (바이트 동일) |
| `scripts/ik_solver.py` | BK `ik_solver.py` | domon | 2026-05-31 04:51 | 최신 단독 실행판 |
| `scripts/ik_solver_node.py` | BK `ik_solver_node.py` | domon | 2026-06-01 02:02 | `ik_solver.py`에 직선 이동 5단계 시퀀스를 더한 판 |
| `scripts/angle_solver.py` | BK `angle_solver.py` | domon | 2026-06-01 00:05 | 로컬에 있는 2026-09-27 판은 대회 이후 작업이라 넣지 않음 |
| `scripts/collis.py` | 로컬 `~/ros2_ws/src/collis.py` | domon | 2026-05-31 17:33 | EXPO `collis.zip` (`1kBr5lpIXRZUg-Zlp8p6iiTtSISd4w6kv`), BK `collis.py`와 바이트 동일 |
| `history/2026-03-13_trams/` | EXPO `2026smart/trams` (`1AO0Cpk0X5vEU1ylDY-e8TRZIHpIryZLJ`) + `2026smart/trams_moveit_config` (`1gNqnnPQBetgQVRd_YMjMMKF7oKNXpB9L`) | domon | 2026-03-13 17:00 | BK 쪽 `trams`는 넣지 않음 (아래 참고) |
| `history/2026-03-26_linear/` | BK `linear/`, `linear_moveit_config/` | domon | 2026-03-26 18:29 | prismatic 관절 1개짜리 테스트 |
| `history/2026-04-08_ik_solver_realtime_servo/` | BK `ik_solver_realtime_servo.py` | domon | 2026-04-08 20:50 | MoveGroup 접근 후 MoveIt Servo로 미세 접근하는 실험 |
| `history/2026-05-17_chuk-chuga/` | EXPO `축 추가버전.zip` (`196aEWQPqRFJwyY5VqMhOyLXW-vJJbGmc`) | domon | 2026-05-17 23:00 | `ik_solver.py`, `angle_solver.py` 첫 판 포함 |
| `history/2026-05-18_chapchu/` | EXPO `챱츄.zip` (`1U9Xc853MpdbNrkRodyZrVglouSrjdfI7`) | domon | 2026-05-18 16:28 | |
| `history/2026-05-18_jeongsin-charyeo1/` | EXPO `정신차려1.zip` (`1waGZ4BSJyw-AN-Ch7DLxOR9uRkt7LnMC`) | domon | 2026-05-18 17:40 | |
| `history/2026-05-27_jjinjjinmak/` | EXPO `찐찐막.zip` (`1Of3Ukm35lY39sau-LxEKAI9hFg8idrsl`) | domon | 2026-05-27 18:40 | |
| `history/2026-05-27_jjinjjinmak-last/` | EXPO `찐찐막_라스트.zip` (`1AoR6WjBn71IoyJewdHQ-GAwcqI2ALQVs`) | domon | 2026-05-27 20:31 | |
| `history/2026-05-27_smart_last_last/` | EXPO `smart_last_last.zip` (`1nddRh_BBetMZJ6DCRk6D5f6O6yewc-S2`) | domon | 2026-05-27 22:22 | |
| `history/2026-05-29_0529_teammate-uploaded/` | EXPO `2026smart/0529.zip` (`1nxFQkl3r-nDLkeXEDtNdgFdvD_b0ebWt`) | **teammate-uploaded copy** (domon 작업, 팀원이 업로드) | 내용 2026-05-28 20:37, 업로드 2026-05-29 21:38 | 관절 한계 조정, pick_ik 시험판 |
| `history/2026-05-29_ik_solver_task/` | BK `ik_solver_task.py` | domon | 2026-05-29 19:17 | 카르테시안 직선 이동 단독 시제품. 05-30에 `ik_solver.py`로 합쳐짐 |
| `history/2026-05-30_ik_solver/` | EXPO `ik_solver.zip` (`1catX3G3sReDeWBTH6-mF4achuP_y0Ypb`) | domon | 2026-05-30 20:06 | `scripts/ik_solver.py` 바로 앞 판 |
| `history/2026-05-30_jeongsin-charim/` | EXPO `정신차림.zip` (`1DV1PAsnHcttdG3LuOH0dL2rgK4E7yRYD`) | domon | 2026-05-30 17:54 | |
| `history/2026-05-30_smart_lidar/` | EXPO `smart_lidar.zip` (`1uEcHzNsiBg7vFKxk7jYifpFgB3pyOe76`) | domon | 2026-05-30 17:39 | 베이스만 있음 (차동구동 + 라이다) |
| `history/2026-05-30_smart_lidar_prt/` | EXPO `smart_lidar_prt.zip` (`1gUXLjcTmW6zKjgIZa2YofJhncX7r-LfK`) | domon | 2026-05-30 18:24 | 베이스 메시 변형판. `resource/`와 파이썬 패키지 폴더가 없어 빌드 안 됨 |
| `history/2026-05-30_smart_sw-export/` | 개인 `smart(파트손).zip` (`1IYTvjv5kgVh2MXyWZIa7_6HK5B62dkAq`, 업로드 2026-07-07) | domon | 2026-05-30 20:16 | 최종 로봇의 SolidWorks→URDF 원본 출력. `urdf/smart.urdf`, `urdf/smart.csv`, `config/joint_names_smart.yaml`만 넣음. 메시 23개는 `src/smart/meshes/visual/`과 바이트 동일해서 뺐음. `export.log`와 ROS 1(catkin) 기본 파일도 뺐음 |
| `history/2026-05-31_smart_moveit_config_pm/` | BK `smart_moveit_config/` | domon | 2026-05-31 17:14 | 최종 버전 이후 Setup Assistant로 다시 만든 설정. `launch/rviz_launch.py`(2026-07-04, 대회 이후)는 뺐음. 같은 상태가 BK `backup.zip`(07-02)에도 있음 |
| `docs/tf_frames_2026-05-29.gv` | BK `frames_2026-05-29_17.06.27.gv` | domon | 2026-05-29 17:06 | `view_frames`로 뽑은 TF 트리(Graphviz). 같은 내용의 PDF는 넣지 않음 |

## 바이트 동일한 중복 (하나만 넣음)

| 넣은 것 | 같은 내용의 다른 사본 |
|---|---|
| EXPO `축 추가버전.zip` | 개인 `축 추가버전.zip` (`1U0YgQIBKEgSWUFyXFI3SFBAcKHAfyHWn`), md5 `7998eb5b…` |
| EXPO `smart_LLLLLLLAst.zip` | BK `smart_LLLLLLLAst.zip` (md5 `07fd5f8b…`) |
| EXPO `smart_last_last.zip` | BK `smart_last_last.zip` (`0fad449d…`) |
| EXPO `찐찐막.zip` / `찐찐막_라스트.zip` | BK의 같은 이름 zip (`0dabe5a8…` / `b6c24c87…`) |
| EXPO `정신차림.zip` | BK `정신차림.zip` (`6b2ca819…`) |
| EXPO `smart_lidar.zip` / `smart_lidar_prt.zip` | BK의 같은 이름 zip (`6772eb61…` / `a9b9fab2…`) |
| EXPO `ik_solver.zip` | BK `ik_solver.zip` (`d790e2fd…`) |
| 로컬 `collis.py` | EXPO `collis.zip` 속 `collis.py`, BK `collis.py` (`fc658496…`) |

스냅샷 폴더끼리는 바이트 동일한 것이 없다. 다만 메시 파일은 폴더 사이에 같은 것이 많고, git은 같은 내용을 한 번만 저장한다.

## 일부러 뺀 것

| 항목 | 이유 |
|---|---|
| 개인 `trams.zip` (03-12), `smart_lidar.zip` (05-30 08:34), `smart_lidar_prt.zip` (05-30 09:19) | SolidWorks 원본 출력(ROS 1 형식)이라 뺐음. 메시는 ROS 2 패키지와 바이트 동일하고, URDF도 `package://` 경로와 줄바꿈(CRLF)만 다름. trams는 오른팔 관절 한계 2개를 고친 것만 추가로 다름 |
| 모든 `export.log` | 변환기 로그. 쓸 내용이 없고 다른 PC의 Windows 사용자 경로가 들어 있음 |
| BK `trams/`, `trams_moveit_config/` | 2026-05-30에 `trams.urdf`가 smart URDF로 덮어써졌음. `kinematics.yaml`(04-29 조정)만 다르고 나머지는 EXPO 사본과 같음 |
| BK `smart/` (`smart.urdf` 07-02, `gazebo.launch.py`·`gazebo_controllers.yaml` 07-02~04) | 대회 이후 작업 (카메라 TF 프레임, Gazebo ros2_control) |
| BK `smart_moveit_config.zip` (05-31 16:36) | `2026-05-31_smart_moveit_config_pm`보다 38분 앞선 중간 저장본. 차이는 dual_arm KDL 항목, `sensors_3d.yaml` 예시 토픽, `action_ns` 줄, joint_limits 소수점 |
| 로컬 `~/ros2_ws/src`의 2026-07 이후 파일 (`ik_solver_*`, `pick_*`, `smart_*_moveit_config` 등) | 대회 이후 작업 (TRAC-IK 설정도 여기서부터) |
| EXPO `2026smart/src/smart_robot`, `src/realsense-ros` | 팀원 앱 코드, 외부 공개 코드 |
| BK `voxel_filter` (C++, 2026-01) | package.xml maintainer가 팀 공용 placeholder라서 domon 작업인지 확인 안 됨 |
| BK `realsense_octomap_launcher` (2026-03) | package.xml maintainer가 예시 주소(placeholder)라서 domon 작업인지 확인 안 됨 |
| BK·EXPO `setup_workspace.txt` | 팀 Jetson 설치 메모 |
| BK `frames_….pdf`, 화면 녹화(webm, 스크린캐스트 zip) | PDF·동영상은 넣지 않음. EXPO webm은 팀원이 올린 것 |
| BK 2025년 파일 (`STOMP.py`, `angle_repeatation.py`, `hsh_*`, `BLUE` 등) | 2025년 다른 대회 작업 |
