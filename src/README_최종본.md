# project_bot 최종본: 물체 인식 → 주행 → 파지

## 0. 덮어쓰기 전에 (필수)
```bash
cd ~/study_model_ws/src && git add -A && git commit -m "before final"
unzip -o ~/Downloads/project_bot_final.zip && git status --short && git diff --stat
```
이 zip은 '바뀐 파일만' 담고 있습니다. 내가 따로 고친 줄이 덮였으면 `git diff`로 되살리세요.

| 패키지 | 들어 있는 파일 | 상태 |
|---|---|---|
| project_description | urdf/objects/pickup_stand.xacro, pickup_box.xacro(새 파일), base/properties/joint/gz_plugin_controller xacro, parts/omx_scaled.xacro(손끝 빨간 표시 제거), parts/camera.gazebo.xacro(gz_frame_id=depth_frame), package.xml | 덮어씀 |
| project_bringup | config/bridge.yaml(카메라 2대), config/arm_controllers.yaml, launch/warehouse_robot.launch.py, package.xml | 덮어씀 |
| project_gazebo | models/red_cube_5cm(집기용), red_cube_3cm, pick_pedestal | 추가 |
| project_perception | 큐브 인식 노드 | 새 패키지 |
| project_manipulation | 접근+집기 미션 노드, 한 번에 실행 launch | 새 패키지 |
| docs/collision_floor.xml | world에 넣는 보이지 않는 바닥 (이미 넣었으면 생략) | 참고용 |

zip에 없는 것 (직접 고친 상태 유지): small_warehouse.world, project_gazebo/CMakeLists.txt(models 설치), sensor_sim/camera_fov.py(frame_id), rviz 설정.

## 1. 설치
```bash
sudo apt install ros-jazzy-open-manipulator-description ros-jazzy-gz-ros2-control \
  ros-jazzy-joint-state-broadcaster ros-jazzy-joint-trajectory-controller ros-jazzy-gripper-controllers \
  ros-jazzy-cv-bridge ros-jazzy-tf2-geometry-msgs python3-opencv
cd ~/study_model_ws && colcon build --symlink-install && source install/setup.bash
```

## 2-A. 받침대 위 상자 집기 (target:=stand, 기본값)
```bash
ros2 launch project_manipulation pick_demo.launch.py stand_x:=1.5 stand_y:=0.3
# 약 12초 뒤
ros2 service call /mission std_srvs/srv/Trigger
```
받침대만 따로 놓기: `ros2 launch project_manipulation spawn_pickup.launch.py stand_x:=1.5 stand_y:=0.3`
(받침대는 로봇에서 2 m 안쪽에 두기: 손목 카메라가 상자를 찾는 거리)

## 2. 실행 (한 번에, 바닥 큐브: target:=floor)
```bash
ros2 launch project_manipulation pick_demo.launch.py target:=floor cube_x:=1.2 cube_y:=0.2
# 약 10초 뒤, 다른 터미널에서
source ~/study_model_ws/install/setup.bash
ros2 topic echo /mission_status          # 진행 상황
ros2 service call /mission std_srvs/srv/Trigger
```
나눠서 실행: `/approach` → `/pick`. 멈추기: `/cancel`.

## 3. 단계별 확인 (막히면 여기서 멈추고 결과 보내기)
| 단계 | 확인 명령 | 정상 |
|---|---|---|
| 제어기 | `ros2 control list_controllers` | 3개 active |
| 큐브 | `gz model -m cube -p` | z ≈ 0.015 |
| 몸통 인식 | `ros2 topic echo /body_camera/cube_point --field point` | x≈1.2, y≈0.2 (±2 cm) |
| 접근 | /mission_status | '정렬 완료: x≈0.40, y≈0.00' |
| 손목 인식 | `ros2 topic echo /wrist_camera/cube_point --field point` | x≈0.40 |
| 집기 | /mission_status | '큐브를 쥐고 들어 올림' |

## 4. 조정값: project_manipulation/config/pick_mission.yaml
- 손가락이 바닥에 닿음 → grasp_above_center 0.02 → 0.025
- 큐브를 너무 위에서 쥐어 미끄러짐 → 0.02 → 0.015
- 정렬이 오래 걸림/흔들림 → 코드의 P 이득(0.8, 1.5) 낮추기
- 큐브가 튕김/기욺 → properties.xacro gripper_effort 1000 → 10 (빌드 필요)
