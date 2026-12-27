# ROS2 Mobile Manipulator

## 1. 프로젝트 개요

ROS2 기반 모바일 매니퓰레이터 개발 프로젝트입니다.

이동형 로봇과 다관절 로봇팔을 결합하여 자율주행, 객체 인식, 물체 파지 및 작업 수행 기능을 단계적으로 구현하는 것을 목표로 합니다.

## 2. 개발 환경

| 항목 | 환경 |
|---|---|
| OS | Ubuntu 24.04 LTS |
| ROS | ROS2 Jazzy |
| Simulator | Gazebo Harmonic |
| Visualization | RViz2 |
| Language | Python |
| Robot Modeling | URDF / Xacro |
| Version Control | Git / SourceGit |

## 3. 패키지 구성

| 패키지 | 역할 |
|---|---|
| project_bringup | 전체 시스템 실행 및 설정 |
| project_description | 로봇 모델 및 Xacro 관리 |
| project_gazebo | 시뮬레이션 World 관리 |
| project_teleop | 키보드 기반 로봇 제어 |
| sensor_sim | 카메라 센서 관련 기능 |

## 4. 개발 현황

- [x] ROS2 워크스페이스 구성
- [x] URDF / Xacro 기반 로봇 모델링
- [x] 모바일 베이스 모델링
- [x] 다관절 로봇팔 모델링
- [x] Gazebo 시뮬레이션 환경 구성
- [x] 외부 Gazebo 모델 Submodule 등록
- [x] Launch 기반 통합 실행 환경 구성
- [ ] 자율주행 시스템 구축
- [ ] SLAM 및 지도 생성
- [ ] Nav2 연동
- [ ] MoveIt2 연동
- [ ] 객체 인식 및 위치 추정
- [ ] 자율 물체 파지
- [ ] AI 기반 작업 계획
- [ ] CI/CD 및 자동 코드 리뷰

## 5. 빌드 및 실행

### Build

```bash
cd ~/study_model_ws
source /opt/ros/jazzy/setup.bash

colcon build --symlink-install --base-paths src

source install/setup.bash
```

### Launch

```bash
ros2 launch project_bringup warehouse_robot.launch.py
```

## 6. 외부 리소스

Gazebo 창고 환경에 필요한 외부 모델은 easynav_playgrounds 저장소를 Git Submodule로 관리합니다.

```bash
git submodule update --init --recursive
```

## 7. 프로젝트 상태

현재 로봇 모델링 및 시뮬레이션 환경 구축을 완료했으며, 자율주행과 로봇팔 제어 기능을 단계적으로 개발하고 있습니다.
