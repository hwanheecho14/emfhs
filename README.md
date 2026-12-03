# 11-Drone Hemispherical Dome Air Defense Simulation (`drone_intercept_sim`)

Gazebo Classic 11 + ROS 2 Humble 기반의 **11대 다중 드론 반구형(Hemisphere) 대공 방어 시뮬레이션**입니다.  
지상 보호 구역 위로 11대의 방어 드론을 3단 대칭 반구(1+4+6)로 배치해, 외부에서 중력($g = 9.81\,\text{m/s}^2$) 포물선 궤적으로 날아오는 **단발 탄도 발사체 및 동시·연속 군집 공격(Swarm / Salvo)**을 아군 충돌 없이 공중에서 요격합니다.

## 주요 문서
- **발표 요약 & 3인 역할 분배:** [PRESENTATION_SUMMARY.md](PRESENTATION_SUMMARY.md)
- **Q&A 대비 코드 상세 해설 & 예상 질문 7선:** [QA_CODE_DEEPDIVE.md](QA_CODE_DEEPDIVE.md)
- **새 PC / VMware 환경 이식 및 트러블슈팅 가이드:** [MIGRATION_GUIDE.md](MIGRATION_GUIDE.md)

## 핵심 기능
- **11대 3단 대칭 반구 편대 (`D=8.0m`, `R=5.0m`):** 반구 전체 표면 사각지대 0% (최악 지점 거리 `4.42m`), 아군 최소 간격 `4.94m`
- **아군 식별(IFF) & 3D APF 상호 충돌 방지:** `intruder_*`만 타겟팅하고 `defender_*`는 원천 제외, 안전 반경(`2.0m`)·강제 차단(`1.1m`) 적용
- **포물선 탄도 예측 요격 & 타겟 분산:** 중력 보정 이분 탐색 3D Lead Pursuit + 미할당 위협 우선 분산 할당(`/fleet/claims`) + 연속 재교전(`SALVO-NEXT`)
- **VMware 경량 최적화:** 단일 Gazebo C++ 플러그인, 단일 프로세스 다중 ROS 2 노드 실행, 감시 구역 시각화 토글(`show_zones`), 요격/피격 발사체 즉시 자동 삭제(Despawn)

## 다른 컴퓨터(Ubuntu 22.04 + ROS 2 Humble)에서 바로 실행하기

### 1. 필수 의존성 설치
```bash
sudo apt update
sudo apt install -y \
  build-essential cmake pkg-config psmisc \
  gazebo libgazebo-dev \
  ros-humble-ament-cmake ros-humble-ament-cmake-python \
  ros-humble-rclcpp ros-humble-rclpy ros-humble-ament-index-cpp \
  ros-humble-geometry-msgs ros-humble-nav-msgs \
  ros-humble-std-msgs ros-humble-visualization-msgs \
  ros-humble-launch-ros \
  python3-colcon-common-extensions
```

### 2. 클론 & 빌드
```bash
mkdir -p ~/ros2_ws/src
git clone https://github.com/hwanheecho14/emfhs.git ~/ros2_ws/src/drone_intercept_sim

source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --packages-select drone_intercept_sim --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### 3. 시뮬레이션 실행 (터미널 1)
```bash
~/ros2_ws/src/drone_intercept_sim/scripts/run_dome_sim.sh

# VMware 프레임이 느리거나 화면이 검게 나올 때:
# ~/ros2_ws/src/drone_intercept_sim/scripts/run_dome_sim.sh show_zones:=false
# ~/ros2_ws/src/drone_intercept_sim/scripts/run_dome_sim.sh software_rendering:=true
```

### 4. 단발 · 군집 탄도 공격 실행 (터미널 2)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

# 단발 탄도 공격 (1발)
ros2 run drone_intercept_sim ballistic_attack.py --mode single

# 연속 군집 공격 (0.4초 간격 6발)
ros2 run drone_intercept_sim ballistic_attack.py --mode swarm --count 6 --interval 0.4

# 동시 포화 군집 공격 (8방향 8발 동시 사출)
ros2 run drone_intercept_sim ballistic_attack.py --mode swarm --count 8 --interval 0.0 --interval-jitter 0.0
```
