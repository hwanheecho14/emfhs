# 프로젝트 이식 및 실행 가이드 (`MIGRATION_GUIDE.md`)

이 문서는 현재 구현된 **11대 다중 드론 반구형(Dome) 대공 방어 시뮬레이션(`drone_intercept_sim`)**을 팀원 PC나 발표용 노트북의 **VMware Ubuntu 22.04 환경**으로 옮겨 동일하게 빌드·실행할 수 있도록 정리한 단계별 가이드입니다.

> [!NOTE]
> **이식성 사전 점검 완료:** `drone_intercept_sim` 패키지 전체 크기는 약 **312 KB**(압축 시 40 KB 미만)이며, 외부 `pip` 패키지 의존성이 **0개**이고 모든 C++·Python·SDF·런치·실행 스크립트에 특정 사용자명(`/home/user`)이나 절대 경로가 하드코딩되어 있지 않습니다.

---

## 1. 프로젝트 패키징 (내보내기) 방법

이식할 대상은 **소스 패키지 폴더 1개(`~/ROS2_WS/src/drone_intercept_sim`)**뿐입니다. `build/`, `install/`, `log/` 폴더는 새 PC의 절대 경로가 캐시되어 있어 **절대 그대로 복사하지 말고 새 PC에서 새로 빌드**해야 합니다.

### 방법 A. Git / GitHub로 공유하기 (팀 협업 추천)

#### 1) `.gitignore` 확인
패키지 루트(`~/ROS2_WS/src/drone_intercept_sim/.gitignore`)에 이미 생성되어 있으며, 워크스페이스 전체(`~/ROS2_WS`)를 Git 저장소로 쓸 경우 최상위에도 아래 `.gitignore`를 두세요.

```gitignore
# ROS 2 colcon 빌드 산출물 (절대 커밋 금지)
build/
install/
log/

# Python 캐시 및 빌드 파일
__pycache__/
*.py[cod]
*.egg-info/

# 임시 / 에디터 / OS 파일
*.swp
*~
.vscode/
.idea/
.DS_Store
Thumbs.db
```

#### 2) 기존 PC(원본 Ubuntu)에서 GitHub에 푸시
```bash
cd ~/ROS2_WS/src/drone_intercept_sim
git init
git add .
git commit -m "feat: 11-drone hemisphere dome ballistic & swarm defense sim"
git branch -M main
git remote add origin https://github.com/<본인계정>/drone_intercept_sim.git
git push -u origin main
```

#### 3) 새 PC(팀원/발표용 Ubuntu)에서 클론
```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/<본인계정>/drone_intercept_sim.git
```

---

### 방법 B. USB / 메신저용 압축 파일(`.tar.gz`)로 옮기기 (오프라인/초고속)

#### 1) 기존 PC(원본 Ubuntu)에서 패키지만 깔끔하게 압축
```bash
cd ~/ROS2_WS/src
tar --exclude='__pycache__' --exclude='*.pyc' --exclude='.git' \
    -czvf ~/drone_intercept_sim.tar.gz drone_intercept_sim
ls -lh ~/drone_intercept_sim.tar.gz
```
- 생성된 `~/drone_intercept_sim.tar.gz`(약 35~45 KB)를 USB, 공유 폴더, 또는 Windows 호스트(`scp px4-ubuntu:~/drone_intercept_sim.tar.gz .`)로 옮깁니다.

#### 2) 새 PC(팀원/발표용 Ubuntu)에서 압축 해제
```bash
mkdir -p ~/ros2_ws/src
tar -xzvf ~/drone_intercept_sim.tar.gz -C ~/ros2_ws/src/

# 실행 권한 복원 (Windows/FAT32 USB 경유 시 권한이 풀릴 수 있으므로 필수!)
chmod +x ~/ros2_ws/src/drone_intercept_sim/scripts/*.sh \
         ~/ros2_ws/src/drone_intercept_sim/drone_intercept_sim/*.py
```

---

## 2. 새 컴퓨터 사전 환경 설정

### 필수 소프트웨어 버전
| 항목 | 권장 / 검증된 버전 | 비고 |
| :--- | :--- | :--- |
| **OS** | Ubuntu 22.04 LTS (Jammy Jellyfish, 64-bit) | VMware Workstation / Player 17 |
| **ROS 2** | **ROS 2 Humble Hawksbill** | `/opt/ros/humble` |
| **시뮬레이터** | **Gazebo Classic 11 (`gazebo 11.10.2`)** | Ignition/Harmonic(`gz sim`)이 아닌 **Gazebo 11** |
| **VM 리소스** | CPU 4~8코어, RAM **4 GB 이상** 권장 | 실측 사용량: `gzserver` 205 MB + ROS 2 72 MB |

### ① ROS 2 Humble이 아직 없는 새 Ubuntu 22.04라면 먼저 설치
```bash
sudo apt update && sudo apt install -y locales curl software-properties-common
sudo locale-gen en_US en_US.UTF-8
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | \
  sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-humble-desktop
```

### ② 본 프로젝트 필수 의존성 패키지 설치 (`apt` 한 줄)
> `pip install`로 설치해야 할 외부 파이썬 라이브러리는 **없습니다.** (표준 라이브러리 + ROS 2 Humble 패키지만 사용)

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
- `psmisc`: `run_dome_sim.sh` 내부에서 잔류 Gazebo 정리(`killall`)에 사용됩니다.
- `libgazebo-dev`: 커스텀 C++ 플러그인(`libsim_spawner_plugin.so`, `libdrone_velocity_plugin.so`) 컴파일에 필수입니다.

### ③ 환경 변수 확인 (`GAZEBO_MODEL_PATH`, `GAZEBO_PLUGIN_PATH` 등)
`dome_defense.launch.py`와 `intercept_sim.launch.py`가 실행 시 아래 환경 변수를 **패키지 설치 경로에서 자동으로 계산해 주입**하므로, 별도로 `~/.bashrc`에 수동 하드코딩할 필요가 없습니다.

| 환경 변수 | 자동 설정 내용 (`launch` 내부) | 비고 |
| :--- | :--- | :--- |
| `GAZEBO_MODEL_PATH` | `<install>/share/drone_intercept_sim/models` 추가 | `defender_drone`, `intruder_mortar` 등 모델 탐색 |
| `GAZEBO_PLUGIN_PATH` | `<install>/lib` 추가 | `libsim_spawner_plugin.so` 탐색 |
| `LD_LIBRARY_PATH` | `<install>/lib` 추가 | 공용 `libdrone_ros_runtime.so` 동적 링크 |
| `DRONE_INTERCEPT_MODELS_DIR` | `<install>/share/drone_intercept_sim/models` | C++ 동적 스폰 SDF 템플릿 경로 |
| `GAZEBO_MODEL_DATABASE_URI` | `""` (빈 문자열) | Gazebo 11 실행 시 외부 서버 대기(30초 멈춤) 방지 |
| `GZ_SIM_RESOURCE_PATH` | *(사용 안 함)* | Gazebo Harmonic(gz sim) 전용 변수이며 본 프로젝트는 Gazebo Classic 11 사용 |

> [!TIP]
> 새 PC의 `~/.bashrc`에 아래 2줄을 추가해 두면 새 터미널을 열 때마다 자동으로 ROS 2와 워크스페이스가 로드됩니다.
> ```bash
> echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
> echo '[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash' >> ~/.bashrc
> source ~/.bashrc
> ```
> *(원본 PC처럼 `~/ROS2_WS` 폴더명을 써도 무방합니다. `run_dome_sim.sh`가 워크스페이스 경로를 자동 감지합니다.)*

---

## 3. 빌드 및 실행 순서 (복사해서 바로 실행)

### ① 빌드 (`colcon build`)
```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws    # 또는 ~/ROS2_WS
colcon build --packages-select drone_intercept_sim --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```
- 정상 완료 메시지: `Finished <<< drone_intercept_sim` (최초 빌드 시 약 1~2분 소요).

### ② 11대 반구 방어 시뮬레이션 실행 (터미널 1)
```bash
# 방법 1: 원클릭 스크립트 (잔류 Gazebo 자동 정리 + 11대 반구 돔 실행)
~/ros2_ws/src/drone_intercept_sim/scripts/run_dome_sim.sh

# 방법 2: ros2 launch 직접 실행
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch drone_intercept_sim dome_defense.launch.py
```
- 약 5~7초 후 Gazebo 창에 **녹색 지상 보호 기지**와 **11대 방어 드론(반구 편대)**이 나타나고, 콘솔에 `All 11 independent ROS 2 interceptor nodes active! Ballistic & Swarm Dome Defense ONLINE.`가 뜨면 준비 완료입니다.

### ③ 단발 탄도 공격 및 군집 공격 테스트 실행 (터미널 2)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

# 1) 단발 탄도 공격 (임의 방향 1발, 중력 g=9.81 포물선)
ros2 run drone_intercept_sim ballistic_attack.py --mode single

# 2) 연속 군집 공격 (0.4초 간격 6발)
ros2 run drone_intercept_sim ballistic_attack.py --mode swarm --count 6 --interval 0.4

# 3) 동시 포화 군집 공격 (8방향 8발 동시 사출!)
ros2 run drone_intercept_sim ballistic_attack.py --mode swarm --count 8 --interval 0.0 --interval-jitter 0.0
```

#### (선택) 터미널 1개로 시뮬레이션 + 군집 공격 자동 시연
```bash
~/ros2_ws/src/drone_intercept_sim/scripts/run_dome_sim.sh attack_mode:=swarm salvo_count:=6 salvo_interval:=0.4
```

---

## 4. VMware 환경 트러블슈팅

다른 PC나 노트북의 VMware에 옮겼을 때 자주 발생하는 증상과 즉시 해결법입니다.

### ① Gazebo 창이 검게 나오거나, 실행 직후 `gzclient`가 튕길 때 (OpenGL / SVGA3D 이슈)
1. **가장 빠른 해결 — 소프트웨어 렌더링 옵션으로 실행:**
   ```bash
   ~/ros2_ws/src/drone_intercept_sim/scripts/run_dome_sim.sh software_rendering:=true
   ```
   *(또는 수동으로 `export LIBGL_ALWAYS_SOFTWARE=1` 입력 후 `ros2 launch ...` 실행)*
2. **그래도 화면이 깨지면 VMware 3D 가속 설정 변경:**
   - 우분투 VM 전원 끄기 → VMware **`VM` → `Settings` → `Display`**
   - **`Accelerate 3D graphics`** 체크를 **해제(OFF)**하거나, 반대로 꺼져 있었다면 **켜기(ON)**로 전환 후 부팅
   - 또는 터미널에서 `export SVGA_VGPU10=0` 추가 후 실행:
     ```bash
     SVGA_VGPU10=0 LIBGL_ALWAYS_SOFTWARE=1 ~/ros2_ws/src/drone_intercept_sim/scripts/run_dome_sim.sh
     ```

### ② 11대 반투명 구역 때문에 VMware 프레임이 느려질 때
반투명 구체 11개의 알파 블렌딩이 VMware 소프트웨어 GPU에 부담을 줄 수 있습니다. 아래처럼 시각화 구만 끄면(감지 로직은 100% 동일 유지!) 프레임이 대폭 상승합니다:
```bash
~/ros2_ws/src/drone_intercept_sim/scripts/run_dome_sim.sh show_zones:=false
```
또는 드론 수를 9~10대로 줄여서 실행할 수도 있습니다:
```bash
~/ros2_ws/src/drone_intercept_sim/scripts/run_dome_sim.sh num_drones:=10 show_zones:=false
```

### ③ `Unable to start server [bind: Address already in use]` 에러가 날 때
이전 `gzserver`가 완전히 종료되지 않고 11345 포트를 점유한 상태입니다. 아래 명령어로 정리 후 다시 실행하세요 (`run_dome_sim.sh`는 이를 자동 수행합니다):
```bash
killall -9 gzserver gzclient
```

### ④ `No subscriber on /sim/spawn_defender` 또는 플러그인 로드 실패 에러
1. `colcon build` 후 반드시 `source ~/ros2_ws/install/setup.bash`를 실행했는지 확인하세요.
2. Windows에서 파일 편집/복사 과정에서 CRLF(`\r\n`) 줄바꿈이 섞여 `.sh`/`.py` 실행이 안 될 때(`/usr/bin/env: 'python3\r': No such file or directory`):
   ```bash
   sed -i 's/\r$//' ~/ros2_ws/src/drone_intercept_sim/scripts/*.sh \
                     ~/ros2_ws/src/drone_intercept_sim/drone_intercept_sim/*.py
   chmod +x ~/ros2_ws/src/drone_intercept_sim/scripts/*.sh \
            ~/ros2_ws/src/drone_intercept_sim/drone_intercept_sim/*.py
   ```

### ⑤ Gazebo 실행 시 첫 화면에서 30초 이상 멈출 때
외부 Gazebo 모델 서버(`models.gazebosim.org`) 접속을 시도하다 타임아웃되는 현상입니다. 본 프로젝트 런치 파일은 `GAZEBO_MODEL_DATABASE_URI=""`를 자동 설정하지만, 수동으로 `gazebo`를 켤 경우에도 `GAZEBO_MODEL_DATABASE_URI=""`를 앞에 붙여 실행하면 1초 만에 켜집니다.

### ⑥ 이식 후 정상 동작 10초 자가 점검 체크리스트
새 PC에서 빌드 후 아래 3가지만 확인하면 발표 준비 100% 완료입니다:
```bash
# 1) 11개 독립 제어 노드 등록 확인 (별도 터미널)
ros2 node list | grep defender_ | wc -l    # 출력: 11

# 2) 유휴 상태에서 아군 오탐 없이 호버링 유지 확인
ros2 topic echo /fleet/defenders_odom --once

# 3) 8발 동시 군집 공격 실행 -> 방어 성공률 100% & 아군 충돌 0회 확인
ros2 run drone_intercept_sim ballistic_attack.py --mode swarm --count 8 --interval 0.0 --interval-jitter 0.0
```
