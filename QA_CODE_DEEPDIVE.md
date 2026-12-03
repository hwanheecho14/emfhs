# 11대 다중 드론 반구형(Dome) 방어 시뮬레이션 — Q&A 대비 코드 상세 해설서

이 문서는 `~/ROS2_WS/src/drone_intercept_sim` 패키지(총 28개 파일, **3,955줄**)의 실제 구현 코드와 수치·라인 번호를 기준으로, 교수님 및 청중의 심층 기술 질문에 완벽히 대응할 수 있도록 정리한 기술 레퍼런스입니다.

---

## 1. 전체 ROS 2 통신 토픽 맵

| 토픽명 | 메시지 타입 | 발행 주체 (주기) | 구독 주체 | 역할 및 페이로드 |
| :--- | :--- | :--- | :--- | :--- |
| `/sim/spawn_defender` | `std_msgs/String` (JSON) | `dome_fleet_runner` (초기 1회×11) | `SimSpawnerPlugin` | 방어 드론 동적 스폰 (`name, x, y, z, yaw, detection_radius, show_zone, zone_transparency, max_speed`) |
| `/sim/spawn_intruder` | `std_msgs/String` (JSON) | `ballistic_attack` / `intruder_tester` | `SimSpawnerPlugin` | 침입체·탄도 발사체 스폰 (`name, model_type, x, y, z, vx, vy, vz, gravity, multi`) |
| `/defender_<i>/odom` | `nav_msgs/Odometry` | `SimSpawnerPlugin` (**40 Hz**) | `defender_<i>_interceptor` | 각 방어 드론의 3D Ground-Truth 위치·자세·속도 |
| `/defender_<i>/cmd_vel` | `geometry_msgs/Twist` | `defender_<i>_interceptor` (**45 Hz**) | `SimSpawnerPlugin` | 각 방어 드론의 3D 목표 속도 $(v_x, v_y, v_z)$ 명령 |
| `/fleet/defenders_odom` | `std_msgs/String` (JSON) | `SimSpawnerPlugin` (**40 Hz**) | 11개 제어 노드 전체 | 전체 아군 3D 좌표 맵 `{"defender_1":[x,y,z], ...}` (110개 교차 구독을 11개로 축소) |
| `/fleet/intruders_state` | `std_msgs/String` (JSON) | `SimSpawnerPlugin` (**40 Hz**) | 11개 제어 노드 전체 | 동시 비행 중인 모든 위협 상태 `{"intruder_k":{"pos":[...],"vel":[...],"gravity":true}}` |
| `/fleet/claims` | `std_msgs/String` (JSON) | 각 제어 노드 (감지·추격 중) | 11개 제어 노드 전체 | 분산 타겟 할당 선점 메시지 `{"intruder":tid,"defender":name,"dist":d}` |
| `/sim/collision` | `std_msgs/String` (JSON) | `SimSpawnerPlugin` (이벤트) | 제어 노드 + 공격기 | Gazebo ODE 물리 요격 충돌 이벤트 `(defender_*, intruder_*)` |
| `/sim/ground_impact` | `std_msgs/String` (JSON) | `SimSpawnerPlugin` (이벤트) | 제어 노드 + 공격기 | 발사체 지면 피격(방어 실패) 이벤트 `{"intruder", "x", "y", "z", "dist_from_center"}` |
| `/sim/friendly_collision` | `std_msgs/String` (JSON) | `SimSpawnerPlugin` (이벤트) | 공격기(검증용) | 아군 간 충돌 감시 이벤트 `(defender_*, defender_*)` (정상 시 0회) |
| `/sim/clear_intruder_by_name` | `std_msgs/String` | 제어 노드 (거리 요격 시) | `SimSpawnerPlugin` | 특정 `intruder_ID`만 Gazebo에서 즉시 제거(Despawn) |
| `/defender/status` | `std_msgs/String` (JSON) | 11개 제어 노드 (상태 전이 시) | 제어 노드 + 공격기 | `READY`, `DETECTED`, `INTERCEPT_SUCCESS`, `RETURNING`, `HOVERING` 상태 브로드캐스트 |

---

## 2. 파일별 역할 및 주요 함수·코드 흐름 상세 해설

### 2.1 Gazebo 월드 & 경량 SDF 모델

#### ① `worlds/dome_defense.world` (126줄)
- **물리 설정 (`<physics type="ode">`):** `max_step_size = 0.005` (200 Hz), `real_time_update_rate = 200`, `real_time_factor = 1.0`. 기본 1000 Hz 대비 VMware CPU 부하를 1/5로 줄이면서도, 18 m/s 요격 시 1스텝 이동량이 `9 cm`로 충돌 판정(`0.30~0.35 m`)을 놓치지 않습니다.
- **시각화 및 보호 구역:** `<shadows>false</shadows>`로 그림자 맵 연산을 끄고, 지면(`dome_ground`)에 외곽 돔 투영 원판(`R=8.0m`, 시안색), 지상 보호 구역 패드(`R=4.0m`, 녹색), 중앙 보호 기지 비콘(원기둥+돔, 시각 전용)만 경량 도형으로 배치했습니다.
- **하드코딩 제거:** 월드 파일 안에 방어 드론 `<include>`가 하나도 없으며, `<plugin name="sim_spawner" filename="libsim_spawner_plugin.so">`만 로드해 런치 시 동적으로 5~15대를 생성합니다.

#### ② `models/defender_drone/model.sdf` (140줄)
- **기체 및 충돌체:** 중앙 박스(`0.26×0.26×0.08m`), X자 암 2개, 4개 로터 원판(전방 시안/녹색, 후방 은색)을 외부 메시(.dae/.stl) 없이 순수 기본 도형으로 구성했습니다. 충돌체는 단순 구체 **`<radius>0.14</radius>`** (`mass=1.2 kg`, `<gravity>false</gravity>`)입니다.
- **반투명 감시 구역:** `<visual name="detection_zone_sphere">`는 `<collision>` 태그가 없는 순수 시각화 요소이며, `<cast_shadows>false</cast_shadows>`, `<radius>5.0</radius>`, `<transparency>0.84</transparency>`로 설정됩니다. 다중 돔 모드에서는 `SimSpawnerPlugin`이 `show_zone` 옵션에 따라 이 블록을 제거하거나 투명도(`0.91`)와 반지름을 동적 치환합니다.

#### ③ `models/intruder_mortar/model.sdf` (54줄)
- **탄도 물리 정확성:** `<gravity>true</gravity>`와 함께 **`<velocity_decay><linear>0.0</linear><angular>0.0</angular></velocity_decay>`**를 명시해 Gazebo 기본 공기 감쇠로 인해 이론 포물선 낙하지점과 오차가 생기는 현상을 차단했습니다.
- **충돌 반경 정합성:** 충돌 구체 반경이 **`0.16 m`**이므로, 방어 드론(`0.14 m`)과 물리 접촉하는 순간 중심 간 거리가 정확히 **$0.14 + 0.16 = 0.30\,\text{m}$**가 되어 거리 임계값(`0.35 m`)과 자연스럽게 맞물립니다.
- **고시인성:** 발광 적주황 탄두(`emissive 0.95 0.25 0.02`, 반경 `0.19 m`) + 노란색 꼬리 트레이서(`cylinder`)로 배경 대비 시인성을 높였습니다.

---

### 2.2 Gazebo 11 + ROS 2 C++ 플러그인

#### ① `plugins/ros2_runtime.hpp` (26줄) · `ros2_runtime.cpp` (67줄)
- **역할:** `gzserver` 프로세스 내에서 여러 Gazebo 플러그인이 동시에 `rclcpp::init()`을 호출해 크래시나는 것을 막는 **프로세스 전역 싱글톤 런타임**입니다.
- **핵심 동작:** `Ros2Runtime::Instance()` (L20) 최초 호출 시 `if (!rclcpp::ok()) rclcpp::init(...)`으로 1회만 초기화하고, 공용 `MultiThreadedExecutor`를 전용 백그라운드 스레드에서 `spin_some(10ms)`로 돌립니다. 각 플러그인은 `AddNode()` / `RemoveNode()`로 자신의 ROS 2 노드를 안전하게 등록·해제합니다.

#### ② `plugins/sim_spawner_plugin.cpp` (924줄 — 시뮬레이션 핵심 엔진)
| 함수 (라인) | 핵심 역할 및 내부 코드 흐름 |
| :--- | :--- |
| `Load` (L103) | • `world_->Physics()->GetContactManager()->SetNeverDropContacts(true)` 호출 — **Gazebo 11에서는 이 설정이 없으면 접촉 구독자가 없을 때 `GetContacts()`가 비어버리는 문제를 해결**<br>• 6개 Publisher(`/fleet/intruders_state`, `/fleet/defenders_odom`, `/sim/collision`, `/sim/ground_impact`, `/sim/friendly_collision`, `/intruder/odom`)와 6개 Subscriber 등록<br>• 물리 스텝 시작(`ConnectWorldUpdateBegin`)과 종료(`ConnectWorldUpdateEnd`) 이벤트 연결 |
| `LoadAndPatchDefenderSdf` (L277) | • `models/defender_drone/model.sdf`를 읽어 `<model name='defender_i'>`와 `<pose>`를 동적 주입<br>• `StripXmlBlock`으로 개별 `<plugin name="defender_velocity_controller">`를 제거해 **11대 전체를 단일 ROS 2 노드에서 구동** (VMware 메모리 절감)<br>• `show_zone == false`이면 `<visual name="detection_zone_sphere">` 블록 자체를 삭제, `true`이면 `<radius>`와 `<transparency>`를 런치 인자에 맞게 치환 |
| `RegisterManagedDefender` (L370) | • 방어 드론별 `/defender_i/odom` 발행자 및 `/defender_i/cmd_vel` 구독자를 `defenders_` 맵에 등록 후 `world_->InsertModelString(sdf_xml)` 호출 |
| `OnUpdateBegin` (L411) | 매 물리 스텝(200 Hz, 5 ms) 시작 시 실행되는 7단계 파이프라인:<br>1. 큐에 쌓인 방어 드론 스폰 처리 (스레드 안전 mutex 복사)<br>2. **11대 방어 드론 3D 구동**: 전 링크 `SetGravityMode(false)`, `1.0초` 이상 명령 미수신 시 안전 정지, 최대 속도 클램핑, 이동 방향 자동 요(Yaw) 정렬 + 롤/피치 안정화(`-8.0 * roll`, `-8.0 * pitch`)<br>3. 40 Hz 주기로 `PublishFleetOdometry()` (L786) 호출<br>4. `/sim/clear_intruder_by_name` 큐에 들어온 특정 발사체만 `DespawnIntruderNow()` (L405)로 즉시 삭제<br>5. 새 침입체 스폰 (`multi == true`면 기존 발사체를 유지하고 `intruders_` 맵에 추가)<br>6. **다중 발사체 물리 구동**: `use_gravity == true`면 `SetGravityMode(true)` 설정 후 **최초 1틱에만 `SetLinearVel(initial_vel)`을 인가**하고 이후 자유 포물선 비행. 원점 반경 `65 m` 초과 또는 `z < -2 m` 이탈 시 자동 삭제<br>7. 40 Hz 주기로 `PublishIntrudersState()` (L835) 호출 (위협이 없어도 `{}` 발행해 제어 노드에 정리 완료 통지) |
| `OnUpdateEnd` (L644) | 매 물리 스텝(ODE 연산 직후) 종료 시 실행:<br>1. `contact_mgr->GetContactCount()`만큼 순회하며 3종 충돌 판정:<br>&nbsp;&nbsp;• `(defender_*, defender_*)` → `/sim/friendly_collision` 발행 (0.5초 스로틀)<br>&nbsp;&nbsp;• `(defender_*, intruder_*)` → `/sim/collision` 발행 + 즉시 삭제 목록에 등록<br>&nbsp;&nbsp;• `(ground, intruder_*)` (비행 `> 0.35초`) → `ReportGroundImpact()` (L761) 호출 + 즉시 삭제<br>2. 접촉 누락 방지용 고도 체크: 비행 `> 0.35초`, `pos.Z() <= 0.25 m`, `vel.Z() <= 0.0`이면 지면 피격 판정<br>3. 판정 완료된 모든 발사체를 `DespawnIntruderNow()`로 Gazebo에서 즉시 제거 |

#### ③ `plugins/drone_velocity_plugin.cpp` (245줄)
- 1단계 단일 드론 시뮬레이션(`intercept_arena.world`) 하위 호환을 위한 ModelPlugin입니다. `OnUpdate()` (L119)에서 무중력 3D 속도 제어·자동 요 정렬·`/defender/reset_pose` 즉시 리셋을 처리하고, `PublishOdometry()` (L189)로 50 Hz 오도메트리를 발행합니다.

---

### 2.3 편대 생성 & ROS 2 요격 제어 노드 (Python)

#### ① `drone_intercept_sim/formation.py` (119줄)
- `TIERED_PRESETS` (L24~35): `5~15대`에 대해 3단 대칭 반구 프리셋(고도각·개수·위상 오프셋)을 정의합니다.
- `generate_hemisphere_formation()` (L39): 구면 좌표 $(D, \text{el}, \text{az})$를 직교 좌표 $(x, y, z)$로 변환하고, 각 드론의 정면(`yaw`)을 돔 바깥쪽 방사 방향 `atan2(y - cy, x - cx)`으로 정렬합니다. 프리셋 외 임의 개수는 황금각($\pi(3-\sqrt{5})$) 기반 **Fibonacci 반구**로 자동 생성합니다.
- `compute_min_pairwise_spacing()` (L106): 편대 내 모든 드론 쌍 간 최소 3D 유클리드 거리를 계산해 초기 안전 이격(`4.94 m`)을 검증합니다.

#### ② `drone_intercept_sim/interceptor_node.py` (715줄 — 핵심 자율 제어 노드)
- **초기화 (`__init__`, L42):** `overrides` 딕셔너리 또는 ROS 2 파라미터로 드론 ID, 홈 좌표, 감시 반경(`5.0 m`), 요격 임계값(`0.35 m`), 최대 속도(`18.0 m/s`), 복귀 지연(`0.6 s`), 제어 주기(`45 Hz`), APF 반경(`safety_radius=2.0 m`, `hard_min_sep=1.1 m`)을 로드합니다.
- **아군 식별 IFF (`_is_valid_hostile`, L159):**
  ```python
  if entity_id == self.drone_name or entity_id.startswith(self.friendly_prefix):  # "defender_" 차단
      return False
  return entity_id.startswith(self.target_prefix)                                # "intruder_"만 허용
  ```
- **예측 요격 지점 계산 (`_compute_intercept_point`, L296):**
  - **포물선 탄도 위협 (`is_ballistic=True`):** $0.04\,\text{s}$ 간격으로 최대 $2.0\,\text{s}$(50스텝)까지 $f(\tau) = \|\mathbf{p}_i + \mathbf{v}_i\tau + \frac{1}{2}\mathbf{g}\tau^2 - \mathbf{p}_d\| - v_{\max}\tau \le 0$이 되는 최초 구간을 찾은 뒤, **7회 이분 탐색**으로 최소 시간 요격 좌표 $\mathbf{p}^*$를 정밀 도출합니다($z \ge 0.35\,\text{m}$ 클램핑).
  - **등속 위협 (`is_ballistic=False`):** 2차 방정식 $(|\mathbf{v}_i|^2 - v_{\max}^2)t^2 + 2(\mathbf{r}\cdot\mathbf{v}_i)t + |\mathbf{r}|^2 = 0$의 최소 양의 실근으로 리드 포인트를 계산합니다.
- **다중 위협 분산 할당 (`_select_best_target`, L436):**
  - 감시 구역(`d <= 5.0 m`) 내 활성 위협을 순회합니다.
  - **1순위 (미할당 위협):** `/fleet/claims`에 최근 `0.45초` 이내 타 아군의 선점이 없는 위협 중 **가장 가까운 위협**을 선택합니다.
  - **2순위 (인계):** 미할당 위협이 전혀 없을 때만, 기존 담당 드론보다 `0.50 m` 이상 확실히 가까운 위협을 인계(`takeover`)합니다.
  - 동점 시 타이브레이크(`_claim_wins`, L230): 거리 차 `0.20 m` 이내면 번호가 작은 드론(`defender_2 < defender_10`)이 우선합니다.
- **3D APF 아군 충돌 회피 (`_apply_friendly_avoidance`, L368):**
  - `/fleet/defenders_odom`의 모든 아군에 대해 거리 $d < 2.0\,\text{m}$이면 반발 벡터를 가산합니다.
  - $d < 1.1\,\text{m}$이면 아군 방향 내향 속도 성분($\mathbf{v}\cdot\hat{\mathbf{n}} < 0$)을 투영 제거하고 강한 외향 밀어내기 벡터를 더해 물리적 접촉을 원천 차단합니다. 지면 충돌 방지를 위해 `pz < 0.65 m`에서 하강 속도도 차단합니다.
- **4상태 FSM (`_control_loop`, L571):**
  - `HOVERING`: `_select_best_target()` 감지 시 `_engage_target()`으로 즉시 출격, 평시에는 비례제어(`hover_kp=2.8`)로 홈 좌표 유지.
  - `INTERCEPTING`: `dist <= 0.35 m` 도달 시 `_handle_intercept_success()` (L507) 호출(즉시 `/sim/clear_intruder_by_name` 발행으로 Despawn). 더 가까운 아군이 선점하면 다른 미할당 위협으로 전환(`SWITCH`)하거나 복귀.
  - `INTERCEPTED`: **군집 공격 대응 핵심** — 감시 구역 내 또 다른 미할당 발사체가 있으면 대기 없이 즉시 재교전(`SALVO-NEXT`). 없으면 `0.6초` 후 `RETURNING` 전이.
  - `RETURNING`: 홈 좌표로 복귀(`return_speed=7.5 m/s`, 오차 `< 0.12 m` 시 `HOVERING`). 복귀 도중에도 새 위협 진입 시 즉시 요격 재출격.

---

### 2.4 오케스트레이션 · 탄도 공격 · 검증 스크립트

#### ① `drone_intercept_sim/dome_fleet_runner.py` (157줄) & `launch/dome_defense.launch.py` (221줄)
- `dome_defense.launch.py`는 `OpaqueFunction(function=_launch_fleet_setup)` (L30)을 사용해 런치 인자를 런타임에 평가하고, `single_process:=true`일 때 `dome_fleet_runner.py`를, `false`일 때 `for slot in slots:` 반복문으로 11개 별도 프로세스 `Node()`를 생성합니다.
- `dome_fleet_runner.py`는 **`rclpy.init(args=[])`** (L51)로 런치 리매핑 인자 간섭을 방지해 11개 노드가 `/defender_1_interceptor` ~ `/defender_11_interceptor`의 고유 이름을 갖도록 보장하며, `0.06초` 간격 스태거 스폰으로 Gazebo ODE 부하 스파이크를 방지합니다.

#### ② `drone_intercept_sim/ballistic_attack.py` (344줄)
- `solve_ballistic_velocity()` (L34): 시작점 $\mathbf{p}_0$, 목표점 $\mathbf{p}_T$, 비행시간 $T$, $g=9.81$으로 초기속도 $(v_x, v_y, v_z)$를 역산합니다.
- `_generate_salvo_plan()` (L138): 360°를 발사 수로 균등 분할한 섹터($\pm 18^\circ$ 지터), 외곽 거리 `16~24 m`, 발사 고도 `0.6~1.4 m`, 보호 구역 내 랜덤 낙하점(`R <= 3.4 m`), 거리 비례 비행시간 $T = \text{clamp}(1.55 + 0.055 L \pm 0.15, 2.1, 3.3)\,\text{s}$로 포물선 사출 계획을 생성합니다.
- `run_attack()` (L202): `single` 또는 `swarm`(`--interval 0.0` 동시 사출 / `0.3~1.0s` 연속 사출)을 실행하고, `/defender/status`, `/sim/collision`, `/sim/ground_impact`, `/sim/friendly_collision`을 구독해 모든 발사체가 판정되면 최종 방어 성공률과 담당 드론 분포를 요약 출력합니다.

---

## 3. 핵심 알고리즘 · 수식 · 파라미터 총정리

### ① 11대 반구 좌표 계산식 ($D = 8.0\,\text{m}$, $R = 5.0\,\text{m}$)
$$\begin{aligned}
x &= D \cos(\text{el}) \cos(\text{az}), \quad y = D \cos(\text{el}) \sin(\text{az}), \quad z = D \sin(\text{el})
\end{aligned}$$
- **Apex (1대):** $\text{el} = 90^\circ$ → `(0, 0, 8.00)`
- **Upper Ring (4대):** $\text{el} = 54^\circ$, $\text{az} \in \{0^\circ, 90^\circ, 180^\circ, 270^\circ\}$ → 반경 $4.70\,\text{m}$, $z = 6.47\,\text{m}$
- **Lower Ring (6대):** $\text{el} = 18^\circ$, $\text{az} \in \{30^\circ, 90^\circ, 150^\circ, 210^\circ, 270^\circ, 330^\circ\}$ → 반경 $7.61\,\text{m}$, $z = 2.47\,\text{m}$
- 반구 전체 표면($5^\circ \le \text{el} \le 90^\circ$) 최악 미커버 거리: **$4.42\,\text{m} < 5.0\,\text{m}$ (커버율 100.0%, 여유 마진 0.58 m)**, 아군 최소 이격 거리: **$4.94\,\text{m}$**.

### ② 포물선 초기속도 역산 & 중력 보정 예측 요격
- **발사 초기속도 역산 ($g = 9.81\,\text{m/s}^2$):**
  $$v_{x0} = \frac{x_T - x_0}{T}, \quad v_{y0} = \frac{y_T - y_0}{T}, \quad v_{z0} = \frac{z_T - z_0 + \frac{1}{2}gT^2}{T}$$
- **포물선 예측 요격 방정식:** 최소 양의 시간 $\tau^*$에 대해
  $$\left\| \left(\mathbf{p}_i + \mathbf{v}_i\tau^* + \frac{1}{2}\mathbf{g}(\tau^*)^2\right) - \mathbf{p}_d \right\| \le v_{\max}\tau^*, \quad \mathbf{g} = (0, 0, -9.81)$$

### ③ 3D APF 아군 충돌 회피 공식
아군 드론 $j$와의 상대 벡터 $\mathbf{d} = \mathbf{p}_i - \mathbf{p}_j$, 거리 $r = \|\mathbf{d}\|$, 단위 법선 $\hat{\mathbf{n}} = \mathbf{d}/r$에 대해:
- **소프트 반발 ($r < d_{\text{safe}} = 2.0\,\text{m}$):**
  $$\mathbf{v}_{\text{rep}} = k_{\text{rep}}\left(\frac{1}{\max(r, 0.35)} - \frac{1}{d_{\text{safe}}}\right)\hat{\mathbf{n}}, \quad k_{\text{rep}} = 6.0$$
- **하드 분리 장벽 ($r < d_{\text{hard}} = 1.1\,\text{m}$):**
  $$\text{if } (\mathbf{v} \cdot \hat{\mathbf{n}} < 0): \quad \mathbf{v} \leftarrow \mathbf{v} - (\mathbf{v} \cdot \hat{\mathbf{n}})\hat{\mathbf{n}} + 4.5\,\frac{d_{\text{hard}} - r}{d_{\text{hard}}}\hat{\mathbf{n}}$$

### ④ 핵심 판정 기준값 요약
| 항목 | 설정값 | 적용 파일 |
| :--- | :--- | :--- |
| 구형 감시 반경 ($R$) | `5.0 m` (3D 유클리드 거리) | `interceptor_node.py` / `dome_defense.launch.py` |
| 요격 성공 판정 | **Gazebo 물리 충돌** OR **3D 거리 $\le 0.35\,\text{m}$** | `sim_spawner_plugin.cpp` / `interceptor_node.py` |
| 지면 피격(방어 실패) 판정 | 비행 `> 0.35s` 후 **지면 접촉** OR **`z <= 0.25m` & 하강(`vz <= 0`)** | `sim_spawner_plugin.cpp` (L735~750) |
| 방어 드론 최대 요격 속도 | `18.0 m/s` (플러그인 상한 `22.0 m/s`) | `dome_fleet_runner.py` / `dome_defense.launch.py` |
| 복귀 속도 / 복귀 대기시간 | `7.5 m/s` / `0.6 s` (추가 위협 시 0초 즉시 재교전) | `interceptor_node.py` |

### ⑤ VMware 환경 최적화 7가지 적용 항목
1. **단일 프로세스 다중 노드 실행 (`single_process:=true`):** 11개 ROS 2 노드를 1개 `MultiThreadedExecutor`에서 구동 → 11개 별도 프로세스 대비 RAM 약 **600 MB → 72 MB**로 약 8배 절감 (3.8 GB VM 중 2.5 GB 여유 유지).
2. **단일 Gazebo WorldPlugin 집중 제어:** 방어 드론마다 C++ 노드를 띄우지 않고 `SimSpawnerPlugin` 1개 노드에서 11대 물리·오도메트리를 일괄 처리.
3. **토픽 집약 (`/fleet/defenders_odom`, `/fleet/intruders_state`):** 11대×10대 = 110개 교차 구독을 11개 단일 JSON 구독으로 축소해 DDS 패킷 부하 최소화.
4. **그림자 비활성화 & 순수 기본 도형 SDF:** `<shadows>false</shadows>`, `<cast_shadows>false</cast_shadows>`, 고폴리곤 메시/텍스처 완전 배제.
5. **감시 구역 시각화 토글 (`show_zones:=true|false`):** 반투명 구 11개의 알파 블렌딩 부하가 부담될 때 SDF 레벨에서 시각 요소를 제거 가능.
6. **ODE 200 Hz 물리 스텝 & 외부 DB 조회 차단:** `max_step_size=0.005` + `GAZEBO_MODEL_DATABASE_URI=""`로 기동 시간 30초→1초 단축 및 CPU 부하 최소화.
7. **즉시 자동 삭제(Auto-Despawn) & 소프트웨어 렌더링 폴백:** 요격/피격 발사체를 즉시 `RemoveModel()`하며, VMware GPU 호환 문제 시 `software_rendering:=true` (`LIBGL_ALWAYS_SOFTWARE=1`) 지원.

---

## 4. 교수님/청중 예상 질문 & 모범 답변 (7선)

### Q1. 왜 PX4 같은 실제 비행제어기(Flight Controller)를 연동하지 않고 커스텀 속도 제어 플러그인을 사용했나요? 실제 드론과 어떤 차이가 있나요?
> **모범 답변:**
> 본 프로젝트의 핵심 연구 목표는 단일 기체의 저수준 모터 자세 제어(PID/ESC)가 아니라, **11대 다중 드론의 반구 편대 설계·분산 타겟 할당·포물선 예측 유도·아군 충돌 회피 알고리즘의 검증**입니다.
> VMware(RAM 3.8 GB) 환경에서 PX4 SITL을 11대 동시에 띄우면 CPU·메모리 한계로 실시간 시뮬레이션 자체가 불가능합니다. 따라서 Gazebo 물리 엔진(ODE) 위에서 3D 속도 명령을 직접 추종하는 상위 운동학/동역학 추상화 플러그인(`SimSpawnerPlugin`)을 구축해 경량화와 알고리즘 검증 정확도를 확보했습니다.
> **실제 드론과의 차이점 및 확장성:** 실제 멀티로터는 가속도 한계(추력 대 중량비), 기체 기울기(Pitch/Roll) 전환 지연, 공기 저항이 존재합니다. 현재 제어 노드는 표준 `geometry_msgs/Twist` 속도 명령(`/defender_i/cmd_vel`)만 발행하도록 인터페이스가 완전히 분리되어 있으므로, 추후 고사양 워크스테이션이나 실기체에서는 플러그인만 PX4 Offboard Velocity 모드(`TrajectorySetpoint`)로 교체하면 상위 요격·협동 로직은 그대로 이식할 수 있습니다.

### Q2. 반구 배치를 왜 9대나 15대가 아닌 정확히 11대(1+4+6)로 결정했나요?
> **모범 답변:**
> 반구 반경 $D=8\,\text{m}$, 개별 드론 감시 반경 $R=5\,\text{m}$ 조건에서 5~15대 조합과 Fibonacci 반구 분포를 수치 시뮬레이션으로 전수 비교했습니다.
> - **9대(1+3+5)**는 커버율 99.5%로 최악 지점 거리가 `5.20 m`가 되어 `0.20 m`의 미세 사각지대가 남았고, **10대(1+4+5)**는 커버율 100%이나 여유 마진이 `0.10 m`에 불과했습니다.
> - **11대(1+4+6)**는 9대 대비 2대만 늘리면서도 **커버율 100.0%, 최악 지점 거리 `4.42 m`(0.58 m 중첩 마진), 아군 최소 간격 `4.94 m`, 완전한 4방/6방 대칭성**을 모두 만족하는 최적점이었습니다.
> - 또한 `formation.py`와 런치 인자 `num_drones`를 매개변수화해 두었기 때문에 방호 면적이나 VM 사양에 따라 5~15대로 즉시 변경할 수 있습니다.

### Q3. 현재는 Gazebo의 정확한 Ground-Truth 좌표를 쓰는데, 실제 환경의 레이더·카메라 센서 노이즈나 통신 지연이 생기면 어떻게 되나요?
> **모범 답변:**
> 정확한 지적입니다. 현재 시뮬레이션은 **센서 측정 오차가 없는 이상적 관측(Ground-Truth)**을 가정하여 유도 및 협동 알고리즘 자체의 상한 성능을 검증한 단계입니다.
> 실제 환경에서는 레이더/비전 센서의 위치·속도 노이즈와 프레임 지연 때문에 예측 요격 지점 오차가 커질 수 있으며, 특히 탄도 발사체는 초기 속도 추정이 부정확하면 포물선 외삽 오차가 시간에 따라 누적됩니다.
> 이를 해결하기 위한 다음 단계로는 각 드론 또는 지상 관제국에 **확장 칼만 필터(EKF: 상태벡터 $[x, y, z, v_x, v_y, v_z]^T$, 중력 모델 포함)**를 도입해 잡음이 섞인 관측치로부터 발사체 궤적을 실시간 추정·평활화하고, 종말 단계(거리 1.5 m 이내)에서는 예측 유도에서 비례 항법(PN: Proportional Navigation)으로 전환하는 하이브리드 유도를 적용할 수 있습니다.

### Q4. 8발보다 훨씬 큰 대규모 군집 공격(예: 20~50발 동시 포화 공격)이 들어오면 어떤 병목이 생기며 어떻게 확장할 수 있나요?
> **모범 답변:**
> 현재 구조는 11대 기준 8발 동시 포화에서 `100%` 방어(일부 드론이 `0.2초` 간격 2연속 요격 수행)에 성공했지만, **20~50발 동시 포화** 시 두 가지 병목이 발생합니다.
> 1. **물리적 수용량 한계:** 방어 드론 1대가 1발을 요격하고 재가속하는 데 최소 `0.3~0.5초`가 걸리므로, 1개 섹터에 4~5발이 1초 안에 동시 집중되면 물리적으로 막을 수 없는 발사체가 생깁니다. → **해결:** 외곽 2차 돔(다층 방어막) 추가 및 **위협 우선순위화(보호 기지 도달 잔여 시간 `TTI`가 짧은 발사체 우선 요격, 보호 구역 밖 낙하 예정 발사체는 무시하는 필터링 — 실제 아이언 돔 방식)** 도입.
> 2. **할당 알고리즘 한계:** 현재는 분산 그리디(`/fleet/claims`) 선점 방식이라 전역 최적(Global Optimum)은 아닙니다. → **해결:** 20발 이상에서는 중앙 관제 기반 **헝가리안 알고리즘(Hungarian Algorithm)** 또는 분산 **CBBA(Consensus-Based Bundle Algorithm)**로 전체 요격 시간 합을 최소화하는 최적 매칭으로 고도화할 수 있습니다.

### Q5. 방어 드론들의 5m 감시 구역이 서로 겹치는데, 아군을 오인하거나 요격 도중 아군끼리 충돌하지 않는 이유는 무엇인가요? APF의 국소 최소점(Local Minima) 문제는 없나요?
> **모범 답변:**
> **3중 안전 장치**로 아군 오인과 충돌을 막고 있습니다.
> 1. **IFF 필터:** `_is_valid_hostile()`에서 `defender_*` 접두사는 수신 단계에서 원천 차단하고 `intruder_*`만 위협 목록에 올립니다.
> 2. **협동 선점(`/fleet/claims`):** 겹치는 구역에 위협이 들어와도 가장 가까운 1대만 출격하고 인접 드론은 대기·양보하므로 두 대가 같은 지점으로 정면 돌진하는 상황 자체가 최소화됩니다.
> 3. **3D APF 회피 + 하드 차단:** 교차 비행 시에도 `2.0 m` 이내 반발력, `1.1 m` 이내 내향 속도 성분 제거를 적용해 실제 6웨이브·15발 탄도 테스트 전체에서 **아군 충돌 0회**를 검증했습니다.
> **국소 최소점(Local Minima)에 대해:** APF는 정적 장애물 사이에서 갇힐 수 있으나, 본 시스템은 3차원 개방 공역에서 동적 목표를 추격하고 두 드론의 목표 벡터가 서로 달라 대칭 정체 확률이 극히 낮습니다. 다만 향후 밀집 편대에서는 **ORCA / Velocity Obstacles(속도 장애물)** 방식을 적용하면 교착 없이 최적 회피 경로를 보장할 수 있습니다.

### Q6. 탄도 발사체 SDF에서 공기 저항(`velocity_decay`)을 0으로 설정했는데, 실제 공기 저항이나 바람이 있으면 예측 요격이 빗나가지 않나요?
> **모범 답변:**
> 맞습니다. 이번 단계에서는 Gazebo 물리 엔진과 해석적 포물선 공식($z = z_0 + v_{z0}t - \frac{1}{2}gt^2$) 간의 정합성을 명확히 검증하기 위해 `linear=0.0`으로 설정했습니다.
> 만약 실제 환경처럼 공기 저항($\mathbf{F}_d = -c_d \|\mathbf{v}\|\mathbf{v}$)이나 횡풍이 작용하더라도, 본 제어 노드는 발사 시점에 한 번만 경로를 계산하는 개루프(Open-loop)가 아니라 **초당 45회(45 Hz) 현재 위치와 실제 속도를 다시 읽어 요격 지점을 매 22 ms마다 재계산하는 폐루프(Closed-loop) 유도**를 수행합니다. 따라서 발사체가 목표에 가까워질수록 남은 비행시간 $\tau \to 0$이 되어 공기 저항 누적 오차도 자동으로 0에 수렴합니다. 물론 초고속 탄두에서는 항력 계수를 포함한 수치 적분(RK4) 예측 모델을 추가하면 초기 요격 경로의 에너지 효율까지 더 높일 수 있습니다.

### Q7. 방어 드론이 물리 충돌로 발사체를 요격하면 실제 운용 시 드론도 파손되지 않나요?
> **모범 답변:**
> 매우 현실적인 운용 질문입니다. 실제 대드론·대공 방어 체계에는 크게 **① 소모성 하드킬(Hit-to-Kill / 자폭 요격 드론)**과 **② 재사용 근접 무력화(그물 포획, 지향성 파편/전자전 재밍)** 두 가지 운용 개념이 있습니다.
> 본 시뮬레이션은 물리 충돌 또는 거리 임계값(`0.35 m` 이내 진입)을 요격 성공 이벤트로 모델링하고, 반복 군집 테스트의 편의성을 위해 요격 후 드론이 원위치로 복귀하도록 구현했습니다.
> 만약 **소모성 요격 드론 시나리오**를 정밀 모사하고 싶다면, 요격 성공 시 해당 `defender_i`도 함께 Despawn시키고 지상 예비 드론(Reserve Fleet)이 빈 반구 슬롯을 자동 보충하는 방식으로 몇 줄만 수정해 바로 확장할 수 있습니다.
