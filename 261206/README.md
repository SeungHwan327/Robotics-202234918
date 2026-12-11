# 261206 - Nav2, Path Planning & Behavior Tree

2026.12.06

ROS2 Jazzy / Gazebo / TurtleBot3 Burger / RViz2 / Nav2 / AMCL / MPPI / Groot2

이번 수업에서는 이전 실습에서 생성한 지도를 이용하여 로봇을 목표 지점까지 자율주행시키는 Navigation2의 구조를 학습하였다. Global Planner와 Local Planner의 역할, Costmap의 구성 및 장애물 회피 원리, 경로 추종과 MPPI 기반 예측 제어를 살펴보았다. 마지막으로 FSM과 Behavior Tree를 비교하고, 자율주행 과정에서 발생하는 다양한 실패 상황을 처리하기 위한 고수준 의사결정 구조를 학습하였다.

---

# 1. Theory - 이론

## 1.1. Nav2 (Navigation2)

Nav2는 ROS2에서 이동 로봇의 자율주행을 수행하기 위한 패키지 집합이다. 지도를 기반으로 현재 위치와 목표 위치를 파악하고, 안전하게 이동할 수 있는 경로를 계획하며, 주행 중 새롭게 발견되는 장애물에 대응한다.

이전 수업의 SLAM이 위치 추정과 지도 생성을 동시에 수행하는 기술이었다면, 이번 Navigation 실습은 생성된 지도를 불러와 위치를 추정하고 목적지까지 이동하는 과정에 초점을 맞춘다.

Nav2의 일반적인 자율주행 흐름은 다음과 같다.

1. 저장된 지도를 불러오고 AMCL 등을 이용하여 현재 로봇의 위치를 추정한다.
2. RViz2 등을 통해 목표 위치와 방향을 입력한다.
3. Global Costmap을 이용하여 목적지까지의 전체 경로를 계획한다.
4. Local Costmap과 현재 로봇 상태를 기반으로 속도 명령을 계산한다.
5. LiDAR와 Odometry 데이터를 지속적으로 수신하고 주변 환경 변화를 반영한다.
6. 필요한 경우 경로를 재계획하거나 Recovery 행동을 수행한다.
7. 설정된 위치 및 방향 허용 오차를 만족하면 목표 지점에 도착한 것으로 판단한다.

## 1.2. Nav2의 주요 서버

### Planner Server

Planner Server는 현재 위치에서 목표 지점까지 이동할 수 있는 Global Path를 생성하는 서버이다. Global Costmap을 바탕으로 이동 가능한 공간과 장애물 주변 비용을 고려하여 경로를 탐색한다.

이번 실습에서는 NavFn Planner를 사용하며, `use_astar` 파라미터를 변경하여 Dijkstra 또는 A* 방식으로 경로를 탐색할 수 있다.

### Controller Server

Controller Server는 Global Path를 따라가기 위해 로봇이 현재 시점에 수행할 속도 명령을 계산한다. Local Costmap, 현재 위치, 속도 및 경로 정보를 활용하며, 주변 장애물과 로봇의 운동학적 제약도 고려한다.

이번 실습에서는 MPPI Controller가 사용되며 제어 주기는 20 Hz로 설정되어 있다.

### Behavior Server

Behavior Server는 일반적인 경로 추종 과정만으로 해결하기 어려운 상황에 대응하는 행동을 제공한다.

1. Spin: 제자리 회전.
2. BackUp: 후진.
3. DriveOnHeading: 지정된 방향으로 이동.
4. Wait: 일정 시간 대기.
5. AssistedTeleop: 보조 원격 조작.

이러한 행동을 언제 선택하는지는 Behavior Tree 등의 상위 의사결정 구조에 의해 결정된다. Costmap 초기화와 같은 서비스 기반 복구는 Costmap 관련 노드가 제공한다.

### BT Navigator

BT Navigator는 Behavior Tree를 실행하면서 전체 자율주행 흐름을 조정한다. Planner Server와 Controller Server 등의 기능을 조합하고, 실패 상황에서는 설정된 복구 행동을 실행하도록 한다.

경로를 계산하는 알고리즘 자체를 BT Navigator가 구현하는 것이 아니라, 어느 기능을 어떤 순서와 조건으로 실행할지 결정한다는 점이 중요하다.

## 1.3. Action 통신

ROS2 Action은 장시간 수행되는 작업을 요청하고 진행 상황을 전달받으며 필요할 때 취소할 수 있는 통신 방식이다.

1. Goal: 수행할 작업의 목표를 전달한다.
2. Feedback: 작업이 진행되는 동안 중간 상태를 전달한다.
3. Result: 최종 수행 결과를 전달한다.
4. Cancel: 진행 중인 작업의 취소를 요청한다.

자율주행은 목표를 입력한 즉시 완료되지 않으므로 Action이 적합하다. 예를 들어 NavigateToPose Action은 목적지와 방향을 입력받고 이동 과정의 Feedback과 최종 결과를 제공한다.

Nav2 내부에서도 경로 계획 및 경로 추종 등에 Action이 활용된다. 센서 데이터와 속도 명령은 일반적으로 Topic을 사용하고, 즉시 응답이 필요한 설정 및 일부 복구 요청에는 Service가 사용된다.

## 1.4. Lifecycle Node

Lifecycle Node는 ROS2 노드가 초기화, 설정, 활성화 및 종료 과정을 명확한 상태 전이로 관리할 수 있도록 하는 구조이다. Nav2에서는 여러 서버가 올바른 순서로 준비되고 실행되도록 Lifecycle Manager가 관리한다.

### 네 가지 주요 상태

1. Unconfigured: 노드가 생성되었지만 필요한 설정 및 자원 초기화가 완료되지 않은 상태이다.
2. Inactive: 설정이 완료되었지만 실제 Navigation 처리는 활성화되지 않은 상태이다.
3. Active: 정상적인 서비스 및 작업 수행이 가능한 상태이다.
4. Finalized: 종료 전이가 완료되어 더 이상 일반적인 작업을 수행하지 않는 최종 상태이다.

### 여섯 가지 주요 상태 전이

1. Configure: Unconfigured에서 Inactive로 전환한다.
2. Activate: Inactive에서 Active로 전환한다.
3. Deactivate: Active에서 Inactive로 전환한다.
4. Cleanup: Inactive에서 Unconfigured로 되돌린다.
5. Shutdown: 종료 가능한 상태에서 Finalized로 전환한다.
6. Destroy: Finalized 상태의 노드 객체를 제거하는 전이이다.

강의의 여섯 가지 명령에 대한 보충 설명이다. `destroy`는 상태 머신의 개념적 전이이며 다른 전이와 동일하게 `ros2 lifecycle set`에서 항상 호출할 수 있는 명령이라고 볼 수는 없다.

Lifecycle의 목적은 지도, TF 및 센서 등의 준비가 완료되기 전에 Navigation이 시작되는 상황을 줄이고 여러 서버의 시작과 종료를 체계적으로 관리하는 것이다.

---

# 2. Costmap & Global Planning

## 2.1. Costmap (비용 지도)

Costmap은 로봇이 안전하게 이동하기 위해 주변 환경을 2차원 Grid로 표현하고 각 Cell에 이동 비용을 부여한 지도이다.

Occupancy Grid Map이 장애물의 존재 여부 또는 점유 확률을 표현하는 데 초점을 맞춘다면, Costmap은 장애물의 존재뿐 아니라 로봇 크기, 장애물과의 거리, 안전 여유 등을 고려하여 경로 탐색과 충돌 회피에 필요한 비용을 나타낸다.

### Global Costmap

Global Costmap은 일반적으로 전체 지도를 대상으로 Global Planner가 경로를 계획할 때 사용하는 비용 지도이다.

1. `map` 좌표계를 기준으로 관리한다.
2. 정적 지도와 센서 관측 정보를 함께 사용할 수 있다.
3. 목적지까지의 전역 경로를 계산하는 데 사용한다.

### Local Costmap

Local Costmap은 로봇 주변의 제한된 영역을 대상으로 실시간 장애물과 이동 가능 공간을 관리하는 비용 지도이다.

1. 이번 실습에서는 `odom` 좌표계를 기준으로 한다.
2. Rolling Window를 이용하여 로봇의 이동에 따라 지도 영역이 함께 이동한다.
3. Controller의 실시간 장애물 회피 및 속도 명령 계산에 사용한다.
4. 전체 지도보다 작은 영역을 처리하므로 빠른 갱신과 제어에 적합하다.

Local Costmap을 로봇 중심으로 관리한다는 것이 좌표계 자체가 반드시 `base_link`라는 의미는 아니다. 이번 설정의 Local Costmap 기준 프레임은 `odom`이다.

## 2.2. Costmap의 Cost Value

Nav2의 내부 Costmap은 unsigned 8-bit 정수 범위인 0부터 255까지의 값을 이용한다.

1. FREE_SPACE (0): 자유롭게 이동할 수 있는 공간이다.
2. Inflation / Traversable Area (1~252): 장애물 주변의 비용이 부여된 영역이다. 일반적으로 장애물에 가까울수록 비용이 높아진다.
3. INSCRIBED_INFLATED_OBSTACLE (253): 로봇의 내접 반경을 고려할 때 충돌 위험이 높은 영역이다.
4. LETHAL_OBSTACLE (254): 장애물 자체에 해당하는 치명적인 비용 영역이다.
5. NO_INFORMATION (255): 아직 충분한 정보가 없는 공간이다.

Planner는 거리뿐 아니라 Costmap 비용도 고려하므로 비용이 높은 장애물 주변을 피하는 경로를 선택할 수 있다. 단순히 벽에서 무조건 가장 멀리 가는 것이 아니라 전체 이동 비용과 경로의 유효성을 고려한다.

위 숫자는 내부 Costmap 값이며 RViz2 표시 색상이나 `nav_msgs/OccupancyGrid`의 값 체계와 완전히 동일하지 않다. 미관측 공간의 통과 허용 여부는 Planner 설정에도 영향을 받는다.

## 2.3. Costmap Layer

Costmap은 여러 종류의 Layer를 결합하여 환경을 표현한다.

### Static Layer

SLAM 등을 통해 생성하고 저장한 정적 지도를 읽어 기본적인 벽과 장애물 정보를 반영한다.

### Obstacle Layer / Voxel Layer

LiDAR와 같은 센서에서 관측되는 장애물을 Costmap에 반영한다.

Obstacle Layer는 2차원 장애물 표시와 제거를 수행하고, Voxel Layer는 3차원 격자를 이용해 관측을 관리한 뒤 2차원 Costmap에 반영한다.

Marking은 새로운 장애물을 지도에 표시하는 기능이고, Clearing은 센서가 자유 공간으로 관측한 영역에서 오래된 장애물 정보를 제거하는 기능이다. Raytracing을 통해 센서와 측정 지점 사이의 공간을 갱신할 수 있다.

### Inflation Layer

장애물 주변에 거리 기반 비용을 부여하여 로봇이 장애물에 지나치게 가까운 경로를 선택하는 것을 방지한다.

1. `robot_radius`: 원형 Footprint 모델에서 로봇 크기를 나타낸다.
2. `inflation_radius`: 장애물 주변 비용을 확장하는 최대 거리이다.
3. `cost_scaling_factor`: 장애물에서 멀어질 때 비용이 감소하는 정도를 조절한다.

지나치게 큰 반경이나 팽창 영역은 좁은 통로를 지나기 어렵게 만들 수 있고, 너무 작은 값은 안전 여유를 줄일 수 있으므로 환경과 로봇 크기에 맞게 조정해야 한다.

## 2.4. Global Planner와 Global Path

Global Planner는 현재 위치에서 목표 지점까지 이동하기 위한 전체 경로를 계산하는 모듈이다. Global Path는 이 모듈이 계산한 경로 자체를 의미한다.

경로는 여러 개의 Waypoint 또는 Pose로 표현될 수 있으며 Controller는 이를 참조하여 실제 이동 명령을 계산한다.

## 2.5. Dijkstra Algorithm

Dijkstra 알고리즘은 출발 지점에서 각 지점까지의 누적 비용을 계산하고 비용이 가장 작은 후보를 우선 탐색하여 경로를 찾는다.

1. 출발 지점의 비용을 0으로 설정한다.
2. 인접 Cell로 이동할 때의 비용을 계산한다.
3. 현재까지 발견된 가장 낮은 누적 비용을 갱신한다.
4. 목표 지점에 도달할 때까지 탐색을 반복한다.
5. 탐색 결과를 이용하여 전체 경로를 복원한다.

Dijkstra는 음수가 아닌 간선 비용을 사용하는 그래프에서 최소 비용 경로를 찾을 수 있다. 탐색 대상이 넓어지면 계산량과 메모리 사용량이 증가할 수 있다.

강의에서는 BFS와 유사하게 확장되는 형태로 설명하였으나, Dijkstra는 누적 비용을 기준으로 우선 탐색한다. 모든 이동 비용이 동일한 특별한 경우에 BFS와 유사한 결과를 얻을 수 있다.

## 2.6. A* Algorithm

A*는 현재까지 이동한 비용과 목표 지점까지 남은 예상 비용을 함께 고려하는 탐색 알고리즘이다.

$$f(n)=g(n)+h(n)$$

1. g(n): 시작 지점부터 현재 Node까지의 누적 비용.
2. h(n): 현재 Node에서 목표 지점까지 예상되는 비용(Heuristic).
3. f(n): 탐색 우선순위를 결정하기 위한 예상 전체 비용.

대표적인 Heuristic에는 Manhattan Distance와 Euclidean Distance가 있다.

$$d_{Manhattan}=|x_1-x_2|+|y_1-y_2|$$

$$d_{Euclidean}=\sqrt{(x_1-x_2)^2+(y_1-y_2)^2}$$

목적지와 관련된 방향을 우선적으로 탐색하므로 적절한 Heuristic을 사용하면 Dijkstra보다 적은 Node를 탐색할 수 있다. 그러나 실제 성능은 지도와 Heuristic 및 구현 방식에 따라 달라진다.

A*가 항상 Dijkstra보다 덜 최적화된 경로를 생성하는 것은 아니다. 적절한 허용적 Heuristic 및 탐색 조건을 사용하면 최소 비용 경로를 찾을 수 있다.

## 2.7. Frontier Exploration

Frontier Exploration은 미지의 환경에서 Free Cell과 Unknown Cell이 접하는 경계를 활용하여 새로운 영역을 탐색하는 방식이다.

1. Free Cell 주변의 Unknown Cell을 확인하여 Frontier 후보를 생성한다.
2. 거리, 예상 이동 비용, 새롭게 관측할 수 있는 면적 등을 기준으로 목표 지점을 선택한다.
3. Global Planner를 사용하여 목표 지점까지 이동할 경로를 생성한다.
4. Controller를 사용하여 로봇을 Frontier까지 이동시킨다.
5. 센서 관측을 이용하여 지도를 갱신하고 다음 Frontier를 선택한다.

Frontier Exploration은 SLAM과 Navigation을 연결하여 자동으로 지도를 확장하는 데 활용할 수 있다. 이번 수업에서는 탐험 알고리즘을 이론 중심으로 학습하였다.

---

# 3. Local Planning & Path Tracking

## 3.1. Local Planner / Controller

Local Planner 또는 Controller는 현재 로봇 상태와 주변 환경을 고려하여 가까운 구간의 이동 방식과 속도 명령을 계산한다.

1. Local Costmap을 이용하여 주변 장애물을 고려한다.
2. Global Path를 따라가기 위한 선속도와 각속도를 계산한다.
3. 변화하는 환경에 대응하기 위해 빠른 주기로 제어 명령을 갱신한다.
4. 로봇의 운동학적 제약과 속도 및 가속도 제한을 고려한다.

대표적인 알고리즘으로 DWA, DWB, TEB, MPPI가 있다. 이번 실습에서는 Controller Server가 20 Hz로 실행되도록 설정하였다.

Local Path는 Controller가 가까운 구간의 움직임을 결정하기 위해 사용하는 경로를 의미한다. 모든 Controller가 반드시 별도의 Local Path를 출력하는 것은 아니며 속도 명령이나 예측 Trajectory를 직접 계산하기도 한다.

## 3.2. Path와 Trajectory

Path는 공간상에서 로봇이 이동해야 할 위치의 순서를 나타내고, Trajectory는 시간에 따른 위치, 방향, 속도 등의 상태 변화를 포함한다.

강의에서는 격자 경로가 Discrete하고 로봇의 물리적 움직임은 Continuous하다는 차이를 중심으로 설명하였다. Path가 항상 이산적으로 표현되는 것은 아니지만, Nav2에서 전달되는 경로는 일반적으로 여러 Pose의 배열로 표현된다.

Controller는 이러한 이산적인 경로 정보를 이용해 연속적인 실제 움직임을 만들 수 있도록 속도 명령을 주기적으로 계산한다.

## 3.3. Look-Ahead와 Pure Pursuit

Pure Pursuit는 로봇 앞쪽의 목표점(Look-Ahead Point)을 선택하고 해당 지점을 통과하는 원호의 곡률을 이용하여 경로를 추종하는 방법이다.

### 1. 현재 위치 및 가장 가까운 Waypoint 탐색

로봇의 현재 위치와 각 Waypoint 사이의 Euclidean Distance를 계산하여 경로상의 가까운 지점을 찾는다.

### 2. Look-Ahead Point 설정

현재 지점부터 경로를 따라 일정한 거리에 있는 지점을 선택할 수 있다. Look-Ahead Point를 선택하는 방법은 구현에 따라 경로 누적 거리, 로봇 중심의 Look-Ahead 원과 경로의 교점 등을 사용할 수 있다.

### 3. 좌표 변환

선택된 목표점의 좌표를 로봇 기준 좌표계로 변환한다. 로봇의 위치를 (x_r, y_r), 방향을 theta, 목표점을 (x_g, y_g)라고 할 때 다음과 같이 표현할 수 있다.

$$x_b=\cos\theta(x_g-x_r)+\sin\theta(y_g-y_r)$$

$$y_b=-\sin\theta(x_g-x_r)+\cos\theta(y_g-y_r)$$

x_b는 로봇 전후 방향 거리이며 y_b는 좌우 방향 거리이다.

### 4. 곡률 계산

$$\kappa=\frac{2y_b}{x_b^2+y_b^2}$$

좌측이 양의 y축인 좌표계에서 곡률이 양수이면 좌회전 방향, 음수이면 우회전 방향이다. 분모는 x_b²와 y_b²의 합 전체이다. 목표점이 로봇과 같은 위치일 경우에는 별도의 예외 처리가 필요하다.

### 5. 선속도 및 각속도 계산

선속도를 v, 곡률을 kappa라고 하면 각속도는 다음과 같다.

$$\omega=v\kappa$$

바퀴 간격이 L인 Differential Drive 로봇의 좌우 바퀴 선속도는 다음과 같이 계산할 수 있다.

$$v_l=v-\frac{L}{2}\omega$$

$$v_r=v+\frac{L}{2}\omega$$

바퀴 반지름으로 나누면 각 바퀴의 각속도로 변환할 수 있다.

## 3.4. Look-Ahead Distance 조정

Look-Ahead Distance가 너무 짧으면 로봇이 가까운 Waypoint에 민감하게 반응하여 지그재그 움직임이나 불안정한 회전이 발생할 수 있다.

Look-Ahead Distance가 너무 길면 멀리 있는 목표점을 따라가려는 과정에서 급커브의 안쪽을 가로지르거나 원래 경로에서 크게 벗어날 수 있다.

U자 형태와 같이 서로 가까운 경로 구간이 여러 개 존재할 경우에는 잘못된 구간의 Look-Ahead Point가 선택될 가능성도 있다.

1. Look-Ahead Distance를 줄여 가까운 경로 구간을 우선 참조한다.
2. 진행 방향과 목표점의 방향 Vector를 비교한다.
3. 로봇의 속도 및 경로 곡률에 따라 Adaptive Look-Ahead를 적용한다.
4. 최근 경로 진행 위치를 고려하여 이미 지나간 구간으로 목표가 이동하는 것을 방지한다.

Pure Pursuit는 경로 추종 원리를 이해하기 위한 이론 내용이며, 이번 실습의 실제 Controller Plugin은 MPPI이다.

## 3.5. DWA / DWB (Dynamic Window Approach)

DWA는 현재 로봇의 속도와 가속도 제한을 고려하여 일정 시간 동안 실행 가능한 속도 조합을 샘플링하고 각각의 예상 이동 경로를 평가한다.

1. 현재 선속도와 각속도를 확인한다.
2. 운동학적 제약을 만족하는 속도 조합을 샘플링한다.
3. 각 조합을 실행했을 때의 미래 Trajectory를 예측한다.
4. 장애물과의 거리, 목표 지점 방향, 경로 추종 정도 등을 평가한다.
5. 점수가 좋은 속도 명령을 선택한다.

DWB는 Nav2에서 활용할 수 있는 Critic 기반의 DWA 계열 Controller이다.

비교적 직관적으로 구성할 수 있지만 짧은 예측 범위와 평가 기준에 따라 좁은 통로나 막다른 공간에서 Local Minimum에 빠질 수 있다.

## 3.6. TEB (Timed Elastic Band)

TEB는 경로를 연결된 고무줄과 유사하게 모델링하고 장애물 회피, 경로 길이, 움직임의 부드러움, 시간 및 운동학적 제약을 함께 고려하여 Trajectory를 최적화하는 방식이다.

장애물은 경로를 밀어내는 효과를 갖고, 경로 길이와 시간에 대한 비용은 불필요하게 길고 굴곡진 움직임을 줄이도록 유도한다.

제자리 회전이 어려운 로봇에도 운동학적 제약에 적합한 매끄러운 궤적을 제공할 수 있지만, 비선형 최적화에 필요한 계산 부담을 고려해야 한다. 이번 실습에는 TEB Plugin이 설정되어 있지 않다.

---

# 4. MPPI (Model Predictive Path Integral)

## 4.1. MPPI의 기본 개념

MPPI는 예측 제어와 확률적 샘플링을 결합하여 미래의 로봇 움직임을 평가하고 현재 실행할 제어 입력을 결정하는 방식이다.

기존 제어 입력에 Noise를 추가하여 여러 후보 제어 시퀀스를 생성하고, 각각에 대하여 운동 모델을 이용해 미래 Trajectory를 예측한다.

1. 이전 제어 입력 또는 초기 제어 시퀀스를 준비한다.
2. 무작위 Noise를 추가하여 여러 후보 제어 시퀀스를 생성한다.
3. 로봇의 운동 모델을 적용해 각 후보 Trajectory를 예측한다.
4. 여러 Critic으로 후보 Trajectory의 Cost를 계산한다.
5. 낮은 Cost의 후보가 더 크게 기여하도록 가중치를 적용하여 제어 시퀀스를 갱신한다.
6. 첫 번째 제어 입력을 실행하고 다음 제어 주기에 같은 과정을 반복한다.

이러한 Receding Horizon 구조를 통해 센서 관측과 환경 변화에 계속 대응할 수 있다.

MPPI는 비선형 운동 모델과 비용을 직접 다룰 수 있으며 일반적인 미분 기반 비선형 최적화 문제를 매 주기 직접 푸는 대신 샘플링 기반으로 제어 입력을 개선한다. 다만 실제 연산량은 후보 수와 예측 구간에 따라 상당히 커질 수 있다.

MPPI는 벡터화 연산이나 병렬화를 활용할 수 있다. GPU 사용 여부는 실행 환경에 따라 달라진다. DWB와 MPPI의 차이는 짧은 미래와 긴 미래를 비교하는 방식으로 이해할 수 있으며, 실제 예측 길이는 각 Controller의 설정에 따라 달라진다.

## 4.2. MPPI Critic

Critic은 후보 Trajectory가 얼마나 적합한지 Cost를 계산하는 평가 기준이다.

### ConstraintCritic

속도 등의 운동 모델 제약을 위반하는 후보를 평가한다.

### CostCritic

Costmap의 비용을 활용하여 장애물 주변의 위험한 이동이나 충돌 가능성이 높은 Trajectory에 불이익을 부여한다.

### GoalCritic

목표 지점과 Trajectory 사이의 거리를 평가하여 목적지에 도달하도록 유도한다.

### GoalAngleCritic

목표 지점에서 요구되는 로봇의 최종 방향(Yaw)에 가까워지도록 평가한다.

### PathAlignCritic

후보 Trajectory가 Global Path와 얼마나 잘 정렬되는지 평가한다.

### PathFollowCritic

Global Path상에서 진행해야 할 지점을 향하도록 유도하고 경로 추종 진행 정도를 평가한다.

### PathAngleCritic

로봇의 진행 방향과 Global Path의 진행 방향 관계를 평가한다.

### PreferForwardCritic

가능한 경우 후진보다 전진하는 움직임을 선호하도록 유도한다.

## 4.3. Critic의 Weight와 Power

Critic의 `cost_weight`는 해당 평가 기준의 상대적 영향력을 조절하고 `cost_power`는 비용의 증가 형태를 조절하는 파라미터이다.

강의에서는 Weight 0.0~20.0 및 Power 1 또는 2의 예를 이용해 설명하였다. 이는 튜닝 예시이며 모든 Critic에 동일하게 적용되는 절대적인 허용 범위는 아니다.

개념적으로 원래 비용 c에 가중치 및 거듭제곱을 적용한 페널티를 생각할 수 있다. 실제 계산 순서와 적용 조건은 각 Critic 구현에 따라 다르다. `cost_power: 1`은 기본적인 선형 페널티 형태를, 2는 큰 위반에 더 큰 불이익을 주는 형태를 이해하는 데 유용하다.

CostCritic의 Weight를 높이면 안전성 관련 비용의 영향력이 증가할 수 있지만 좁은 통로에서 불필요하게 멈출 수 있다. PathAlignCritic의 영향력이 너무 강하면 장애물을 피하기 위해 Global Path에서 벗어나야 하는 경우에도 경로에 지나치게 붙으려 할 수 있다.

따라서 한 가지 값을 무조건 크게 설정하기보다는 목적지 도달, 안전성, 이동의 부드러움과 계산 성능 사이의 균형이 중요하다.

---

# 5. Decision Making & Behavior Tree

## 5.1. FSM (Finite State Machine)

FSM은 로봇의 동작을 State와 Transition으로 표현하는 그래프 기반의 의사결정 방식이다.

예를 들어 MOVE, TURN, STOP 상태를 정의하고 장애물 발견, 회전 완료 등의 조건에 따라 다른 상태로 전환하도록 구성할 수 있다.

1. State: 현재 시스템의 동작 상태이다.
2. Transition: 상태가 변경되는 조건과 과정이다.
3. Event: 상태 전이를 발생시키는 사건 또는 입력이다.

FSM은 순차적인 동작이나 상태가 제한적인 시스템에서는 이해하고 구현하기 쉽다. 그러나 상태와 전이 조건이 증가하면 관리해야 하는 관계가 급격하게 늘어날 수 있다.

## 5.2. Behavior Tree (BT)

Behavior Tree는 조건에 따라 행동을 선택하고 실행하는 계층적인 Tree 구조이다.

여러 행동을 독립적인 Node로 정의하고 Control Node로 실행 순서를 조정할 수 있으므로 복잡한 예외 상황과 Recovery 로직을 구조적으로 관리하기에 유리하다.

Nav2에서 Behavior Tree는 단순한 시각화 결과물이 아니라 실제 Navigation 흐름을 결정하는 실행 구조이다. Groot2로 구성한 Tree는 XML로 저장할 수 있으며, Nav2의 BT Navigator가 XML을 읽고 실행한다.

### Node의 종류

1. Action Node: 경로 계산, 이동, 회전, 대기 등 실제 행동을 실행한다.
2. Condition Node: 특정 조건을 검사하고 성공 또는 실패를 반환한다.
3. Composite / Control Node: 여러 Child Node의 실행 순서와 결과를 관리한다.
4. Decorator Node: 하나의 Child Node의 실행 빈도, 횟수 또는 반환 상태 등을 제어한다.

Composite의 대표적인 예로 Selector, Sequence, Parallel이 있으며, Decorator에는 Inverter, Repeater, Retry, Succeeder 등의 형태가 있다. 구체적인 노드 명칭은 라이브러리 및 버전에 따라 다를 수 있다.

## 5.3. Tick과 반환 상태

Tick은 Behavior Tree에서 Node를 실행 또는 평가하기 위한 호출 단위이다. Root에서 시작한 Tick이 제어 구조에 따라 Child Node에 전달된다.

1. SUCCESS: 행동 또는 조건 평가가 성공하였다.
2. FAILURE: 행동이 실패하였거나 조건을 만족하지 못하였다.
3. RUNNING: 행동이 진행 중이며 다음 Tick에서 계속 평가할 필요가 있다.

위 세 상태는 강의에서 다룬 핵심 상태이며 BehaviorTree.CPP에는 IDLE이나 SKIPPED 등 추가적인 내부 상태도 존재할 수 있다.

부모 Node는 Child가 반환한 상태를 바탕으로 다음 Child를 실행할지, 현재 행동을 계속 진행할지, 상위 Node에 성공 또는 실패를 전달할지 결정한다.

## 5.4. Selector / Fallback

Selector는 왼쪽 Child부터 순서대로 평가하며 성공할 수 있는 대안 행동을 선택한다. BehaviorTree.CPP와 Nav2에서는 Fallback이라는 이름을 사용한다.

1. Child가 FAILURE를 반환하면 다음 Child를 실행한다.
2. Child가 SUCCESS를 반환하면 Fallback도 SUCCESS를 반환한다.
3. Child가 RUNNING을 반환하면 Fallback도 RUNNING을 반환하고 뒤쪽 Child는 실행하지 않는다.
4. 모든 Child가 FAILURE를 반환하면 Fallback도 FAILURE를 반환한다.

일반 Fallback에서는 RUNNING 중인 Child의 위치를 기억하여 다음 Tick에서 계속 평가한다. Reactive Fallback과 실행 방식에 차이가 있다.

## 5.5. Sequence

Sequence는 여러 Child를 왼쪽부터 순서대로 실행하여 모든 작업을 성공시키는 구조이다.

1. Child가 SUCCESS를 반환하면 다음 Child를 실행한다.
2. Child가 FAILURE를 반환하면 Sequence도 즉시 FAILURE를 반환한다.
3. Child가 RUNNING을 반환하면 Sequence도 RUNNING을 반환한다.
4. 모든 Child가 SUCCESS를 반환하면 Sequence도 SUCCESS를 반환한다.

Sequence는 모든 Child가 실패할 때까지 기다리는 것이 아니라 하나의 Child가 실패하는 순간 FAILURE를 반환한다.

일반 Sequence는 RUNNING 중인 Child부터 이어서 실행하며, 실패 후의 재실행 방식은 Sequence의 종류에 따라 달라질 수 있다.

## 5.6. Parallel

Parallel은 여러 Child를 같은 Tick에 평가할 수 있는 제어 구조이다.

1. 성공한 Child의 수가 설정된 Success Threshold에 도달하면 SUCCESS를 반환한다.
2. 실패한 Child의 수가 설정된 Failure Threshold에 도달하면 FAILURE를 반환한다.
3. 완료 조건을 만족하지 못하면 RUNNING을 반환한다.

Parallel은 여러 행동이 논리적으로 함께 진행될 수 있다는 뜻이며, 반드시 별도의 운영체제 Thread에서 동시에 실행된다는 의미는 아니다. 실제 Child Tick 순서는 구현에 따라 존재할 수 있다.

## 5.7. Reactive Fallback & Reactive Sequence

Reactive Fallback은 다음 Tick에서 우선순위가 높은 첫 Child부터 다시 평가한다. 앞쪽 조건이 새롭게 SUCCESS 또는 RUNNING을 반환하면 뒤쪽에서 실행 중이던 행동을 중단할 수 있다.

예를 들어 Recovery 행동을 수행하던 도중 새로운 목표 지점이 입력되었다면, GoalUpdated와 같은 앞쪽 조건을 검사하여 Recovery를 중단하고 새로운 목표에 대응할 수 있다.

Reactive Sequence 역시 매 Tick마다 앞쪽 Child부터 다시 평가한다. 따라서 진행 중인 행동보다 앞에 있는 안전 조건이 실패하면 뒤쪽 행동을 중단할 수 있다.

Reactive 구조는 항상 모든 Child를 실행하는 것이 아니라, 매 Tick에서 앞쪽부터 재평가하고 해당 제어 노드의 종료 조건을 만족할 때까지 진행한다.

## 5.8. PipelineSequence

PipelineSequence는 Nav2에서 이전 단계와 이후 단계의 작업을 파이프라인처럼 진행할 수 있도록 구성된 Control Node이다.

일반적인 Reactive Sequence에서는 앞쪽 작업이 RUNNING을 반환할 때 뒤쪽 작업으로 진행하지 않는다. PipelineSequence는 이미 뒤쪽 작업까지 실행한 적이 있다면 앞쪽 작업을 다시 Tick하면서 뒤쪽 작업도 계속 진행할 수 있다.

1. 처음에는 경로 계획에 성공해야 경로 추종을 시작한다.
2. 경로 추종이 RUNNING 상태인 동안에도 앞쪽 경로 계획 노드를 다시 평가할 수 있다.
3. 새 경로가 계산되면 Controller가 갱신된 경로를 사용하도록 구성할 수 있다.
4. 앞쪽 또는 뒤쪽 작업이 실패할 경우 상위 트리로 FAILURE를 전달할 수 있다.

이를 통해 자율주행 중 경로 재계획 때문에 이동이 매번 중단되는 상황을 줄일 수 있다. 이 구조는 별도의 Thread를 생성하는 기능 자체가 아니라 Node들의 Tick과 상태를 조정하는 기능이다.

## 5.9. RecoveryNode

RecoveryNode는 정확히 두 개의 Child로 구성되는 Nav2 Control Node이다.

1. 첫 번째 Child: 정상적으로 수행할 Main Action.
2. 두 번째 Child: Main Action 실패 시 수행할 Recovery Action.

Main Action이 성공하면 RecoveryNode도 성공한다. Main Action이 실패하면 설정된 재시도 횟수 범위에서 Recovery Action을 실행하고, Recovery가 성공하면 Main Action을 다시 실행한다.

Recovery Action이 실패하거나 재시도 한도를 초과하면 FAILURE를 반환한다. 따라서 무한한 복구 반복을 방지할 수 있다.

예를 들어 경로 계획에 실패했을 때 Global Costmap을 초기화하고 경로 계획을 다시 시도하도록 구성할 수 있다.

## 5.10. RoundRobin

RoundRobin은 여러 Recovery 행동을 정해진 순서에 따라 돌아가며 시도할 수 있는 Nav2 Control Node이다.

1. Child가 RUNNING을 반환하면 해당 Child를 계속 실행한다.
2. Child가 SUCCESS를 반환하면 RoundRobin도 SUCCESS를 반환하고 다음 실행을 위한 Child 인덱스를 진행시킨다.
3. Child가 FAILURE를 반환하면 다른 Child를 시도할 수 있다.
4. 모든 대안이 실패하면 FAILURE를 반환할 수 있다.

강의에서 다음 Tick에 다음 Child로 이동한다고 설명하였으나, 실패한 Child의 다음 대안은 구현에 따라 같은 Tick에서 시도될 수도 있다. 상위 RecoveryNode가 성공한 복구 후 정상 Navigation을 재시도하도록 구성하는 것이 중요하다.

## 5.11. Groot2와 XML

Groot2는 Behavior Tree의 Node와 연결 관계를 시각적으로 편집하는 도구이다. 작성한 Behavior Tree를 XML로 저장하면 Nav2가 해당 파일을 불러와 실제로 실행할 수 있다.

강의에서는 Editor 설정에서 비어 있는 포트를 XML에서 생략하는 `Always omit ports in the XML, if the field in the editor is left empty` 옵션을 사용하는 것을 다루었다.

현재 `nav2_params.yaml`에는 별도의 사용자 정의 BT 경로가 지정되어 있지 않으므로 기본 Nav2 Behavior Tree를 사용하도록 구성되어 있다.

---

# 6. Practice - 실습

## 6.1. 실습 개요

이번 실습은 기존 `6_gazebo` 패키지의 Custom World를 활용하고, `9_navigation` 패키지에서 TurtleBot3 Burger를 생성한 뒤 `10_costmap`의 Navigation 설정을 사용하여 자율주행을 구성하는 방식이다.

1. Gazebo의 `custom_world.world` 환경을 실행한다.
2. TurtleBot3 Burger 모델을 지정된 위치에 생성한다.
3. ROS-Gazebo Bridge를 이용하여 센서 정보와 속도 명령을 연결한다.
4. 저장된 지도와 AMCL을 사용하여 로봇의 위치를 추정한다.
5. Global Costmap과 Local Costmap을 생성한다.
6. NavFn Planner를 사용하여 Global Path를 계산한다.
7. MPPI Controller로 예측 Trajectory와 이동 명령을 계산한다.
8. RViz2에서 로봇 위치, 지도, Costmap, 경로 등을 확인한다.

## 6.2. 파일 및 패키지 구성

`9_navigation`은 Gazebo 환경과 로봇 모델을 구성하고, `10_costmap`은 Nav2 설정과 실행을 담당한다. 다음은 Launch에서 참조하는 경로를 기준으로 정리한 Workspace 구성 예시이다.

```text
colcon_ws/
├── map/
│   ├── custom_world.yaml
│   └── 지도 이미지 파일
└── src/
    ├── 6_gazebo/
    │   └── worlds/
    │       └── custom_world.world
    ├── 9_navigation/
    │   ├── launch/
    │   │   ├── my_nav_world.launch.py
    │   │   └── spawn_my_burger_edit.launch.py
    │   ├── config/
    │   │   └── turtlebot3_burger_bridge.yaml
    │   └── models/
    │       └── turtlebot3_burger/
    │           ├── model.sdf
    │           ├── model-1_4.sdf
    │           └── model.config
    └── 10_costmap/
        ├── config/
        │   └── nav2_params.yaml
        └── launch/
            └── nav_bringup_costmap.launch.py
```

RViz 설정 파일 3개는 원하는 위치에 저장하고 `rviz2 -d` 옵션으로 불러올 수 있다. 모델 및 Bridge 설정 파일은 Launch에서 참조하는 파일명과 경로에 맞춰 배치한다.

---

# 7. Navigation Environment (9_navigation)

## 7.1. my_nav_world.launch.py

Gazebo Custom World, TurtleBot3 Burger 생성 및 Robot State Publisher를 하나의 Launch 파일로 실행하기 위한 파일이다.

### Gazebo 환경

```python
world = os.path.join(
    get_package_share_directory('6_gazebo'),
    'worlds',
    'custom_world.world'
)
```

`6_gazebo`에 설치된 Custom World를 불러오고 `ros_gz_sim`의 `gz_sim.launch.py`를 사용하여 Gazebo 서버와 GUI를 각각 실행한다.

서버에는 `-r -s -v2` 옵션을 전달한다. `-r`은 즉시 시뮬레이션 시작, `-s`는 서버 실행, `-v2`는 로그 상세 수준을 지정한다. GUI에는 `-g -v2`를 전달한다.

### 초기 위치

```python
use_sim_time = LaunchConfiguration('use_sim_time', default='true')
x_pose = LaunchConfiguration('x_pose', default='-2.0')
y_pose = LaunchConfiguration('y_pose', default='-0.5')
```

기본 초기 위치는 x = -2.0 m, y = -0.5 m이며, 로봇 생성 Launch에 전달된다.

Gazebo의 실제 초기 위치와 RViz2에서 AMCL에 입력하는 Initial Pose는 서로 다른 개념이다. 전자는 실제 시뮬레이션 모델 위치이며, 후자는 로봇이 추정할 초기 위치이다.

### Robot State Publisher 및 Spawn Launch

TurtleBot3 기본 `robot_state_publisher.launch.py`를 실행하여 로봇의 링크와 관절에 관한 TF를 발행하고, `9_navigation`의 `spawn_my_burger_edit.launch.py`를 실행하여 사용자 패키지의 로봇 모델을 생성한다.

`GZ_SIM_RESOURCE_PATH`에는 TurtleBot3 Gazebo 모델 리소스 경로를 추가한다.

이 파일 자체는 Nav2나 AMCL을 실행하지 않는다. Navigation Stack은 별도의 Bringup Launch를 사용하여 실행해야 한다.

## 7.2. spawn_my_burger_edit.launch.py

이 파일은 `9_navigation`에 보존된 로봇 모델과 Bridge 설정을 사용하는 Launch 파일이다.

```python
TURTLEBOT3_MODEL = os.environ['TURTLEBOT3_MODEL']
model_folder = 'turtlebot3_' + TURTLEBOT3_MODEL
```

환경 변수로 로봇 모델을 선택한다. Burger 모델을 사용하려면 실행 전에 `TURTLEBOT3_MODEL=burger`를 설정해야 한다.

### 로봇 생성

`ros_gz_sim` 패키지의 `create` 실행 파일을 사용한다.

1. `-name`: Gazebo에 생성되는 로봇의 이름.
2. `-file`: `9_navigation/models/turtlebot3_burger/model.sdf`의 경로.
3. `-x`, `-y`: 로봇의 초기 위치.
4. `-z`: 0.01 m로 설정된 초기 높이.

파일 내부 변수명은 `urdf_path`이지만 실제로 전달하는 파일은 SDF이다.

### ROS-Gazebo Bridge

`ros_gz_bridge`의 `parameter_bridge`를 실행하고 다음 경로의 YAML 설정을 전달한다.

```text
9_navigation/config/turtlebot3_burger_bridge.yaml
```

이 설정으로 Gazebo와 ROS2 사이의 Topic을 연결한다. Burger가 아닌 모델의 경우에만 `/camera/image_raw` Image Bridge를 실행하도록 조건이 설정되어 있다.

## 7.3. turtlebot3_burger_bridge.yaml

ROS2와 Gazebo가 서로 다른 메시지 타입을 사용하는 문제를 해결하기 위한 Bridge 설정이다.

1. `/clock`: Gazebo의 시뮬레이션 시간을 ROS2로 전달한다. `rosgraph_msgs/msg/Clock`과 `gz.msgs.Clock`을 연결한다.
2. `/joint_states`: 로봇 관절 상태를 ROS2로 전달한다. `sensor_msgs/msg/JointState`와 `gz.msgs.Model`을 연결한다.
3. `/odom`: 로봇의 Odometry를 ROS2로 전달한다. `nav_msgs/msg/Odometry`와 `gz.msgs.Odometry`를 연결한다.
4. `/cmd_vel`: ROS2의 속도 명령을 Gazebo로 전달한다. `geometry_msgs/msg/Twist`와 `gz.msgs.Twist`를 연결한다.
5. `/imu`: IMU 데이터를 ROS2로 전달한다. `sensor_msgs/msg/Imu`와 `gz.msgs.IMU`를 연결한다.
6. `/scan`: LiDAR 데이터를 ROS2로 전달한다. `sensor_msgs/msg/LaserScan`과 `gz.msgs.LaserScan`을 연결한다.

### 261205 실습과의 차이

261205 실습에서는 `/cmd_vel`에 `TwistStamped`를 사용했지만 이번 실습에서는 `Twist`를 사용하도록 설정하였다.

```yaml
- ros_topic_name: "cmd_vel"
  gz_topic_name: "cmd_vel"
  ros_type_name: "geometry_msgs/msg/Twist"
  gz_type_name: "gz.msgs.Twist"
  direction: ROS_TO_GZ
```

속도 명령을 발행하는 Nav2의 메시지 타입과 Bridge에서 구독하는 타입이 일치해야 로봇이 실제로 이동한다. 따라서 실행 환경에서 `/cmd_vel`의 타입을 확인하는 것이 중요하다.

이번 파일에는 `/tf` Bridge 항목이 명시적으로 포함되어 있지 않다. 실제 `odom -> base_footprint` 변환이 ROS2에 존재하는지는 TF 도구로 확인해야 하며, 다른 노드가 해당 TF를 발행하지 않는다면 별도 연결 또는 구성이 필요할 수 있다.

## 7.4. model.sdf

Gazebo Sim에서 사용할 TurtleBot3 Burger의 물리적 모델과 센서 및 구동 시스템을 정의한다.

`model.sdf`는 SDF 1.8 형식을 사용한다.

### Differential Drive

```xml
<wheel_separation>0.160</wheel_separation>
<wheel_radius>0.033</wheel_radius>
<max_linear_acceleration>1.0</max_linear_acceleration>
<odom_publisher_frequency>30</odom_publisher_frequency>
```

1. Wheel Separation: 좌우 바퀴 사이 거리 0.160 m.
2. Wheel Radius: 바퀴 반지름 0.033 m.
3. 최대 선가속도 설정: 1.0 m/s².
4. Odometry 발행 주기: 30 Hz.

`gz-sim-diff-drive-system`은 `cmd_vel`을 받아 바퀴를 제어하고 `odom`을 출력하도록 구성되어 있다. TF 관련 프레임은 `odom`과 `base_footprint`이며 Gazebo TF Topic 설정은 `/tf`이다.

### LiDAR 및 IMU

1. LiDAR: `gpu_lidar` 타입이며 5 Hz로 갱신된다. 측정 범위는 0.12~3.5 m, 거리 해상도는 0.015 m로 정의되어 있다.
2. IMU: 200 Hz로 갱신되도록 설정되어 있다. 각속도와 선가속도에 Gaussian Noise를 적용하는 항목이 존재한다.
3. Joint State Publisher: 바퀴 관절 상태를 `joint_states` Topic으로 전달한다.

`model.sdf`는 261205 실습과 동일한 모델을 사용한다. 이전에 구성한 로봇 모델을 Navigation 패키지에서 재사용하는 구조이다.

## 7.5. model-1_4.sdf

SDF 1.4 형식과 Gazebo Classic 계열 Plugin을 사용하는 TurtleBot3 Burger 모델 정의 파일이다.

1. `libgazebo_ros_diff_drive.so`: Differential Drive 제어.
2. `libgazebo_ros_imu_sensor.so`: IMU 데이터 발행.
3. `libgazebo_ros_ray_sensor.so`: LaserScan 발행.
4. `libgazebo_ros_joint_state_publisher.so`: 관절 상태 발행.

바퀴 간격은 0.160 m이고 바퀴 지름은 0.066 m이다. LiDAR는 360개 수평 샘플과 5 Hz 갱신 주기를 사용하도록 정의되어 있다.

이번 `spawn_my_burger_edit.launch.py`가 직접 참조하는 모델은 `model.sdf`이므로, `model-1_4.sdf`는 함께 보존된 별도 모델 정의이며 현재 Launch에서 직접 실행되는 파일은 아니다.

## 7.6. model.config

Gazebo 모델의 메타데이터 및 SDF 파일 정보를 정의한다.

모델 이름은 TurtleBot3(Burger), 모델 버전은 2.0이며 `model-1_4.sdf`와 `model.sdf`의 등록 정보가 포함되어 있다.

`model.config`에는 `model.sdf`가 SDF 1.5로 등록되어 있지만 모델 파일 자체는 SDF 1.8을 사용한다. 이번 Launch에서는 `model.sdf`를 직접 지정한다. 다른 환경에서 모델을 불러올 때는 SDF 버전 호환성을 확인해야 한다.

---

# 8. Nav2 Configuration (10_costmap)

## 8.1. nav_bringup_costmap.launch.py

Nav2의 기본 Bringup 구조를 활용하면서 `10_costmap/config/nav2_params.yaml`을 기본 설정으로 사용하도록 구성한 Launch 파일이다.

### Launch Argument

1. `namespace`: ROS2 Namespace. 기본값은 빈 문자열이다.
2. `use_namespace`: Namespace 적용 여부. 기본값은 false이다.
3. `slam`: SLAM 실행 여부. 기본값은 False이다.
4. `map`: 불러올 지도 YAML의 전체 경로이다.
5. `use_localization`: Localization 실행 여부. 기본값은 True이다.
6. `use_sim_time`: 시뮬레이션 시간 사용 여부. 기본값은 false이므로 Gazebo 실행 시 true를 지정한다.
7. `params_file`: 기본값은 `10_costmap/config/nav2_params.yaml`이다.
8. `autostart`: Navigation Stack 자동 활성화 여부. 기본값은 true이다.
9. `use_composition`: Nav2 Component Container 사용 여부. 기본값은 True이다.
10. `use_respawn`: Composition을 사용하지 않는 경우 종료된 노드의 재실행 여부. 기본값은 False이다.
11. `log_level`: 로그 상세 수준. 기본값은 info이다.

### 파라미터 및 Namespace 관리

`ReplaceString`과 `RewrittenYaml`을 이용하여 Namespace에 대응하는 YAML 변환을 구성한다. `ParameterFile`을 통해 설정을 Component Container에 전달하며 `/tf`, `/tf_static`을 상대 이름으로 Remapping한다.

### Localization 및 Navigation 실행

1. `slam`과 `use_localization`이 모두 참이면 `slam_launch.py`를 포함한다.
2. `slam`이 거짓이고 `use_localization`이 참이면 `localization_launch.py`를 포함한다.
3. `navigation_launch.py`를 포함하여 Navigation 관련 노드를 실행한다.

기본 설정에서는 저장된 지도를 기반으로 Localization을 실행하고 Navigation Stack을 시작한다. Gazebo와 RViz2는 이 Launch 파일에서 직접 실행하지 않는다.

## 8.2. nav2_params.yaml - AMCL

AMCL은 이전 SLAM 실습에서 생성된 지도를 사용하여 로봇의 위치를 추정한다.

```yaml
base_frame_id: "base_footprint"
global_frame_id: "map"
odom_frame_id: "odom"
min_particles: 500
max_particles: 2000
robot_model_type: "nav2_amcl::DifferentialMotionModel"
laser_model_type: "likelihood_field"
resample_interval: 1
update_min_a: 0.2
update_min_d: 0.25
scan_topic: scan
```

1. Particle 수는 500~2000 사이에서 조절하도록 설정한다.
2. Differential Motion Model을 이용하여 로봇의 이동을 모델링한다.
3. Likelihood Field Model을 이용하여 지도와 LiDAR 관측의 일치 정도를 평가한다.
4. `update_min_a: 0.2`와 `update_min_d: 0.25`는 각각 위치 추정 갱신을 위한 회전 및 이동 기준이다.
5. `resample_interval: 1`은 갱신과 관련한 Resampling 간격을 설정한다.
6. `tf_broadcast: true`로 Localization 관련 TF 발행을 활성화한다.

`recovery_alpha_fast`와 `recovery_alpha_slow`는 모두 0.0으로 설정되어 있다. 이 값은 적응적 랜덤 Particle 주입을 위한 관련 설정이므로, 잘못된 초기 위치에서 자동 복구가 항상 이루어질 것이라고 단정할 수 없다.

## 8.3. nav2_params.yaml - BT Navigator

```yaml
global_frame: map
robot_base_frame: base_link
odom_topic: /odom
bt_loop_duration: 10
navigators: ["navigate_to_pose", "navigate_through_poses"]
```

BT Navigator는 단일 목적지와 다중 Pose를 경유하는 Navigation 기능을 사용하도록 구성되어 있다.

`bt_loop_duration: 10`은 Behavior Tree 실행 루프의 주기 설정(밀리초)이며 Controller 주기 20 Hz와는 별개의 설정이다.

오류 코드 공유 이름으로 `compute_path_error_code`와 `follow_path_error_code`가 설정되어 있다.

현재 파일에는 `default_nav_to_pose_bt_xml`과 `default_nav_through_poses_bt_xml`에 대한 주석만 존재하며 별도의 사용자 정의 XML 경로는 지정되지 않았다.

이후 프로젝트 #2에서는 `nav_to.xml`을 작성하고 `nav2_params.yaml`에 해당 BT 파일 경로를 설정한다.

## 8.4. nav2_params.yaml - Planner Server

```yaml
expected_planner_frequency: 20.0
planner_plugins: ["GridBased"]
costmap_update_timeout: 1.0
GridBased:
  plugin: "nav2_navfn_planner::NavfnPlanner"
  tolerance: 0.5
  use_astar: false
  allow_unknown: true
```

이번 실습은 NavFn Planner를 사용하고 `use_astar: false`이므로 Dijkstra 방식으로 경로를 계산하도록 설정되어 있다.

A* 방식을 비교하려면 `use_astar: true`로 변경하고 같은 지도, 시작 위치 및 목적지에서 계획 결과를 관찰할 수 있다.

`allow_unknown: true`는 미관측 영역을 허용하는 탐색 설정이다. `tolerance: 0.5`는 지정한 목표 위치로 직접 경로를 생성하기 어려운 경우 고려할 허용 범위이다.

`expected_planner_frequency: 20.0`은 Planner의 기대 성능 관련 설정이며, 실제 경로 재계획 요청을 20 Hz로 발생시키는 설정은 아니다. 경로 재계획 주기는 BT의 구성 등에 따라 결정된다.

## 8.5. nav2_params.yaml - Controller Server

```yaml
controller_frequency: 20.0
costmap_update_timeout: 0.30
failure_tolerance: 0.3
controller_plugins: ["FollowPath"]
```

`FollowPath`라는 이름의 Controller Plugin에 MPPI를 사용한다. 20 Hz는 약 0.05초마다 제어 명령을 계산하는 설정이다.

### Progress Checker

```yaml
required_movement_radius: 0.5
movement_time_allowance: 10.0
```

정해진 시간 안에 요구되는 이동량을 만족하는지 확인하여 로봇이 정상적으로 진행하지 못하는 상황을 판단한다.

### Goal Checker

```yaml
xy_goal_tolerance: 0.25
yaw_goal_tolerance: 0.25
stateful: True
```

목표 위치 허용 오차는 0.25 m, 방향 허용 오차는 0.25 rad이다. 이러한 허용 범위를 활용하여 목적지 도달 여부를 판단한다.

## 8.6. nav2_params.yaml - MPPI Controller

```yaml
plugin: "nav2_mppi_controller::MPPIController"
time_steps: 56
model_dt: 0.05
batch_size: 2000
iteration_count: 1
motion_model: "DiffDrive"
```

### 예측 구간 및 샘플링

`time_steps`는 예측 시간 단계의 개수이며 `model_dt`는 단계 사이의 시간 간격이다.

$$T_{horizon}=56\times0.05=2.8\text{ s}$$

즉, 현재 설정은 약 2.8초 동안의 미래 움직임을 예측한다.

`batch_size: 2000`은 한 번의 샘플링 반복에서 2000개의 후보 제어 시퀀스를 평가하도록 설정한다. `iteration_count: 1`이므로 제어 주기마다 한 번의 최적화 반복을 수행하도록 구성되어 있다. 이는 설정값 기준이며 실제 수행 시간 및 후보 처리 성능은 측정되지 않았다.

### 속도 및 Noise 설정

```yaml
vx_std: 0.2
vy_std: 0.2
wz_std: 0.4
vx_max: 0.5
vx_min: -0.35
vy_max: 0.5
wz_max: 1.9
```

1. 전진 선속도 상한은 0.5 m/s이다.
2. 후진 선속도 하한은 -0.35 m/s이다.
3. 각속도 상한 관련 설정은 1.9 rad/s이다.
4. Noise 표준편차는 각 제어 입력의 후보 다양성을 결정하는 데 사용된다.
5. `motion_model: DiffDrive`를 사용하므로 횡방향 직접 이동을 지원하는 전방향 로봇과 달리 y축 독립 이동 명령을 생성하는 모델이 아니다.

Controller의 허용 속도와 실제 로봇의 물리적 속도는 동일하다고 단정할 수 없다. 최종 속도는 Velocity Smoother, Collision Monitor 및 Gazebo 구동 모델 등의 영향도 받는다.

`temperature: 0.3`, `gamma: 0.015`는 샘플 비용에 따른 제어 갱신의 특성에 영향을 준다. `visualize: true`는 예측 관련 시각화를 활성화하며 `regenerate_noises: true`는 Noise 재생성 설정이다.

## 8.7. nav2_params.yaml - Critic 설정

현재 활성화된 8개의 Critic은 모두 `cost_power: 1`로 설정되어 있다.

1. ConstraintCritic: Weight 4.0. 물리적 제약 관련 비용을 평가한다.
2. CostCritic: Weight 3.81. Costmap 기반의 충돌 및 위험 비용을 평가한다.
3. GoalCritic: Weight 5.0. 목표 위치를 평가하며 `threshold_to_consider: 1.4`를 사용한다.
4. GoalAngleCritic: Weight 3.0. 목표 방향을 평가하며 `threshold_to_consider: 0.5`를 사용한다.
5. PathAlignCritic: Weight 14.0. 경로 정렬을 평가하며 `offset_from_furthest: 20`이 설정되어 있다.
6. PathFollowCritic: Weight 5.0. 경로 진행을 평가하며 `offset_from_furthest: 5`가 설정되어 있다.
7. PathAngleCritic: Weight 2.0. 경로 방향을 평가하며 `offset_from_furthest: 4`를 사용한다.
8. PreferForwardCritic: Weight 5.0. 전진을 선호하도록 설정한다.

PathAlignCritic의 Weight가 숫자상 가장 높지만 각 Critic의 원래 Cost 범위가 다르므로 실제 영향력까지 단순히 숫자 크기만으로 비교할 수는 없다.

CostCritic은 `near_collision_cost: 253`, `collision_cost: 1000000.0`, `critical_cost: 300.0`을 사용한다. `consider_footprint: false`이므로 해당 Critic에서 Footprint 전체 검사에 관한 옵션이 비활성화되어 있다. 다른 충돌 관련 기능과 Costmap 반경 설정도 함께 고려해야 한다.

주석 처리된 TwirlingCritic은 현재 활성화되어 있지 않다.

## 8.8. nav2_params.yaml - Local Costmap

```yaml
update_frequency: 5.0
publish_frequency: 2.0
global_frame: odom
robot_base_frame: base_link
rolling_window: true
width: 3
height: 3
resolution: 0.05
robot_radius: 0.22
plugins: ["voxel_layer", "inflation_layer"]
```

Local Costmap은 로봇 주변의 3 m × 3 m 영역을 관리하며 Resolution은 0.05 m/cell이다. 따라서 설정 기준으로 가로와 세로가 각각 약 60개의 Cell로 구성된다.

Voxel Layer는 `/scan`을 사용하며 `marking: True`와 `clearing: True`가 활성화되어 있다. 장애물 표시 최대 거리는 2.5 m, Raytrace 최대 거리는 3.0 m이다.

Voxel의 높이 방향 Resolution은 0.05 m이며 `z_voxels: 16`으로 설정되어 있다. Inflation Layer는 `inflation_radius: 0.70`, `cost_scaling_factor: 3.0`을 사용한다.

Static Layer에 관한 설정도 존재하지만 Local Costmap의 활성 `plugins` 목록에는 포함되어 있지 않다. 따라서 해당 설정이 존재한다는 이유만으로 Static Layer가 활성화되었다고 해석하면 안 된다.

## 8.9. nav2_params.yaml - Global Costmap

```yaml
update_frequency: 1.0
publish_frequency: 1.0
global_frame: map
robot_base_frame: base_link
robot_radius: 0.5
resolution: 0.05
track_unknown_space: true
plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
```

Global Costmap은 정적 지도와 LiDAR 관측 정보를 결합하고 장애물 주변에 Inflation 비용을 부여한다.

1. Static Layer: 지도 서버의 정적 지도를 반영한다.
2. Obstacle Layer: `/scan`을 이용하여 장애물을 표시하거나 제거한다.
3. Inflation Layer: 0.7 m 반경과 3.0의 Scaling Factor를 이용한다.
4. Track Unknown Space: 미관측 영역에 대한 정보를 유지한다.

Global Costmap의 `robot_radius: 0.5`는 Local Costmap의 0.22 m보다 큰 값이다. 주석에서는 안전 여유를 크게 설정하려는 의도를 확인할 수 있다.

이 값은 실제 TurtleBot3의 물리적 반경이 0.5 m라는 의미가 아니다. Global Planner에 넉넉한 충돌 여유를 주는 대신 좁은 통로에 유효한 경로를 만들지 못할 가능성이 있다. Inflation Radius와 함께 실험을 통해 적절한 값을 찾아야 한다.

## 8.10. nav2_params.yaml - Behavior Server

```yaml
cycle_frequency: 10.0
behavior_plugins: ["spin", "backup", "drive_on_heading", "assisted_teleop", "wait"]
local_frame: odom
global_frame: map
robot_base_frame: base_link
simulate_ahead_time: 2.0
max_rotational_vel: 1.0
min_rotational_vel: 0.4
rotational_acc_lim: 3.2
```

Behavior Server는 Costmap 및 Footprint 정보를 활용하여 Recovery 동작 등을 제공한다.

`Spin`, `BackUp`, `DriveOnHeading`, `Wait`, `AssistedTeleop` Plugin이 정의되어 있다. 회전 최대 속도는 1.0 rad/s이며 `simulate_ahead_time`은 충돌 관련 시뮬레이션 선행 시간 설정이다.

Behavior Server의 Plugin 설정은 어떤 행동을 사용할 수 있는지 정의하는 부분이고, 실제로 어떤 상황에서 해당 행동을 실행할지는 Behavior Tree에 의해 결정된다.

## 8.11. nav2_params.yaml - 기타 구성 요소

### Map Saver

지도 저장의 Timeout은 5.0초이며 Free Threshold는 0.25, Occupied Threshold는 0.65로 설정되어 있다. 현재 Navigation에 사용하는 지도는 Launch의 `map` 인자로 전달한다.

### Smoother Server

`nav2_smoother::SimpleSmoother`를 설정하며 최대 반복 횟수는 1000회이다. 경로를 부드럽게 만드는 기능을 제공하지만 실제 호출 여부는 사용되는 Navigation 흐름에 따라 달라진다.

### Waypoint Follower

다중 Waypoint 수행 관련 설정을 포함한다. `stop_on_failure: false`와 `waypoint_pause_duration: 200`이 지정되어 있다. Waypoint 대기 시간은 해당 Plugin에서 사용하는 밀리초 단위 설정이다.

### Velocity Smoother

```yaml
smoothing_frequency: 20.0
feedback: "OPEN_LOOP"
max_velocity: [0.5, 0.0, 2.0]
min_velocity: [-0.5, 0.0, -2.0]
max_accel: [2.5, 0.0, 3.2]
max_decel: [-2.5, 0.0, -3.2]
velocity_timeout: 1.0
```

급격한 속도 및 가속도 변화를 제한하도록 구성된 설정이다. 최종 속도 명령의 부드러운 전달과 명령 Timeout 처리를 지원한다.

### Collision Monitor

`cmd_vel_smoothed`를 입력으로 받고 `cmd_vel`을 출력하도록 설정되어 있다. `/scan`과 Local Costmap의 Footprint 정보를 활용하며 `FootprintApproach` Polygon을 사용한다.

충돌 예상 시간 설정은 1.2초이다. 이 구성은 장애물에 접근할 때 추가적인 안전 제어를 제공하기 위한 것이지만 모든 환경에서 충돌이 없음을 보장하지는 않는다.

### Route Server, Docking Server, Loopback Simulator

`nav2_params.yaml`에는 Route Graph 기반 경로 탐색, Docking 및 Loopback Simulator 설정도 존재한다.

이 기능들의 실제 실행 여부는 관련 패키지의 설치 상태와 `navigation_launch.py`의 구성에 따라 달라진다.

---

# 9. RViz2 Configuration & Visualization

## 9.1. exmaple3.rviz / example4.rviz

두 파일은 이름이 다르지만 Display, Tool 및 Global Options 설정이 동일하다.

Fixed Frame은 `map`, RViz 화면 갱신 설정은 30 FPS이다. 주요 Display는 다음과 같다.

1. RobotModel: `/robot_description`을 이용하여 로봇 모델을 표시한다.
2. LaserScan: `/scan`의 LiDAR 관측을 표시한다.
3. TF: 로봇 링크 및 좌표계 사이의 변환 관계를 확인한다.
4. Map: `/map`의 정적 지도를 표시한다.
5. Global Costmap: `/global_costmap/costmap`을 표시한다.
6. Obstacle Layer: `/global_costmap/obstacle_layer`를 표시한다.
7. Static Layer: `/global_costmap/static_layer`를 표시한다.
8. Local Costmap: `/local_costmap/costmap`을 표시한다.
9. Voxel Layer: `/local_costmap/voxel_layer`를 표시한다.
10. Footprint: Global 및 Local Costmap의 `published_footprint`를 표시한다.
11. ParticleCloud: `/particle_cloud`를 통해 AMCL의 위치 후보 분포를 확인한다.
12. Initial Pose 및 Goal Pose: `/initialpose`, `/goal_pose`에 해당하는 자세 정보를 표시한다.
13. PointCloud2: `/local_costmap/clearing_endpoints`를 확인하도록 구성되어 있다.

특정 Display의 설정이 존재하더라도 해당 Topic을 실제로 발행하는 Publisher가 있어야 화면에 데이터가 나타난다.

## 9.2. exaple5.rviz

이 파일은 기존 RViz 구성에 경로를 표시하기 위한 세 개의 Path Display를 추가한다.

1. `/plan`: Global Planner가 계산한 전역 경로를 확인한다.
2. `/transformed_global_plan`: Controller가 현재 제어에 활용하기 위해 변환하거나 잘라낸 Global Path를 확인한다.
3. `/optimal_trajectory`: MPPI의 최적화된 예측 경로를 확인하기 위한 Topic이다.

이를 통해 Global Planner가 생성한 공간상의 경로와 Controller가 계산한 실제 이동 후보를 비교할 수 있다.

RViz에 Display를 추가하더라도 해당 Topic을 발행하는 노드가 동작해야 데이터가 화면에 나타난다. Topic의 실제 발행 여부 및 메시지 타입은 실행 중 확인할 수 있다.

## 9.3. RViz2 Tool

1. 2D Pose Estimate: 로봇의 초기 위치와 방향을 지정하고 `/initialpose`를 발행한다.
2. 2D Goal Pose: `/goal_pose`에 목표 자세를 발행한다.
3. Publish Point: `/clicked_point`로 선택한 위치를 발행한다.

RViz 설정에는 기본 `SetGoal` Tool이 있으며 Nav2 전용 Panel은 설정되어 있지 않다. `/goal_pose` 발행만으로 NavigateToPose Action이 시작되는지는 Nav2의 연결 방식에 따라 달라진다. 필요한 경우 Navigation2 Panel 또는 Action CLI를 이용한다.

---

# 10. Build & Execution

## 10.1. 실행 환경 및 준비

1. ROS2 Jazzy와 Gazebo Sim 및 ROS-Gazebo Bridge가 설치되어 있어야 한다.
2. TurtleBot3, Nav2 Bringup, AMCL, NavFn Planner, MPPI Controller 등의 필요한 패키지가 설치되어 있어야 한다.
3. `6_gazebo`, `9_navigation`, `10_costmap`이 Workspace에 존재해야 한다.
4. `custom_world.world`, 저장된 지도 YAML 및 해당 YAML이 참조하는 이미지가 준비되어 있어야 한다.
5. Launch, config, models 및 worlds가 각 패키지의 설치 경로에 포함되어야 한다.

빌드 전 각 패키지의 `package.xml` 및 `setup.py` 또는 `CMakeLists.txt`에서 필요한 파일의 설치 경로와 의존성을 확인한다.

## 10.2. Workspace 빌드

```bash
cd ~/robot_navigation/colcon_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

수정한 패키지만 빌드하려면 의존 패키지가 준비된 상태에서 다음과 같이 실행할 수 있다.

```bash
colcon build --symlink-install --packages-select 9_navigation 10_costmap
source install/setup.bash
```

설치 경로를 확인한다.

```bash
ros2 pkg prefix --share 9_navigation
ros2 pkg prefix --share 10_costmap
```

## 10.3. Terminal 1 - Gazebo Custom World

```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_navigation/colcon_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch 9_navigation my_nav_world.launch.py
```

Gazebo 서버와 GUI, TurtleBot3 Burger 모델, Robot State Publisher 및 ROS-Gazebo Bridge를 실행한다.

## 10.4. Terminal 2 - Nav2 Bringup

```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_navigation/colcon_ws/install/setup.bash
ros2 launch 10_costmap nav_bringup_costmap.launch.py \
  map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml \
  use_sim_time:=true \
  autostart:=true
```

기본 `slam:=False`, `use_localization:=True` 설정을 사용하므로 저장된 지도를 불러오는 Localization과 Navigation Stack을 실행하는 구성이다.

## 10.5. Terminal 3 - RViz2

실제 RViz 파일을 저장한 경로에 맞게 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/robot_navigation/colcon_ws/install/setup.bash
rviz2 -d /path/to/exaple5.rviz
```

`/path/to/`는 RViz 설정 파일을 저장한 실제 경로로 변경한다.

Gazebo 시뮬레이션과 시간 기준을 맞추기 위해 필요한 경우 다음과 같이 실행한다.

```bash
rviz2 -d /path/to/exaple5.rviz --ros-args -p use_sim_time:=true
```

## 10.6. Initial Pose 및 Navigation Goal

1. RViz2의 Fixed Frame이 `map`인지 확인한다.
2. `/map`, `/scan`과 RobotModel이 정상적으로 표시되는지 확인한다.
3. 2D Pose Estimate로 Gazebo의 실제 위치와 방향에 대응하는 초기 위치를 설정한다.
4. ParticleCloud와 TF를 확인하여 Localization이 안정화되었는지 관찰한다.
5. Nav2 Goal 또는 Navigation2 Panel에서 원하는 목표 지점과 방향을 지정한다.
6. Global Path와 Local Costmap 및 MPPI 관련 Trajectory를 관찰한다.
7. 이동 중 장애물이 발생하면 Costmap 갱신, 재계획 및 Recovery 동작 여부를 관찰한다.

RViz의 Goal Tool에서 Navigation Action이 시작되지 않는 경우 아래 Action CLI를 이용할 수 있다. x = 0.0 m, y = 0.0 m는 형식 설명용 예시이며 실제 지도의 이동 가능한 목표 지점으로 바꾸어야 한다.

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}" \
  --feedback
```

## 10.7. Topic, TF 및 Lifecycle 확인

```bash
ros2 node list
ros2 topic list
ros2 action list
ros2 topic info /cmd_vel -v
ros2 topic hz /scan
ros2 topic hz /odom
```

속도 명령의 타입 및 Publisher와 Subscriber의 연결을 확인한다. `/cmd_vel`이 다른 메시지 타입으로 발행된다면 Bridge와 발행 노드 설정을 맞춰야 한다.

```bash
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo base_link base_scan
```

Navigation을 위해서는 `map -> odom -> base_footprint -> base_link` 및 센서 프레임으로 이어지는 TF 연결이 필요하다. Robot State Publisher가 실제로 구성하는 링크와 프레임 이름에 맞춰 확인한다.

```bash
ros2 lifecycle nodes
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
```

정상적인 Bringup 상태에서는 Navigation에 필요한 Lifecycle Node들이 활성화되어 있는지 확인한다.

## 10.8. 실습 확인 및 비교 방법

### Dijkstra와 A* 비교

1. `use_astar: false`에서 동일한 시작 및 목표 위치로 경로를 생성한다.
2. 경로의 형태와 계획 시간 관련 정보를 기록한다.
3. `use_astar: true`로 변경한 뒤 Nav2를 다시 실행한다.
4. 동일한 조건으로 경로를 생성하여 비교한다.

### Costmap 비교

1. Global Costmap과 Local Costmap을 동시에 표시한다.
2. Gazebo에서 장애물을 배치하거나 제거한다.
3. Obstacle/Voxel Layer와 Inflation 영역의 변화 여부를 확인한다.
4. 로봇의 경로 재계획 또는 제어 명령 변경을 관찰한다.
5. 반경이나 Inflation 관련 값을 하나씩 조정하고 좁은 통로의 이동 가능 여부를 비교한다.

### MPPI 비교

1. `time_steps`, `batch_size` 및 `model_dt`의 의미를 확인한다.
2. 하나의 설정을 변경하고 동일한 조건에서 이동을 수행한다.
3. 계획된 Trajectory, 장애물 여유, 목표 도달 여부와 제어 처리 시간을 관찰한다.
4. 여러 설정을 동시에 바꾸지 않고 각 변경의 영향을 구분한다.

위 항목을 기준으로 동일한 환경에서 설정값을 변경하며 주행 결과를 비교할 수 있다. 실제 복구 및 주행 성능은 별도의 실행 실험을 통해 확인해야 한다.

## 10.9. 기본 설치 파일 수정 시 주의사항

기본 TurtleBot3 모델의 경로와 EKF 설정 파일을 복사하는 명령어는 다음과 같다.

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf
```

```bash
cp /opt/ros/jazzy/share/robot_localization/params/ekf.yaml config/
```

이는 기본 패키지에 있는 설정 파일을 참고하거나 사용자 패키지로 복사하는 방법이다. 이번 Navigation Launch는 EKF를 직접 실행하지 않으므로 해당 복사 명령을 이번 실습의 필수 실행 단계로 해석하지 않는다.

`/opt/ros/jazzy`의 원본 파일을 직접 수정하기보다는 사용자 Workspace에 복사하여 변경 사항을 관리하는 것이 바람직하다. 원본을 직접 변경하였다면 다른 실습에 영향을 주지 않도록 원래 상태로 복구해야 한다.

---

# 11. Summary - 수업 정리

이번 수업에서는 지도 생성 이후의 자율주행 시스템을 구성하는 Nav2의 핵심 개념을 학습하였다.

1. Planner Server는 Global Costmap을 기반으로 전역 경로를 생성한다.
2. Controller Server는 Local Costmap과 로봇 상태를 이용해 이동 명령을 계산한다.
3. Costmap은 장애물 및 안전 여유를 수치화하며 여러 Layer를 결합하여 구성된다.
4. Dijkstra와 A*는 전역 경로를 탐색하는 방식이며, Pure Pursuit, DWB, TEB, MPPI 등은 경로 추종 및 이동 제어에 관련된 방식이다.
5. MPPI는 미래 Trajectory를 샘플링하고 여러 Critic을 이용하여 적합한 제어 입력을 결정한다.
6. Behavior Tree는 정상 자율주행과 실패 상황의 Recovery 행동을 계층적으로 관리한다.
7. Lifecycle은 Navigation 구성 요소가 준비된 이후 안전하게 활성화되고 종료되도록 관리한다.

실습에서는 기존 Custom World와 TurtleBot3 Burger 모델을 재사용하고 Nav2에 맞는 Bridge를 구성하였다. `nav2_params.yaml`을 통해 AMCL, Global/Local Costmap, NavFn Planner, MPPI Controller, Behavior Server 등의 설정을 관리하고, RViz2 구성으로 지도와 장애물 정보, 경로 및 Trajectory를 확인할 수 있도록 준비하였다.

이후 프로젝트 #2에서는 이번 수업에서 학습한 Behavior Tree와 RecoveryNode를 기반으로 위치 추정 오류 및 장애물에 따른 자율주행 실패에 대응하는 복구 구조를 설계할 수 있다.
