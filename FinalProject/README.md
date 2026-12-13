# 최종 프로젝트 · 로봇 자율주행

로봇 자율주행의 고수준 판단 및 저수준 제어 수업에서 진행한 다섯 가지 실험을 정리했다. 첫 실험에서는 LiDAR 거리만으로 모터의 전진과 회전을 결정했다. 이후 Gazebo에서 후진 탈출, 좁은 통로 주행, 위치 추정 실패 복구를 구현하고, 마지막으로 실제 PCB 로봇에서 지도를 작성하고 목표 지점까지 주행하는 과정을 구성했다.

실제 로봇에서는 ESP32가 LiDAR와 인코더를 읽고 모터를 제어한다. ROS2 PC는 이 데이터를 받아 지도 작성, 위치 추정, 경로 계획과 경로 추종을 수행한다.

---

## 1. 실행 환경과 필수 의존성

- 프로젝트 1은 Arduino IDE와 ESP32 보드 지원 패키지를 사용한다. ESP32에 연결된 LiDAR와 모터 드라이버의 핀 번호는 `project01.ino`에 정의되어 있다.
- Gazebo 실습은 ROS2 Jazzy, Gazebo, TurtleBot3 Burger 시뮬레이션 환경, RViz2, Nav2 및 MPPI 컨트롤러를 사용한다. 탈출 주행 노드는 Python의 `rclpy`, `sensor_msgs`, `nav_msgs`, `geometry_msgs`, `tf_transformations`를 사용한다.
- 실제 로봇은 ESP-IDF, micro-ROS ESP-IDF 컴포넌트, PC의 micro-ROS Agent가 필요하다. ROS2 워크스페이스는 `colcon`으로 빌드한다. 맵핑에는 `slam_toolbox`, 키보드 조종에는 `teleop_twist_keyboard`, TF 발행에는 `robot_state_publisher`와 `tf2_ros`를 사용한다.
- Groot2에서 `robot_navigation/colcon_ws/behavior_trees/nav_to.xml`을 열면 단일 목표 주행과 복구 분기를 확인할 수 있다. 주행 중에는 Nav2의 BT Navigator가 이 XML을 실행한다.

---

## 2. 프로젝트 1 · LiDAR 기반 저수준 장애물 회피

![프로젝트 1 장애물 회피 알고리즘](docs/images/프로젝트1_algorithm.png)

로봇은 한 바퀴의 LiDAR 측정값에서 전방과 좌우 구간의 최소 거리를 구한다. 이 로봇의 센서 장착 방향에서는 180°가 정면이다. 코드에서는 전방 150~210°, 왼쪽 50~130°, 오른쪽 230~310°를 사용하며 거리값이 0인 측정은 제외한다.

1. 전방 최소 거리가 300 mm 이상이면 전진한다.
2. 300 mm 미만이면 모터를 정지하고, 좌우 최소 거리 중 더 넓은 방향으로 0.4초간 회전한다.
3. 다시 정지한 뒤 다음 스캔 한 바퀴를 건너뛴다. 회전 전후 측정값이 섞인 상태에서 방향을 다시 판단하는 일을 줄이기 위해서다.
4. 전방이 여전히 막혀 있으면 이전과 같은 방향으로 회전한다. 앞이 열리면 전진하고, 다음 장애물을 만났을 때 좌우를 새로 비교한다.

실행 방법. 저장소의 `../Project01_Obstacle_Avoidance_Robot/project01.ino`를 Arduino IDE에서 열고 ESP32 보드와 연결 포트를 선택해 업로드한다. 주행 중 장애물을 전방에 두면 정지, 방향 선택, 회전, 전진 재개의 순서를 확인할 수 있다.

프로젝트 1 · 장애물 회피 시연 영상 (`docs/videos/프로젝트1_시연영상.mp4`)

---

## 3. 탈출 동작을 포함한 장애물 회피와 맵핑

![MOVE, TURN, ESCAPE 상태 전이](docs/images/프로젝트2_FSM.png)

좁은 구석에서는 로봇이 조금씩 회전해도 같은 장애물을 다시 만날 수 있다. `3_lidar` 실습을 확장한 `simple_escape_oa.py`는 전방 거리와 현재 방향뿐 아니라 같은 위치 부근에서 회전을 몇 번 시도했는지 기억한다.

### 상태와 전환 조건

- MOVE · 전진. 전방 최소 거리가 0.25 m보다 크면 0.2 m/s로 전진한다. 막히면 전방 좌우의 평균 거리를 비교하고 넓은 쪽으로 30° 돌아갈 목표 방향을 정한다.
- TURN · 제자리 회전. 현재 방향과 목표 방향의 차이에 따라 ±0.5 rad/s로 회전한다. 방향 오차가 0.05 rad 이내가 되면 MOVE로 돌아간다.
- ESCAPE · 후진 탈출. 같은 위치 부근에서 일반 회전을 여섯 번 시도한 뒤에도 전방이 막히면 탈출 상태로 전환한다. 후방 여유가 0.25 m보다 클 때 최대 1초 동안 0.1 m/s로 후진한다. 시간이 끝나거나 뒤가 막히면 좌우 중 한 방향과 90~180° 사이의 각도를 무작위로 선택해 TURN으로 넘어간다.

### 코드와 시연

`odom_callback()`은 로봇 위치와 자세를 읽고 쿼터니언을 yaw 각도로 변환한다. `scan_callback()`은 LiDAR 관측과 현재 상태로 다음 속도를 정해 `/cmd_vel`에 발행한다. 첫 회전 위치를 기록하고 전진 중 이 위치에서 0.30 m를 넘게 벗어났을 때 회전 횟수를 초기화한다. 잠깐 앞이 열려도 같은 구석에 머물러 있으면 이전 회전 기록이 유지된다.

실행 방법. Gazebo에서 TurtleBot3와 `custom_world.world`를 실행하고 시뮬레이션 시간으로 SLAM을 시작한다. ROS2 환경을 적용한 별도 터미널에서 발표 자료의 `simple_escape_oa.py`가 있는 디렉터리로 이동해 `python3 simple_escape_oa.py`를 실행한다. RViz2에서는 로봇이 탈출 전후에 지나간 공간의 스캔이 지도에 누적되는 과정을 확인한다. 이 스크립트 원본은 별도 발표 자료의 `2/` 폴더에 있다.

탈출 주행 및 custom_world 맵핑 시연 영상 (`docs/videos/프로젝트2_Escape_video.mp4`)

---

## 4. narrow_world · 동서남북 네 방 자율주행

저장된 지도에서 Nav2의 전역 플래너가 목표 방까지 경로를 계산하고, MPPI 컨트롤러가 짧은 시간 동안 가능한 여러 궤적을 평가해 속도를 정한다. 좁은 문에서는 지도에 경로가 그려져 있어도 지역 컨트롤러가 선택할 만한 궤적이 남아 있어야 실제로 진입할 수 있다.

### 전역·지역 Costmap 설정

전역 Costmap의 팽창 반경은 0.35 m, 비용 감소 계수는 3.0으로 설정했다. 벽에서 멀어지면서 비용이 완만하게 낮아져 플래너가 통로 중앙을 선택하도록 했다. 지역 Costmap에는 팽창 반경 0.25 m, 비용 감소 계수 6.0을 적용했다. 벽 바로 옆의 비용은 높게 유지하면서 돌출부 사이에 통과할 수 있는 후보 궤적을 남기기 위한 설정이다. 두 지도의 해상도는 0.05 m다.

북쪽 방 입구의 틈은 약 0.31 m였다. Burger 시뮬레이션 튜닝 기록에서 로봇 반경 0.12 m로는 경로를 생성하지 못했고, 0.105 m에서는 복구 일곱 번 후 실패했다. 반경을 0.09 m로 설정한 시험에서는 37초에 복구 없이 통과했다. 이 값은 Burger 실험의 기록이며, 제출된 실제 PCB 로봇용 YAML의 반경은 0.15 m다.

### MPPI 튜닝

- 경로에 밀착하려는 `PathAlignCritic` 가중치를 14에서 6으로 낮추고 `PathFollowCritic`은 5, `PathAngleCritic`은 2로 유지했다. 지그재그 구간에서 로봇이 벽을 피하기 위해 경로에서 조금 벗어나면서도 목표 방향으로 계속 진행할 수 있게 했다.
- `CostCritic` 가중치는 3.81로 유지했다. 지역 Costmap의 비용이 벽에서 빠르게 감소하도록 조정했기 때문에, 벽 가까이에서는 회피 비용이 커지고 통로 중앙에서는 경로 추종 항목의 영향이 커진다.
- `PreferForwardCritic`을 5에서 2로 낮추고 최소 선속도를 −0.1 m/s로 설정했다. 전진이 어려울 때 짧게 후진해 방향을 고치는 후보도 선택할 수 있다.
- Burger 실험에서는 최대 전진 속도를 0.22 m/s로 제한하고 후보 궤적 수를 2,000개에서 1,000개로 줄였다. Gazebo와 컨트롤러가 같은 CPU를 쓰는 환경에서 20 Hz 제어 주기를 유지하기 위한 조정이다.

실행 방법. Gazebo에 `narrow_world.world`와 Burger를 띄우고 Nav2에서 `narrow_map.yaml`을 불러온다. RViz2의 `2D Pose Estimate`로 초기 위치와 방향을 지정한 뒤 `Nav2 Goal`로 각 방에 목표를 차례로 지정한다. 영상에서는 문에 진입할 때 전역 경로와 실제 로봇의 움직임을 함께 볼 수 있다.

동·서·남·북 방 자율주행 시연 영상 (`docs/videos/프로젝트3_시연영상.mp4`)

---

## 5. 프로젝트 2 · Behavior Tree를 이용한 실패 복구

![수정한 메인 Behavior Tree](docs/images/프로젝트4_main_tree.png)

정상 주행에서는 `ComputePathToPose`가 1 Hz로 경로를 다시 계산하고 `FollowPath`가 이를 추종한다. 경로 계산이나 추종이 실패하면 해당 단계에서 Costmap을 정리하고 재시도한다. 그래도 실패하면 메인 트리가 플래너와 컨트롤러의 오류를 확인해 다음 복구 행동을 선택한다.

### 초기 위치가 잘못된 경우

RViz2에서 초기 위치를 지도 밖이나 벽 안에 지정하고 목표를 보낸다. 시작점 오류 203 또는 205가 들어오면 `LocalizationRecovery`가 `Relocalize` 서브트리를 호출한다. 먼저 AMCL 입자를 지도 전체에 다시 분포시키고 로봇을 약 두 바퀴(12.56 rad) 회전시킨다. 서로 다른 방향에서 관측한 벽과 지도상의 벽을 비교해 위치 후보를 좁힌 뒤, 전역·지역 Costmap을 정리하고 경로 계획을 다시 시도한다.

![위치 재추정 서브트리](docs/images/프로젝트4_relocalize_tree.png)

### 주행 경로에 장애물이 생긴 경우

Gazebo에서 경로에 장애물을 추가하고 목표를 지정한다. 장애물 복구 분기는 첫 시도에서 전역 Costmap을 지우고 1초간 기다린다. 다시 실패하면 로봇 주변 지역 Costmap을 정리하고 0.30 m 후진해 경로를 다시 잡을 공간을 만든다. 문제가 계속되면 위치 재추정을 시도한다. NavFn이 잘못된 시작 위치를 일반적인 경로 탐색 실패(208)로 보고한 경우에도 이 마지막 단계에서 위치를 다시 찾을 수 있도록 구성했다.

확인할 결과. 복구 성공 여부는 회전이나 후진 동작 이후에 판단한다. RViz2에서 추정 위치가 실제 위치와 맞아가는지, 새 경로가 생성되는지, 로봇이 목표를 향한 주행을 재개하는지 순서대로 확인한다.

![기존 Behavior Tree 이미지](docs/images/프로젝트4_original_tree.png)
초기 위치 오류 복구 시연 영상 (`docs/videos/프로젝트4_Recovery_Localization_Video.mp4`)  
주행 경로 장애물 복구 시연 영상 (`docs/videos/프로젝트4_Recovery_Obstacle_Video.mp4`)

---

## 6. 실제 로봇 · 맵핑과 자율주행

### 센서에서 속도 명령까지

1. LiDAR → 스캔. ESP32가 UART로 들어오는 LiDAR 패킷을 각도별로 정리한다. 한 바퀴가 모이면 거리 배열을 갱신하고 micro-ROS를 통해 PC에 `/scan`을 보낸다.
2. 인코더 → Odometry. 인코더 카운트 변화량을 바퀴 이동거리로 환산한다. 같은 쪽 앞뒤 바퀴를 평균해 좌우 이동량을 구한다. 두 값의 평균은 전진 이동량이고, 두 값의 차이를 좌우 바퀴 간격으로 나누면 회전량이 된다. 회전 구간의 중간 방향을 사용해 평면 위치와 yaw를 누적한다.
3. Odometry → TF. PC의 `odom_dynamic_tf.py`가 `/odom`을 받아 `odom → base_footprint`를 발행한다. 로봇 몸체에서 LiDAR까지의 고정 관계 `base_footprint → base_link → base_scan`은 URDF와 `robot_state_publisher`가 제공한다.
4. 스캔과 TF → 지도 및 위치. 맵핑할 때는 SLAM이 스캔과 이동 정보를 결합해 지도를 만든다. 저장된 지도로 주행할 때는 AMCL이 스캔과 지도를 비교해 `map → odom`을 추정한다. 이로써 Nav2가 로봇과 목표를 같은 지도 좌표계에서 다룰 수 있다.
5. Nav2 → 모터. PC가 목표 선속도와 각속도를 보내면 ESP32가 좌우 목표 바퀴 속도로 변환한다. 인코더로 측정한 속도를 반영해 PWM을 계산하고 모터 드라이버에 전달한다.

### main.cpp의 RTOS 태스크

- `lidar_task`는 LiDAR 패킷을 해석하고 한 바퀴가 완성되면 스캔 버퍼를 교체한다. 스캔 발행 목표는 회전당 1회, 약 10 Hz다.
- `odom_task`는 50 Hz로 네 바퀴의 카운트 변화를 읽고 위치와 속도를 계산한다. 인코더 펄스 자체는 인터럽트에서 집계하며, ROS Odometry 발행 목표는 20 Hz다.
- `motor_task`는 50 Hz로 목표 속도와 측정 속도를 확인해 좌우 PWM을 갱신한다. 새 속도 명령이 0.5초 동안 도착하지 않으면 모터를 정지한다.
- `micro_ros_task`는 Agent 연결, 시간 동기화, 메시지 발행과 구독을 담당한다. 센서 처리와 모터 제어는 다른 태스크에서 계속 진행하며, 태스크 사이의 공유 데이터는 뮤텍스로 보호한다.

### 실행 방법

명령은 Linux에서 프로젝트의 `robot_navigation`을 홈 디렉터리에 두고 실행하는 기준이다. 먼저 ESP-IDF 환경이 활성화된 터미널에서 펌웨어를 빌드하고 업로드한다.

```bash
cd ~/robot_navigation/firmware/esp32
idf.py build
idf.py -p /dev/ttyUSB0 flash
```

ROS2 터미널에서 패키지를 빌드한다. 아래 launch를 실행할 때는 새 터미널에도 ROS2 환경과 워크스페이스 환경을 적용한다.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/robot_navigation/colcon_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select final_project
source install/setup.bash
```

맵핑을 시작한 뒤 다른 터미널에서 키보드 조종을 실행한다. 실내를 주행하며 RViz2에 벽과 통로가 표시되는지 확인한다.

```bash
# 터미널 1
ros2 launch final_project slam_mapping.launch.py

# 터미널 2
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

조종을 종료하고 지도를 저장한다. 새 지도에는 별도 이름을 사용한다.

```bash
ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/my_map
```

맵핑 launch를 종료한 뒤 아래 명령으로 저장한 지도에서 자율주행을 시작한다. 제출된 지도를 사용하려면 파일 이름을 `final_map.yaml`로 지정한다. RViz2에서 초기 위치와 방향을 맞추고 목표를 선택한다.

```bash
ros2 launch final_project full_navigation.launch.py \
  map:="$HOME/robot_navigation/colcon_ws/map/my_map.yaml"
```

### 최종 결과

실제 공간의 LiDAR 관측을 0.05 m 해상도의 점유 지도로 저장했다. 아래 그림은 실제 로봇으로 작성한 지도이며, 영상은 실제 하드웨어 주행 시연이다. 지도는 환경을 표현한 결과물이고, 영상은 센서 입력부터 PC의 판단과 모터 구동까지 연결한 동작을 확인하는 자료다.

![실제 PCB 로봇으로 작성한 실내 지도](docs/images/프로젝트5_map.png)

최종 프로젝트 · 실제 로봇 자율주행 시연 영상 (`docs/videos/프로젝트5_시연영상.mp4`)

---

## 7. 최종 소스 코드와 파일 구성

아래 경로는 `FinalProject/` 기준이다.

- `robot_navigation/firmware/esp32/main/main.cpp`는 센서 초기화, 엔코더 인터럽트, RTOS 태스크, Odometry 계산 및 모터 제어를 구현한다.
- `robot_navigation/firmware/esp32/main/esp32_serial_transport.c`와 헤더는 micro-ROS 직렬 전송을 담당한다. 같은 프로젝트의 `CMakeLists.txt`, `idf_component.yml`, `sdkconfig`는 빌드 대상, 컴포넌트 의존성과 보드 설정에 사용한다.
- `robot_navigation/scripts/idfsh`는 ESP-IDF 환경을 여는 셸 스크립트다. 스크립트의 활성화 경로는 실습 PC의 ESP-IDF 5.5.5 환경을 기준으로 한다.
- `robot_navigation/colcon_ws/src/final_project/launch/`에는 실제 로봇 맵핑, 통합 자율주행, Nav2 bringup, 로봇 상태 발행을 시작하는 launch 파일이 있다.
- `robot_navigation/colcon_ws/src/final_project/config/`에는 Nav2와 MPPI의 `nav2_params.yaml`, SLAM의 `mapper_params_online_async.yaml`이 있다.
- `robot_navigation/colcon_ws/src/final_project/final_project/odom_dynamic_tf.py`와 `src/final_project/urdf/pcb_robot.urdf`(워크스페이스 기준)는 각각 동적 TF와 로봇 링크 구조를 제공한다.
- `robot_navigation/colcon_ws/src/final_project/worlds/`에는 `custom_world.world`와 `narrow_world.world`가 있다. `robot_navigation/colcon_ws/map/`의 YAML은 지도 해상도, 원점, 이미지 경로를 담고 PGM은 각 셀의 점유 정보를 담는다.
- `robot_navigation/colcon_ws/behavior_trees/`에는 단일 목표용 `nav_to.xml`과 다중 목표용 `nav_thru.xml`이 있다. `robot_navigation/colcon_ws/rviz/final_config.rviz`는 지도와 로봇 데이터를 확인하기 위한 화면 설정이다.
- `docs/`에는 발표 자료가 있고, `docs/images/`와 `docs/videos/`에는 각 실험에 대응하는 그림과 시연 영상이 있다.

---

## 8. 재실행 시 참고 사항

- 직렬 연결. 실제 로봇 launch는 기본적으로 `/dev/ttyUSB0`, 921600 baud로 Agent를 실행한다. 포트가 다르면 해당 장치로 Agent를 별도 실행하고 launch에 `start_agent:=false`를 전달한다.
- **BT 파일 위치.** 제출 소스의 `nav2_params.yaml`에 두 XML 경로가 실습 계정의 `/home/ssm/...`으로 지정되어 있다. 다른 PC에서는 실행용 사본의 `default_nav_to_pose_bt_xml`과 `default_nav_through_poses_bt_xml`을 실제 절대 경로로 맞춘 뒤 빌드한다.
- **속도 메시지 타입.** 시뮬레이션 탈출 노드는 `TwistStamped`를 발행하고, 실제 ESP32 펌웨어는 `Twist`를 구독한다. 제출된 Nav2 YAML에서 stamped 명령이 활성화되어 있으므로 실기 실행용 설정에서는 최종 `/cmd_vel` 발행 타입을 MCU와 맞춰야 한다. `ros2 topic info /cmd_vel -v`로 양쪽 타입을 확인할 수 있다.
- 시간과 수치. Gazebo에서는 시뮬레이션 시간을 사용하고 실기 launch는 `use_sim_time:=false`를 사용한다. RTOS 태스크와 센서의 주기는 코드 설정값이며, 북쪽 방의 37초 기록은 해당 Burger 시뮬레이션 시험 결과다.
