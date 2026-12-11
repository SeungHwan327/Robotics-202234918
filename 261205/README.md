# 261205 - SLAM, Mapping & Sensor Fusion

2026.12.05

ROS2 Jazzy / Gazebo / TurtleBot3 Burger / RViz2 / SLAM Toolbox / robot_localization

이번 수업에서는 SLAM의 위치 추정 과정을 복습하고, Occupancy Grid Map이 센서 관측을 바탕으로 어떻게 생성되는지 학습하였다. 또한 센서별 측정 오차와 Sensor Fusion의 필요성을 이해하고, EKF를 이용하여 Odometry와 IMU를 융합하는 실습을 진행하였다. 마지막으로 기본 ROS2 패키지의 설정을 별도 패키지로 분리하여 Gazebo 로봇 모델, ROS-Gazebo Bridge, SLAM 파라미터를 직접 관리하는 구조를 살펴보았다.

---

# 1. Theory - 이론

## 1.1. SLAM (Simultaneous Localization and Mapping)

SLAM은 로봇이 알려지지 않은 환경에서 자신의 위치를 추정(Localization)하는 동시에 주변 환경의 지도(Mapping)를 생성하는 기술이다.

지도 생성에는 로봇의 위치가 필요하지만, 정확한 위치 추정에도 지도가 필요하다. 따라서 두 문제를 독립적으로 해결하는 것이 아니라 센서 관측과 이전 추정 결과를 이용하여 반복적으로 갱신한다.

Localization은 로봇의 위치와 방향을 추정하는 과정이며, Mapping은 추정된 로봇의 위치에서 관측한 장애물과 자유 공간을 지도에 반영하는 과정이다. 2차원 이동 로봇의 자세(Pose)는 일반적으로 x, y, yaw로 표현한다.

## 1.2. Particle Filter와 Resampling

Particle Filter는 로봇의 실제 위치를 하나의 값으로 확정하기 어려울 때, 여러 개의 위치 후보(Particle)를 사용하여 확률 분포를 근사하는 방식이다. 각 Particle은 가능한 로봇의 위치와 방향을 나타내며 센서 관측과의 일치 정도에 따라 가중치(Weight)를 부여받는다.

1. Prediction: Odometry와 운동 모델을 이용하여 각 Particle의 다음 위치를 예측한다.
2. Measurement Update: LiDAR 등으로 관측한 데이터가 각 Particle의 위치에서 예상되는 관측과 얼마나 일치하는지 평가한다.
3. Weight Normalization: 모든 Particle의 가중치 합이 1이 되도록 정규화한다.
4. Resampling: 높은 가중치를 가진 Particle이 선택될 가능성을 높이고 낮은 가중치의 Particle은 제거하여 다음 위치 후보 집합을 구성한다.

정규화된 가중치의 합은 1이다. 정규화되지 않은 원래 가중치의 합은 반드시 1인 것은 아니다.

Resampling은 센서 관측과 잘 일치하는 위치 후보에 계산을 집중할 수 있도록 하지만, 지나치게 자주 수행하면 Particle의 다양성이 감소할 수 있다.

### Effective Sample Size (ESS)

ESS는 가중치가 소수의 Particle에 집중되어 있는지를 판단하기 위한 지표이다. 정규화된 가중치를 w_i라고 할 때 다음과 같이 계산한다.

$$N_{eff} = \frac{1}{\sum_{i=1}^{N} w_i^2}$$

Particle의 개수가 10개인 경우를 비교해 보자.

1. 가중치가 1.0, 0, 0, ..., 0인 경우

   ESS = 1 / (1.0²) = 1

   사실상 하나의 Particle에 모든 확률이 집중되어 있다. 다른 위치 후보의 기여도가 없으므로 Particle degeneracy가 심한 상태이다.

2. 가중치가 모두 0.1인 경우

   ESS = 1 / (10 × 0.1²) = 10

   모든 Particle이 동일한 가중치를 가진다. 가중치 관점에서는 10개의 Particle이 모두 유효하게 기여한다.

ESS가 낮을수록 가중치 집중 현상이 심하다는 의미이며, 이를 기준으로 Resampling 수행 여부를 결정할 수 있다. 다만 ESS가 높다는 사실만으로 로봇의 위치가 정확하다고 판단할 수는 없다.

### MAP (Maximum A Posteriori)

MAP는 관측 데이터가 주어졌을 때 사후 확률(Posterior Probability)이 가장 높은 상태를 선택하는 추정 방식이다.

$$\hat{x}_{MAP} = \arg\max_x p(x \mid z)$$

여기서 x는 추정할 상태, z는 관측 데이터이다. Particle Filter에서는 가중치가 높은 후보 또는 확률 질량이 큰 후보 집단을 이용하여 MAP에 해당하는 상태를 근사할 수 있다. MAP는 전체 상태의 평균을 구하는 방식과는 다르다.

## 1.3. AMCL (Adaptive Monte Carlo Localization)

AMCL은 이미 존재하는 지도를 기반으로 이동 로봇의 위치와 방향을 추정하는 Particle Filter 기반 Localization 알고리즘이다.

1. 초기 위치와 방향에 대한 확률 분포를 설정한다.
2. Odometry에 따라 Particle의 위치를 예측한다.
3. 실제 LiDAR Scan과 지도에서 예상되는 관측을 비교한다.
4. Particle의 가중치를 갱신하고 필요에 따라 Resampling을 수행한다.
5. 추정된 로봇의 위치와 불확실성을 출력한다.

AMCL은 위치 불확실성에 따라 Particle 수를 조절하는 Adaptive 방식을 사용한다. 일반적으로 초기 위치가 불확실할 때는 더 많은 위치 후보가 필요하고 위치가 충분히 수렴하면 더 적은 후보로 추정할 수 있다.

SLAM은 지도 생성과 위치 추정을 함께 수행하지만, AMCL은 기존 지도를 사용하는 위치 추정 방식이라는 차이가 있다. 따라서 미지의 환경에서 SLAM Toolbox로 지도를 만든 뒤 해당 지도를 이용한 자율주행에서는 AMCL을 활용할 수 있다.

이번 SLAM 실습에서는 mapping 모드를 사용하며 AMCL을 별도로 실행하지 않는다.

---

# 2. Mapping

## 2.1. Occupancy Grid Map

Occupancy Grid Map은 연속적인 현실 공간을 일정한 크기의 격자(Grid)로 분할하고 각 칸(Cell)에 장애물이 존재할 확률을 표현하는 지도이다.

1. Free: 장애물이 없다고 판단된 공간.
2. Occupied: 장애물이 존재한다고 판단된 공간.
3. Unknown: 아직 관측되지 않았거나 정보가 충분하지 않은 공간.

현실에서 Cell의 크기는 m 단위로 표현되지만 지도 이미지에서는 각 Cell이 하나의 Pixel에 대응한다. Resolution은 하나의 Cell이 현실에서 얼마만큼의 길이를 나타내는지를 정의한다.

예를 들어 Resolution이 0.05 m/pixel이라면 한 Cell은 가로 5 cm, 세로 5 cm의 공간을 나타낸다. 가로 200 Pixel인 지도는 현실에서 가로 10 m에 해당한다.

## 2.2. Bayesian Occupancy Estimation

Occupancy Grid Map에서는 센서 관측을 이용하여 각 Cell의 점유 확률을 갱신할 수 있다. 그 기본 원리는 Bayes' Theorem(베이즈 정리)이다.

$$P(A\mid B)=\frac{P(B\mid A)P(A)}{P(B)}$$

결합 확률은 다음과 같이 표현된다.

$$P(A\cap B)=P(A\mid B)P(B)$$

Cell c_i의 점유 확률은 로봇의 위치 x_1:t와 센서 관측 z_1:t를 기반으로 표현할 수 있다.

$$P(c_i=occ\mid z_{1:t},x_{1:t})$$

초기에 아무런 관측 정보가 없다면 점유 확률과 비점유 확률을 모두 0.5로 설정할 수 있다. 이후 새로운 관측이 들어올 때마다 이전까지의 정보를 반영하여 확률을 갱신한다. 이전 관측 기록을 매번 전부 다시 계산하기보다는 이전 단계의 사후 확률을 다음 단계의 사전 확률로 사용하는 것이 Recursive Bayesian Update의 핵심이다.

## 2.3. LiDAR 관측에 따른 확률 갱신 예제

LiDAR의 레이저가 특정 Cell에서 반사되어 돌아온 사건을 hit이라고 정의한다.

$$P(occ\mid hit)=\frac{P(hit\mid occ)P(occ)}{P(hit)}$$

전체 확률의 법칙에 의하여 분모는 다음과 같이 계산된다.

$$P(hit)=P(hit\mid occ)P(occ)+P(hit\mid free)P(free)$$

강의에서 사용한 센서 확률은 다음과 같다.

1. P(hit | occ) = 0.8: 장애물이 존재할 때 hit이 관측될 확률.
2. P(hit | free) = 0.02: 장애물이 없는데도 hit이 관측될 확률.
3. P(occ) = P(free) = 0.5: 최초 관측 전의 확률.

첫 번째 hit 관측 이후의 점유 확률은 다음과 같다.

$$P(hit)=0.8\times0.5+0.02\times0.5=0.41$$

$$P(occ\mid hit)=\frac{0.8\times0.5}{0.41}\approx0.97561$$

$$P(free\mid hit)=1-0.97561\approx0.02439$$

따라서 첫 번째 관측 이후 장애물이 존재할 확률은 약 97.56%, 빈 공간일 확률은 약 2.44%이다. 동일한 관측이 조건부 독립이라고 가정하여 다시 갱신하면 두 번째 hit 이후 점유 확률은 약 0.999375가 된다.

반대로 센서가 반복적으로 빈 공간이라고 판단하면 해당 Cell의 점유 확률은 감소한다. 이렇게 관측을 누적하면 장애물이 존재하는 공간은 1에, 비어 있는 공간은 0에 가까워질 수 있다. 실제 환경에서는 센서 오차와 환경 변화가 있으므로 확률이 반드시 수렴한다고 보장할 수는 없다.

LiDAR의 측정 경로를 따라 레이저가 통과한 Cell은 Free의 증거로, 반사된 끝점은 Occupied의 증거로 해석할 수 있다.

## 2.4. Occupancy 데이터의 관리

### Probability Space

점유 확률을 0부터 1 사이의 실수로 저장하는 방식이다. 확률의 의미를 직접 이해할 수 있지만 수많은 Cell에 정밀한 실수 데이터를 유지해야 하며, 매우 작은 확률을 반복적으로 곱하는 과정에서 수치적 문제가 발생할 수 있다.

### Log-Odds Space

확률을 로그 공간으로 변환하면 곱셈 기반의 갱신을 덧셈 기반으로 표현할 수 있다. Occupancy Mapping에서는 단순한 로그 확률뿐 아니라 다음과 같은 Log-Odds 표현이 널리 사용된다.

$$L(p)=\log\frac{p}{1-p}$$

p = 0.5이면 L(p) = 0이다. 장애물의 존재 가능성이 증가하면 Log-Odds는 양의 방향으로, 빈 공간일 가능성이 증가하면 음의 방향으로 이동한다.

로그 공간은 작은 확률의 반복 곱셈에 따른 Underflow 위험을 줄일 수 있고 확률 갱신을 효율적으로 수행하는 데 유리하다. 필요에 따라 정수형 Scaling이나 제한된 범위를 이용하여 저장 공간과 정밀도 사이의 균형을 맞출 수 있다.

### Trinary Representation

최종 지도의 목적은 모든 Cell의 정밀한 확률을 보존하는 것뿐 아니라 로봇이 이동할 수 있는 공간을 구분하는 것이다. 따라서 지도를 저장할 때 일정한 임계값(Threshold)을 이용하여 Free, Occupied, Unknown으로 분류하는 Trinary 방식을 사용할 수 있다.

1. 점유 확률이 free_thresh보다 낮은 경우: Free.
2. 점유 확률이 occupied_thresh보다 높은 경우: Occupied.
3. 두 임계값 사이의 경우: Unknown으로 표현될 수 있다.

ROS 지도에서 일반적으로 Free는 0, Occupied는 100, Unknown은 -1로 표현하며 int8 자료형으로 관리할 수 있다. 이 값은 확률을 0~1로 나타내는 이론적 표현과 구분해야 한다. OccupancyGrid 자체는 중간 점유 확률도 표현할 수 있지만 Trinary 저장 방식은 세 가지 상태로 단순화한다.

정수형 양자화와 Trinary 표현은 데이터 저장 및 지도 해석에 유리한 대신 세부 확률 정보가 손실된다. 같은 범주에 머무르는 작은 노이즈는 최종 분류에 영향을 주지 않을 수 있으나 임계값 부근에서는 분류가 달라질 수 있다.

## 2.5. 지도 저장 파일: PGM과 YAML

### map.pgm

Grayscale 형식의 지도 이미지이다. 일반적인 negate=0의 지도 표현에서는 검은색이 장애물, 흰색이 빈 공간, 회색이 Unknown 영역을 나타낸다. 지도 이미지는 환경의 형상을 표현하지만 이 이미지가 현실에서 어느 위치와 크기를 나타내는지는 별도의 정보가 필요하다.

### map.yaml

지도 이미지의 해석에 필요한 메타데이터를 정의하는 파일이다. 이미지와 실제 공간을 연결하므로 자율주행에서 중요한 역할을 한다.

1. image: 지도 이미지 파일의 경로.
2. mode: 지도 픽셀의 해석 방식. 예를 들어 trinary.
3. resolution: 하나의 Pixel이 나타내는 실제 거리(m/pixel).
4. origin: 지도 왼쪽 아래 모서리에 해당하는 좌표계상의 위치와 방향 [x, y, yaw]. 반드시 세계 좌표의 (0, 0)이라는 의미는 아니다.
5. negate: 이미지의 밝기와 점유 확률의 대응 관계를 반전할 것인지 설정하는 값.
6. occupied_thresh: 장애물 여부를 판단하는 점유 임계값.
7. free_thresh: 빈 공간 여부를 판단하는 점유 임계값.

지도 저장 실습에서는 생성된 map.pgm과 map.yaml을 통해 지도 이미지와 메타데이터를 각각 확인할 수 있다.

---

# 3. SLAM Process & Graph-Based SLAM

## 3.1. 시뮬레이션의 전제 조건

강의에서는 로봇의 초기 위치 및 방향을 기준으로 연속적인 이동을 추정하는 일반적인 SLAM 상황을 가정하였다. 외부에서 로봇을 갑자기 다른 위치로 옮기는 Kidnapped Robot Problem은 해당 기본 실습에서 직접 다루지 않았다.

Kidnapped Robot Problem이 발생하면 기존 추정 위치와 실제 위치가 크게 달라지므로 단순한 연속적 위치 예측만으로 복구하기 어려울 수 있다.

## 3.2. Prediction & Update Cycle

1. LiDAR, Wheel Encoder 및 IMU를 이용하여 센서 관측과 Odometry 정보를 수집한다.
2. Pose Prediction: 이전 자세와 이동 정보를 이용하여 로봇의 새로운 위치를 예측한다. 강의에서는 약 30 Hz의 비교적 빠른 예측 주기를 예시로 다루었다.
3. Scan-to-Map Optimization 또는 Scan Matching: 현재 LiDAR Scan을 기존 지도 또는 관측 결과와 비교하여 예측 위치의 오차를 보정한다.
4. Pose Update: 최적화 결과를 바탕으로 로봇의 위치를 갱신한다. 강의에서는 계산 비용이 큰 보정 단계의 예시로 1~10 Hz를 다루었다.
5. Mapping: 보정된 로봇의 위치를 기반으로 새로운 관측 데이터를 지도에 반영한다.
6. 새로운 센서 데이터가 들어오면 이 과정을 반복한다.

중요한 점은 로봇의 위치를 예측한 직후에 그 위치를 그대로 확정하여 지도를 만드는 것이 아니라, 센서 관측을 통해 위치를 보정한 뒤 지도에 반영한다는 것이다.

강의에서 Tick은 하나의 논리적인 처리 주기(Time Step)라는 의미로 다루었다. 다만 실제 ROS2 시스템에서는 센서, EKF, Scan Matching 및 지도 발행 주기가 서로 다를 수 있고 비동기적으로 동작한다. 모든 물리적 메시지의 Tick마다 새 지도가 발행되어야 한다는 의미는 아니다.

## 3.3. SLAM 실패 원인과 대응

1. 대칭 구조: 서로 다른 위치에서도 비슷한 LiDAR 관측이 발생하여 올바른 위치를 판단하기 어려울 수 있다. 이전 이동 이력과 여러 방향의 관측을 활용한다.
2. 고속 주행 및 고속 회전: 연속적인 Scan 사이의 변화가 커져 Scan Matching이 어려워질 수 있다. 속도를 낮추고 센서와 TF의 시간 정합성을 확인한다.
3. 센서 오차: 측정 노이즈와 반사 특성 때문에 실제 환경과 관측이 다를 수 있다. 반복 관측, 필터링, 적절한 센서 설정을 활용한다.
4. Odometry Noise 및 누적 오차: 바퀴 미끄러짐이나 이동 오차가 반복적으로 누적될 수 있다. IMU 융합, Scan Matching, Loop Closure 등을 활용한다.

이러한 대응 방법은 이론에 대한 보충이며, 이번 실습에서 모든 실패 유형을 재현하거나 성능을 측정한 결과를 의미하지 않는다.

## 3.4. Frontend와 Backend

Frontend는 LiDAR와 Odometry 등 센서 데이터를 처리하고 Scan Matching을 통해 로봇 자세 사이의 상대적인 관계를 추정한다. 이를 바탕으로 그래프에 추가할 Node 및 Constraint 정보를 구성한다.

Backend는 Frontend에서 생성한 여러 제약 조건을 함께 고려하여 그래프를 최적화한다. 하나의 관측에만 의존하지 않고 전체 이동 경로와 센서 정보가 가능한 한 일관되도록 로봇의 자세를 조정한다.

## 3.5. Robot Factor Graph

Factor Graph는 SLAM의 Localization과 Optimization 문제를 변수와 제약 조건의 관계로 표현하는 수학적 모델이다.

1. State 또는 Variable: 추정해야 하는 로봇의 Pose나 Landmark 등을 나타낸다.
2. Factor: 상태 사이의 Motion Constraint 또는 센서의 Observation Constraint를 나타낸다.
3. Optimization: 각 Factor가 제시하는 제약 조건에 가능한 한 잘 맞는 상태를 계산한다.

강의에서는 State를 Node, Factor를 Edge에 대응시켜 설명하였다. 엄밀하게는 Factor Graph에서 Variable Node와 Factor Node가 구분되며 두 종류의 Node를 Edge가 연결한다. Pose Graph에서는 상대 자세 제약을 Edge로 표현하는 방식이 일반적이다.

## 3.6. Loop Closure

Loop Closure는 로봇이 과거에 방문했던 장소를 다시 관측했을 때 현재 위치와 이전 위치의 관계를 새로운 제약 조건으로 추가하는 과정이다.

Odometry만 이용하여 원래의 장소로 돌아오면 누적 오차로 인해 이전 위치와 현재 추정 위치가 다르게 나타날 수 있다. Loop Closure를 이용하면 두 위치가 동일하거나 가까운 장소라는 관측을 바탕으로 전체 Pose Graph를 재최적화하여 누적 오차를 줄일 수 있다.

단, 유사한 장소를 같은 장소로 잘못 인식할 경우 잘못된 Loop Closure가 발생할 수 있으므로 적절한 관측 검증이 필요하다.

---

# 4. Sensor Fusion

## 4.1. Sensor Fusion의 목적

센서 데이터는 실제 상태 그 자체가 아니라 실제 상태에 대한 관측값이다. 각 센서는 서로 다른 장점과 오차 특성을 가지므로 하나의 센서에만 의존하기보다 여러 센서 정보를 결합하여 더 안정적인 상태를 추정하는 것이 Sensor Fusion의 목적이다.

## 4.2. 센서별 특징

1. Wheel Encoder / Odometry: 바퀴 회전과 운동 모델을 바탕으로 상대적인 이동 거리와 속도를 추정한다. 높은 주기로 이동 정보를 얻을 수 있지만 바퀴 미끄러짐 등으로 오차가 누적될 수 있다.
2. IMU (Inertial Measurement Unit): 각속도와 선가속도 등을 측정한다. 빠른 회전과 속도 변화를 감지하는 데 유리하지만 Bias와 적분 오차가 존재한다.
3. LiDAR (Light Detection and Ranging): 주변 물체까지의 거리를 관측한다. 환경의 형상을 인식하고 Scan Matching과 지도 생성에 활용되지만 유사한 구조, 측정 노이즈, 반사 특성의 영향을 받을 수 있다.

이번 실습에서는 Wheel Odometry와 IMU를 EKF에 입력하여 로컬 자세를 추정하고 LiDAR Scan은 SLAM Toolbox의 Scan Matching 및 Mapping에 사용한다. LiDAR 데이터를 EKF에 직접 입력하는 구성은 아니다.

## 4.3. KF와 EKF

Kalman Filter(KF)는 선형 시스템과 Gaussian Noise를 가정하여 예측값과 관측값을 결합하는 상태 추정 방식이다. 상태 예측과 측정 갱신을 반복하며 상태의 불확실성도 함께 관리한다.

Extended Kalman Filter(EKF)는 비선형 상태 전이 및 관측 모델을 현재 추정 상태 근처에서 선형화하여 Kalman Filter의 계산을 적용하는 방식이다. 회전과 이동이 결합된 로봇의 운동 모델을 처리하는 데 활용할 수 있다.

이론 보충: EKF는 일반적인 비가우시안 분포를 정확히 처리하는 필터는 아니다. 비선형 문제를 국소적으로 선형화하고 상태 불확실성을 Gaussian 형태로 근사한다. Particle Filter는 비가우시안 또는 다봉형 분포를 표현할 때 활용할 수 있다.

강의에서는 EKF의 처리 주기를 약 30~100 Hz, AMCL의 위치 보정 주기를 약 1~10 Hz의 예시로 비교하였다. 실제 주기는 센서와 설정에 따라 달라지며, 이번 실습의 ekf.yaml에서는 EKF 출력 주기를 30 Hz로 설정한다.

---

# 5. Practice - 실습

## 5.1. 실습 개요

실습 파일의 구성은 기본 SLAM 환경 실행, EKF Sensor Fusion 적용, 그리고 별도 패키지를 이용한 Custom Configuration의 세 단계로 정리할 수 있다.

1. 기본 Gazebo 환경과 SLAM Toolbox를 연동하여 로봇의 이동에 따른 지도 생성을 확인한다.
2. Wheel Odometry와 IMU를 EKF에 입력하여 센서 융합을 적용한다.
3. 8_custom_config 패키지에서 로봇 모델, Bridge, EKF, SLAM 파라미터를 직접 관리하도록 launch 구조를 구성한다.

실습의 최종 흐름은 Gazebo에서 센서 데이터 생성, ROS-Gazebo Bridge를 통한 ROS2 전달, EKF를 통한 로컬 위치 추정, SLAM Toolbox를 통한 위치 보정과 Mapping, RViz2를 통한 결과 시각화이다.

---

# 6. Basic SLAM

## 6.1. random_motion.py

로봇에 무작위 회전 명령을 보내는 ROS2 Python Node이다.

1. RandomMotion 클래스는 random_motion이라는 이름으로 Node를 생성한다.
2. /cmd_vel 토픽에 geometry_msgs/msg/TwistStamped 메시지를 발행한다. Publisher의 Queue Depth는 10이다.
3. 0.2초마다 Timer Callback인 update()를 실행한다. 명령 발행 빈도는 5 Hz이다.
4. linear.x를 0.3 m/s로 유지하고 angular.z는 -2.5~1.8 rad/s 사이의 무작위 값으로 설정한다.
5. 생성한 속도 메시지를 발행하여 로봇이 전진하면서 불규칙하게 회전하도록 한다.

이 노드는 지속적으로 이동 명령을 발생시켜 센서와 SLAM의 동작을 관찰하는 데 사용할 수 있다. LiDAR를 구독하거나 장애물을 판단하는 기능은 없으므로 자체적인 장애물 회피 기능은 제공하지 않는다. 또한 안전한 주행과 비교 실험을 위해서는 다른 /cmd_vel Publisher와 동시에 실행하지 않도록 해야 한다.

SLAM Launch에서 자동으로 실행하는 주행 노드는 random_motion이 아니라 이전 실습의 3_lidar 패키지에 포함된 simple_reverse_oa이다.

## 6.2. my_slam.launch.py

기본 TurtleBot3 Gazebo 환경, SLAM Toolbox, RViz2, 장애물 회피 노드를 하나의 LaunchDescription으로 실행한다.

1. TURTLEBOT3_MODEL 환경 변수를 burger로 설정한다.
2. turtlebot3_gazebo 패키지의 turtlebot3_world.launch.py를 포함하여 Gazebo를 실행한다.
3. slam_toolbox 패키지의 online_async_launch.py를 포함하여 비동기 SLAM 노드를 실행한다.
4. RViz2를 ~/.rviz2/example.rviz 설정으로 실행한다.
5. gnome-terminal을 열고 워크스페이스의 setup.bash를 적용한 뒤 ros2 run 3_lidar simple_reverse_oa를 실행한다.

이 파일은 SLAM을 구성하는 여러 프로세스를 한 번에 실행할 수 있도록 해 준다. 별도의 EKF Node를 추가하지 않은 기본 구성이다.

## 6.3. my_world.launch.py

기존 turtlebot3_gazebo의 World 실행 구조를 활용하여 사용자 정의 환경을 실행하는 파일이다.

1. 6_gazebo 패키지의 worlds/custom_world.world를 Gazebo World로 선택한다.
2. ros_gz_sim의 gz_sim.launch.py를 통해 Gazebo Server와 Client를 실행한다.
3. use_sim_time의 기본값은 true이다.
4. 로봇의 초기 x_pose와 y_pose의 기본값은 각각 -2.0, -0.5이다.
5. turtlebot3_gazebo의 robot_state_publisher.launch.py와 spawn_turtlebot3.launch.py를 실행한다.
6. GZ_SIM_RESOURCE_PATH에 기본 TurtleBot3 모델 경로를 추가한다.

my_slam.launch.py는 기본 turtlebot3_world.launch.py를 실행한다. 따라서 my_world.launch.py는 그 파일에서 자동으로 포함되는 것이 아니라 Custom World를 별도로 구동하기 위한 launch 파일이라는 점에 주의해야 한다.

---

# 7. EKF Sensor Fusion

## 7.1. ekf.yaml / ekf(1).yaml

7_sensor_fusion과 8_custom_config의 Launch는 각각 패키지 내부의 ekf.yaml을 참조한다. 두 EKF 설정의 내용은 동일하다.

### 시스템 기본 설정

1. use_sim_time: true. Gazebo의 시뮬레이션 시간을 사용한다.
2. frequency: 30.0. EKF 출력 주기를 30 Hz로 설정한다.
3. sensor_timeout: 0.1. 센서 갱신이 없는 상황을 처리하는 데 사용하는 시간 기준이다.
4. two_d_mode: true. 평면 이동 로봇의 2차원 운동을 추정한다.
5. use_control: false. cmd_vel 제어 입력을 EKF 예측에 직접 활용하지 않는다.

### TF 설정

1. map_frame: map.
2. odom_frame: odom.
3. base_link_frame: base_footprint.
4. world_frame: odom.
5. publish_tf: true.

이 설정에서 EKF는 odom 좌표계를 기준으로 base_footprint의 로컬 상태를 추정하며 TF를 발행하도록 구성된다. SLAM Toolbox가 map과 odom 사이의 관계를 갱신하는 구조와 연결된다.

### Odometry 입력

odom0은 /odom 토픽을 사용한다. odom0_config에서 활성화한 상태는 X, Y 위치와 X, Y 선속도이다. Z 위치와 Roll, Pitch, Yaw 및 각속도, 가속도는 이 입력에서 사용하지 않는다. Queue Size는 10이다.

Wheel Odometry의 위치와 속도가 같은 바퀴 센서에서 계산되는 경우 서로 상관되어 있을 수 있다. 따라서 실제 튜닝 시에는 Covariance와 중복 정보 반영 여부를 확인하는 것이 좋다.

### IMU 입력

imu0은 /imu 토픽을 사용한다. imu0_config에서 활성화한 상태는 Z축 각속도(Yaw Rate)와 X축 선가속도이다. IMU의 절대 Orientation은 사용하지 않는다. Queue Size는 10이며 imu0_remove_gravitational_acceleration을 true로 설정하여 중력 가속도 성분을 제거하도록 구성하였다. 이 옵션이 올바르게 동작하려면 필요한 IMU 자세 정보가 유효해야 한다.

### 15개 상태 변수의 순서

1. X, Y, Z: 위치.
2. Roll, Pitch, Yaw: 자세.
3. X Velocity, Y Velocity, Z Velocity: 선속도.
4. Roll Velocity, Pitch Velocity, Yaw Velocity: 각속도.
5. X Acceleration, Y Acceleration, Z Acceleration: 선가속도.

각 입력의 config 배열에 포함된 true와 false는 위 순서에 해당하는 측정 성분을 융합에 사용할 것인지 결정한다.

## 7.2. sensor_fusion_slam.launch.py

my_slam.launch.py의 기본 실행 구조에 robot_localization 패키지의 EKF Node를 추가한 파일이다.

1. 기본 TurtleBot3 Burger Gazebo 환경을 실행한다.
2. 7_sensor_fusion 패키지의 config/ekf.yaml 경로를 찾는다.
3. robot_localization 패키지의 ekf_node를 ekf_filter_node라는 이름으로 실행한다.
4. 기본 SLAM Toolbox의 online_async_launch.py를 실행한다.
5. RViz2와 simple_reverse_oa 주행 노드를 함께 실행한다.

기본 SLAM 구성과 비교하였을 때 추가되는 핵심은 /odom 및 /imu를 결합하는 EKF이다. 일반적인 robot_localization 기본 출력 토픽인 /odometry/filtered를 확인하고 odom에서 base_footprint로 연결되는 TF가 올바르게 발행되는지 점검할 수 있다.

주의할 점은 기본 Gazebo 패키지 또는 다른 노드가 동일한 odom → base_footprint TF를 동시에 발행하지 않는지 확인해야 한다는 것이다. 이 launch 파일은 기본 Gazebo 구성을 불러오므로 실제 TF 발행자 중복 여부는 실행 환경에서 검증해야 한다.

---

# 8. Custom Configuration (8_custom_config)

## 8.1. Custom Configuration의 필요성

ROS2의 기본 패키지는 /opt/ros/jazzy/share/ 경로에서 모델 및 설정 파일을 제공한다. 그러나 시스템 패키지를 직접 수정하면 다른 실습에 영향을 줄 수 있고 패키지 업데이트 과정에서 수정 내용이 사라질 수 있다.

이번 실습에서는 필요한 설정을 사용자 워크스페이스의 8_custom_config 패키지로 분리하고 launch 파일이 해당 패키지의 설정을 읽도록 구성하였다. /opt의 원본 파일을 직접 수정해야 했다면 실습 후 원래 상태로 복구해야 한다.

기본 TurtleBot3 모델의 설치 경로는 다음과 같다.

    /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf

기본 EKF 설정을 현재 패키지의 config 디렉터리로 복사하는 명령도 포함되어 있다.

    cp /opt/ros/jazzy/share/robot_localization/params/ekf.yaml config/

이 명령은 대상 패키지 디렉터리에서 실행하고 config 디렉터리가 먼저 존재해야 한다. 이미 수정한 설정 파일이 있다면 덮어쓰지 않도록 주의한다.

## 8.2. custom_slam.launch.py

Custom Configuration 실습 전체를 실행하는 진입점이다.

1. TURTLEBOT3_MODEL을 burger로 설정한다.
2. 8_custom_config 패키지의 my_world_edit.launch.py를 실행한다.
3. robot_localization의 ekf_node를 실행하고 8_custom_config/config/ekf.yaml을 전달한다.
4. 8_custom_config 패키지의 online_async_custom.launch.py를 실행한다.
5. RViz2를 ~/.rviz2/example.rviz 설정으로 실행한다.
6. 별도 gnome-terminal에서 3_lidar의 simple_reverse_oa를 실행한다.

기존 launch와 달리 로봇 생성 및 SLAM 파라미터를 직접 관리하는 파일들을 불러온다는 점이 핵심이다.

## 8.3. my_world_edit.launch.py

my_world.launch.py에서 로봇 생성 방식을 변경한 파일이다.

6_gazebo의 custom_world.world, Gazebo Server/Client, 기본 초기 위치(-2.0, -0.5), 기본 Robot State Publisher는 유지한다. 하지만 turtlebot3_gazebo의 spawn_turtlebot3.launch.py 대신 8_custom_config의 spawn_my_burger.launch.py를 포함한다.

따라서 동일한 Custom World 환경에서 사용자가 관리하는 TurtleBot3 모델과 ROS-Gazebo Bridge 설정을 사용할 수 있게 된다. 기본 TurtleBot3의 공통 Mesh 리소스를 찾도록 GZ_SIM_RESOURCE_PATH도 설정한다.

## 8.4. spawn_my_burger.launch.py

TurtleBot3 모델을 Gazebo에 생성하고 Gazebo와 ROS2 사이의 메시지 Bridge를 실행하는 파일이다.

1. TURTLEBOT3_MODEL 환경 변수에 따라 모델 디렉터리 이름을 결정한다. burger인 경우 turtlebot3_burger이다.
2. 8_custom_config/models/turtlebot3_burger/model.sdf를 모델 파일로 지정한다.
3. ros_gz_sim 패키지의 create 실행 파일을 이용하여 로봇을 지정된 x_pose, y_pose 및 z=0.01 위치에 생성한다.
4. 8_custom_config/config/turtlebot3_burger_bridge.yaml을 ros_gz_bridge의 parameter_bridge에 전달한다.
5. Burger가 아닌 모델에 대해서만 /camera/image_raw를 위한 image_bridge를 추가한다.

변수 이름이 urdf_path로 되어 있지만 실제 전달하는 파일은 URDF가 아니라 model.sdf이다.

## 8.5. turtlebot3_burger_bridge.yaml

Gazebo는 ROS2와 별도의 메시지 시스템을 사용하므로 ROS2 노드에서 Gazebo 센서 정보를 이용하거나 속도 명령을 전달하려면 Bridge가 필요하다.

1. clock: gz.msgs.Clock을 rosgraph_msgs/msg/Clock으로 변환한다. Gazebo → ROS2 방향이다.
2. joint_states: gz.msgs.Model을 sensor_msgs/msg/JointState로 변환한다. Gazebo → ROS2 방향이다.
3. odom: gz.msgs.Odometry를 nav_msgs/msg/Odometry로 변환한다. Gazebo → ROS2 방향이다.
4. cmd_vel: geometry_msgs/msg/TwistStamped를 gz.msgs.Twist로 변환한다. ROS2 → Gazebo 방향이며 로봇 주행 명령에 사용한다.
5. imu: gz.msgs.IMU를 sensor_msgs/msg/Imu로 변환한다. Gazebo → ROS2 방향이며 EKF의 입력으로 사용된다.
6. scan: gz.msgs.LaserScan을 sensor_msgs/msg/LaserScan으로 변환한다. Gazebo → ROS2 방향이며 SLAM 및 장애물 회피에 사용된다.

현재 Bridge YAML에는 Gazebo의 /tf 토픽을 ROS2로 전달하는 항목이 없다. model.sdf의 DiffDrive 플러그인에 TF 발행 토픽이 설정되어 있더라도 이 Bridge를 통한 직접적인 ROS2 TF 변환은 이루어지지 않는다. 따라서 실행 시 TF 발행 노드와 좌표계 연결을 확인해야 한다.

## 8.6. model.sdf

Gazebo에서 사용할 TurtleBot3 Burger의 모델 정의 파일이며 SDF 1.8 형식이다. 로봇의 Link, Joint, 질량과 관성, 시각 및 충돌 모델, 센서, 주행 플러그인을 정의한다.

### 로봇 구조 및 좌표계

1. base_footprint: 평면 이동을 나타내는 기준 좌표계.
2. base_link: 로봇 본체의 기준 Link.
3. imu_link: IMU 센서가 연결되는 Link.
4. base_scan: LiDAR가 연결되는 Link.
5. wheel_left_link, wheel_right_link: 좌우 바퀴 Link.
6. caster_back_link: 후방 보조 바퀴 Link.

### IMU 설정

IMU Sensor 이름은 tb3_imu이며 update_rate는 200 Hz, Gazebo Topic은 imu이다. 각속도와 선가속도에 Gaussian Noise가 설정되어 있다. 각속도 노이즈의 표준편차는 0.0002, 선가속도 노이즈의 표준편차는 0.017로 지정되어 있다.

### LiDAR 설정

1. Sensor Type: gpu_lidar.
2. Update Rate: 5 Hz.
3. Topic: scan.
4. Frame: base_scan.
5. Samples: 360개.
6. Scan Angle: 0~6.28 rad(약 360도).
7. Range: 0.12~3.5 m.
8. Range Resolution: 0.015 m.
9. Gaussian Noise Standard Deviation: 0.01 m.

이 설정을 이용하여 로봇 주변의 거리 데이터를 Gazebo에서 생성하며 Bridge를 거쳐 ROS2의 /scan으로 전달한다.

### Differential Drive 설정

좌우 바퀴를 독립적으로 회전시켜 전진 및 방향 전환을 수행하는 DiffDrive 시스템 플러그인을 사용한다.

1. Wheel Separation: 0.160 m.
2. Wheel Radius: 0.033 m.
3. Maximum Linear Acceleration: 1.0 m/s².
4. Velocity Command Topic: cmd_vel.
5. Odometry Topic: odom.
6. Odometry Publish Frequency: 30 Hz.
7. Frame ID: odom.
8. Child Frame ID: base_footprint.
9. TF Topic: /tf (Gazebo 측 설정).

JointStatePublisher 시스템 플러그인은 좌우 바퀴 Joint의 상태를 joint_states 토픽으로 전달하도록 설정한다.

## 8.7. model-1_4.sdf

SDF 1.4 형식의 TurtleBot3 Burger 모델 파일이다. IMU, LiDAR, 차동구동 및 Joint State 기능을 제공하지만 model.sdf와 달리 libgazebo_ros_imu_sensor.so, libgazebo_ros_ray_sensor.so, libgazebo_ros_diff_drive.so와 같은 기존 Gazebo Classic 계열의 플러그인을 사용한다.

LiDAR의 샘플 수는 360개, 갱신 주기는 5 Hz이며 IMU의 갱신 주기는 200 Hz로 설정되어 있다. spawn_my_burger.launch.py에서는 model-1_4.sdf가 아니라 model.sdf를 직접 불러오며, model-1_4.sdf는 호환용 모델로 구분할 수 있다.

## 8.8. model.config

TurtleBot3 Burger의 모델 이름, 버전, SDF 파일 참조 및 설명을 정의하는 모델 메타데이터 파일이다.

모델 이름은 TurtleBot3(Burger), 모델 버전은 2.0이며 model-1_4.sdf와 model.sdf를 참조한다. model.config에서는 후자의 SDF 버전을 1.5로 표기하지만 model.sdf 본문은 SDF 1.8을 선언한다. 이번 실습에서는 spawn 파일에서 model.sdf를 직접 지정한다.

## 8.9. online_async_custom.launch.py

사용자 정의 SLAM 파라미터를 이용하여 SLAM Toolbox의 비동기 Mapping Node를 실행하는 파일이다.

1. autostart: 기본값 true.
2. use_lifecycle_manager: 기본값 false.
3. use_sim_time: 기본값 true.
4. slam_params_file: 8_custom_config/config/mapper_params_online_async.yaml.
5. Executable: async_slam_toolbox_node.
6. Node Name: slam_toolbox.

SLAM Toolbox는 LifecycleNode로 실행한다. autostart가 true이고 외부 Lifecycle Manager를 사용하지 않는 경우 Configure 이벤트를 발생시키고, Inactive 상태에 진입하면 Activate 이벤트를 발생시킨다. 따라서 해당 조건에서는 LifecycleNode가 활성 상태로 전환되어 Mapping을 수행할 수 있도록 구성한다.

## 8.10. mapper_params_online_async.yaml

SLAM Toolbox의 동작 특성을 사용자 정의하는 설정 파일이다. Mapping에 필요한 좌표계, 센서 토픽, Scan Matching, Loop Closure 및 최적화 파라미터를 관리한다.

### 최적화 설정

1. solver_plugin: solver_plugins::CeresSolver. 그래프 최적화에 Ceres Solver를 사용한다.
2. ceres_linear_solver: SPARSE_NORMAL_CHOLESKY.
3. ceres_preconditioner: SCHUR_JACOBI.
4. ceres_trust_strategy: LEVENBERG_MARQUARDT. 비선형 최소제곱 최적화 전략을 지정한다.

### ROS 및 지도 설정

1. odom_frame: odom.
2. map_frame: map.
3. base_frame: base_footprint.
4. scan_topic: /scan.
5. mode: mapping. 기존 지도를 사용하는 localization 모드가 아닌 지도 생성 모드이다.
6. resolution: 0.05. 지도 해상도를 5 cm/Cell로 설정한다.
7. map_update_interval: 5.0. 지도 갱신 및 발행 간격을 5초로 설정한다.
8. transform_publish_period: 0.02. TF 발행 간격을 0.02초(50 Hz에 해당)로 설정한다.
9. minimum_time_interval: 0.1. Scan 처리에서 사용하는 최소 시간 간격이다.
10. max_laser_range: 20.0. 지도 이미지 구성 등에 사용하는 최대 거리 설정값이다. 이는 실제 SDF 모델의 LiDAR 최대 측정 거리 3.5 m를 늘려 주는 설정은 아니다.

### Scan Matching 및 Loop Closure 설정

1. use_scan_matching: true. LiDAR Scan의 정합을 활용한다.
2. minimum_travel_distance: 0.05 m. 새로운 Scan 처리에 사용하는 이동 거리 기준이다.
3. minimum_travel_heading: 0.05 rad. 이동 방향 변화 기준이다.
4. scan_buffer_size: 10. Scan Buffer에 보관하는 개수 설정이다.
5. do_loop_closing: true. Loop Closure를 활성화한다.
6. loop_search_maximum_distance: 3.0 m. Loop Closure 후보를 탐색할 거리 기준이다.
7. loop_match_minimum_chain_size: 10. Loop Matching에 필요한 Scan Chain의 최소 크기이다.
8. loop_match_minimum_response_coarse: 0.35, loop_match_minimum_response_fine: 0.45. Loop Matching의 응답 기준을 정의한다.
9. occupancy_threshold: 0.1, min_pass_through: 2. Occupancy Grid를 구성할 때 사용하는 SLAM Toolbox 내부 파라미터이다. 지도 저장 YAML의 occupied_thresh, free_thresh와는 구분한다.

이 파일은 실습에서 학습한 지도 해상도, Scan Matching, Graph Optimization 및 Loop Closure의 개념이 실제 ROS2 설정에 어떻게 반영되는지 보여 준다.

## 8.11. setup.py

8_custom_config 패키지를 Python 기반 ROS2 패키지로 설치하기 위한 설정 파일이다.

1. package_name을 8_custom_config로 지정한다.
2. ament resource index 및 package.xml을 설치한다.
3. launch/*.launch.py를 share/8_custom_config/launch에 설치한다.
4. config/*.yaml을 share/8_custom_config/config에 설치한다.
5. models/turtlebot3_burger/*를 share/8_custom_config/models/turtlebot3_burger에 설치한다.

설정 파일의 설치 경로가 중요한 이유는 FindPackageShare 및 get_package_share_directory가 빌드 후 설치된 패키지의 Share 경로에서 파일을 찾기 때문이다.

console_scripts에는 등록된 실행 항목이 없다. 이 패키지는 직접 실행하는 Python Node보다는 외부 패키지의 Node와 사용자 정의 설정 및 모델을 연결하는 역할을 수행한다. random_motion.py를 ros2 run으로 실행하려면 해당 노드가 속한 패키지의 Console Script 등록 여부를 확인해야 한다.

---

# 9. Execution - 실행 방법

## 9.1. 실행 전 준비

ROS2 Jazzy가 설치된 Linux 환경에서 실행한다. TurtleBot3 Gazebo, ROS-Gazebo Bridge, SLAM Toolbox, robot_localization, RViz2 및 이전 실습의 3_lidar, 6_gazebo 등의 패키지가 필요하다. 빌드 전 package.xml, Custom World, RViz 설정 및 이전 실습의 주행 Node가 Workspace에 준비되어 있는지 확인한다.

특히 launch 파일의 내부 명령이 ~/robot_navigation/colcon_ws/install/setup.bash와 ~/.rviz2/example.rviz, gnome-terminal에 의존하므로 강의실 환경과 경로가 일치하는지 확인한다.

    source /opt/ros/jazzy/setup.bash
    cd ~/robot_navigation/colcon_ws
    colcon build --symlink-install
    source install/setup.bash

## 9.2. 기본 SLAM 실행

my_slam.launch.py가 기존 6_gazebo 패키지의 launch 폴더에 배치되어 설치되어 있는 경우 다음과 같이 실행할 수 있다. 해당 파일 자체에는 자신이 속한 패키지 이름이 직접 명시되어 있지 않으므로 실제 배치 위치를 확인한 뒤 사용한다.

    ros2 launch 6_gazebo my_slam.launch.py

Custom World만 별도로 실행하고자 하는 경우에도 my_world.launch.py가 6_gazebo에 설치되어 있다는 전제에서 다음 명령을 사용할 수 있다.

    export TURTLEBOT3_MODEL=burger
    ros2 launch 6_gazebo my_world.launch.py

## 9.3. Sensor Fusion SLAM 실행

7_sensor_fusion 패키지의 launch 디렉터리에 sensor_fusion_slam.launch.py가 설치되어 있고 config/ekf.yaml이 준비된 경우 다음과 같이 실행한다.

    ros2 launch 7_sensor_fusion sensor_fusion_slam.launch.py

## 9.4. Custom SLAM 실행

8_custom_config에 launch, config, models 및 필요한 패키지 메타데이터가 설치되면 다음 명령으로 전체 실습 구성을 실행할 수 있다.

    ros2 launch 8_custom_config custom_slam.launch.py

이 명령은 Custom World와 Burger 모델을 생성하고 Bridge, EKF, Custom SLAM Toolbox, RViz2, 장애물 회피 Node를 실행하도록 구성되어 있다. 위의 전체 환경 실행 명령들을 동시에 실행하면 중복된 노드와 속도 명령이 생길 수 있으므로 실습 목적에 맞는 구성 하나를 선택한다.

## 9.5. 센서 및 TF 확인

ROS2 토픽 목록을 확인한다.

    ros2 topic list

Odometry, IMU 및 LiDAR의 데이터를 각각 확인한다.

    ros2 topic echo /odom --once
    ros2 topic echo /imu --once
    ros2 topic echo /scan --once
    ros2 topic echo /odometry/filtered --once

센서와 필터의 실제 메시지 수신 주기를 확인할 수 있다.

    ros2 topic hz /imu
    ros2 topic hz /scan
    ros2 topic hz /odometry/filtered

좌표계 연결을 확인한다.

    ros2 run tf2_ros tf2_echo map odom
    ros2 run tf2_ros tf2_echo odom base_footprint

RViz2에서 Fixed Frame을 map으로 설정하고 Map, LaserScan, TF 등을 확인한다. 로봇이 이동하면서 새로운 관측이 지도에 반영되는지, LiDAR Scan과 생성된 지도가 일치하는지 관찰한다.

## 9.6. 지도 저장

SLAM으로 지도를 충분히 생성하고 nav2_map_server 패키지를 사용할 수 있는 환경이라면 다음 명령으로 지도를 저장할 수 있다.

    mkdir -p ~/robot_navigation/colcon_ws/map
    ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/custom_world

지도 저장 기능을 이용하면 일반적인 기본 설정에서 custom_world.pgm과 custom_world.yaml이 생성된다. 실제 생성 파일은 사용한 Map Saver의 옵션에 따라 달라질 수 있다.

## 9.7. 실습 결과 확인 항목

1. Gazebo에서 TurtleBot3 Burger가 의도한 World에 생성되는지 확인한다.
2. Bridge를 통해 /clock, /odom, /imu, /scan 등 필요한 데이터가 전달되는지 확인한다.
3. /odometry/filtered가 정상적으로 발행되고 TF가 충돌 없이 연결되는지 확인한다.
4. SLAM Toolbox가 활성화되고 RViz2에서 이동에 따라 지도가 갱신되는지 확인한다.
5. 기본 SLAM 구성과 EKF 적용 구성에서 위치 추정의 안정성과 지도 형상을 비교할 수 있다.
6. 지도 저장 결과의 Resolution, Origin 및 Threshold 정보를 확인한다.

위 항목을 기준으로 Gazebo에서 기본 SLAM 구성과 EKF 적용 구성의 위치 추정 및 지도 생성 결과를 비교할 수 있다. 성능 차이는 실제 주행 실험을 통해 확인해야 한다.

---

# 10. Summary - 수업 정리

이번 수업의 핵심은 센서에서 측정된 데이터가 그대로 로봇의 실제 위치와 지도가 되는 것이 아니라, 확률적 추정, 센서 융합 및 최적화를 거쳐 보다 일관된 상태와 지도로 갱신된다는 점이다.

Particle Filter와 ESS를 통해 위치 후보의 가중치 및 Resampling의 의미를 이해하고, AMCL이 이미 생성된 지도를 활용한 위치 추정에 사용된다는 것을 구분하였다. 또한 Bayesian Update를 이용한 Cell의 점유 확률 갱신과 Log-Odds, Trinary 지도 표현을 학습하였다.

실습에서는 Gazebo의 Wheel Odometry와 IMU를 EKF에 입력하고, LiDAR Scan과 로컬 자세 정보를 SLAM Toolbox에서 이용하는 구성을 분석하였다. 사용자 정의 패키지에 YAML, SDF, launch 파일을 분리함으로써 ROS2 시스템의 각 구성 요소를 직접 설정하고 관리하는 방법도 정리하였다.

이러한 Localization, Mapping, Sensor Fusion 및 TF의 이해는 이후 Nav2의 자율주행, 경로 계획 및 Behavior Tree 기반 Recovery 설계의 기초가 된다. 위치 추정에 오류가 발생하면 경로 계획에도 영향을 줄 수 있기 때문에 안정적인 자율주행을 위해서는 올바른 위치 추정과 지도 구성이 선행되어야 한다.
