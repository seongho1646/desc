# DSEC Event Camera Odometry Evaluation - 프로젝트 개요

## 프로젝트 목표

DSEC 데이터셋을 활용하여 **stereo event camera의 visual odometry 성능을 정량적으로 평가**하는 것이 목표입니다. 이를 위해:

1. LiDAR + RTK GNSS를 활용한 **고정밀 Ground Truth Pose** 생성
2. ESVO2 등 최신 알고리즘을 통한 **Event Camera Odometry** 추정
3. ATE, RPE 등 표준 메트릭을 활용한 **정량적 성능 비교**
4. 다양한 주행 시나리오에서의 **강건성 평가**

## 기술적 배경

### Event Camera란?

Event camera(이벤트 카메라)는 기존 프레임 기반 카메라와 달리, **픽셀별 밝기 변화를 비동기적으로 감지**하는 센서입니다.

**장점**:
- 높은 시간 해상도 (마이크로초 단위)
- 넓은 동적 범위 (HDR)
- 저전력 소비
- 모션 블러 없음

**단점**:
- 절대 밝기 정보 부재
- 정적 장면에서 정보 부족
- 알고리즘 복잡도 증가

### DSEC 데이터셋

DSEC (Driving Scenarios Event Camera dataset)는 ETH Zurich에서 제작한 **자율주행용 event camera 데이터셋**입니다.

**특징**:
- 취리히 시내 주행 데이터
- Stereo event camera (Prophesee Gen3.1M)
- RGB 카메라, LiDAR, GNSS, IMU 포함
- 다양한 조명 조건 (주간, 야간, 터널 등)
- Ground truth depth & optical flow

**센서 사양**:
| 센서 | 모델 | 해상도/성능 |
|------|------|-------------|
| Event Camera | Prophesee Gen3.1M | 640×480, 1 μs |
| RGB Camera | FLIR BlackFly S | 1440×1080, 20 Hz |
| LiDAR | Velodyne VLP-16 | 16채널, 10 Hz, ±3cm |
| GNSS | U-Blox RTK | 10 Hz, ±1cm |
| IMU | - | - |

## 평가 방법론

### Ground Truth Pose 생성

1. **LIO-SLAM (LiDAR-Inertial Odometry SLAM)**
   - FAST-LIO 또는 LIO-SAM 활용
   - LiDAR point cloud + IMU 융합
   - Real-time odometry 및 mapping

2. **GNSS 융합**
   - RTK GNSS의 절대 위치 정보 활용
   - Coordinate frame alignment
   - Scale drift 보정

3. **최종 GT Pose**
   - LiDAR odometry의 상대 정확도
   - GNSS의 절대 정확도
   - 융합을 통한 최적의 GT 생성

### Event Camera Odometry

**ESVO2 (Event-based Stereo Visual-Inertial Odometry)**:
- Stereo event camera 활용
- IMU 융합
- Real-time tracking & mapping
- Depth estimation

**알고리즘 특징**:
- Direct method (photometric error minimization)
- Time surface representation
- Keyframe-based optimization
- Loop closure (선택적)

### 평가 메트릭

#### 1. ATE (Absolute Trajectory Error)

전체 궤적의 절대 오차를 측정합니다.

```
ATE = sqrt(1/N * Σ||p_est(i) - p_gt(i)||²)
```

- SE(3) 정렬 수행
- Translation & Rotation 분리 평가
- RMSE, Mean, Median, Std 계산

#### 2. RPE (Relative Pose Error)

연속된 포즈 간의 상대 오차를 측정합니다.

```
RPE(Δt) = ||(Q_gt^-1 * Q_est)||
```

where Q는 relative transformation

- 시간 간격 Δt에 따른 평가
- Drift rate 측정에 유용
- Translation & Rotation 분리

## 파이프라인 구조

```
┌─────────────────────────────────────────────────────────────┐
│                     DSEC 데이터셋                            │
│  Event Camera | RGB | LiDAR | GNSS | IMU | Calibration      │
└──────────────┬──────────────────────────────┬───────────────┘
               │                              │
               ↓                              ↓
    ┌──────────────────────┐      ┌─────────────────────┐
    │  Event Odometry      │      │  GT Pose Generation │
    │  (ESVO2)             │      │  (LIO-SLAM + GNSS)  │
    │                      │      │                     │
    │ • Event processing   │      │ • LiDAR SLAM        │
    │ • IMU fusion         │      │ • GNSS fusion       │
    │ • Pose estimation    │      │ • Optimization      │
    └──────────┬───────────┘      └──────────┬──────────┘
               │                              │
               ↓                              ↓
         Est. Trajectory                 GT Trajectory
               │                              │
               └──────────────┬───────────────┘
                              ↓
                   ┌─────────────────────┐
                   │  Evaluation         │
                   │                     │
                   │ • Temporal align    │
                   │ • SE(3) align       │
                   │ • ATE/RPE compute   │
                   │ • Visualization     │
                   └─────────────────────┘
                              ↓
                   ┌─────────────────────┐
                   │  Results            │
                   │                     │
                   │ • Metrics (JSON)    │
                   │ • Plots (PNG)       │
                   │ • Analysis report   │
                   └─────────────────────┘
```

## 예상 결과

### 성능 목표

Event camera odometry의 예상 성능 (기존 연구 기반):

| 메트릭 | 목표 | 좋음 | 우수 |
|--------|------|------|------|
| ATE Trans. RMSE | < 2.0 m | < 1.0 m | < 0.5 m |
| ATE Rot. RMSE | < 5.0° | < 2.0° | < 1.0° |
| RPE Trans. RMSE | < 0.5 m | < 0.2 m | < 0.1 m |
| RPE Rot. RMSE | < 2.0° | < 1.0° | < 0.5° |

### 비교 분석

1. **조명 조건별 성능**
   - 주간 vs 야간
   - 터널 진입/진출
   - 역광 상황

2. **주행 시나리오별 성능**
   - 직선 주행
   - 곡선 주행
   - 정지 및 출발

3. **센서 특성 분석**
   - Event rate에 따른 성능
   - Stereo baseline 영향
   - IMU 융합 효과

## 활용 방안

### 학술적 활용

- Event camera odometry 알고리즘 벤치마킹
- 새로운 알고리즘 개발 및 검증
- 센서 융합 연구

### 산업적 활용

- 자율주행 시스템 검증
- 로봇 내비게이션
- AR/VR 트래킹

### 교육적 활용

- SLAM/Odometry 학습 자료
- 센서 융합 실습
- 데이터 처리 파이프라인 교육

## 확장 가능성

### 추가 알고리즘

- EVO (Event-based Visual Odometry)
- Ultimate SLAM
- Other event-based methods

### 추가 평가

- Computational efficiency
- Memory usage
- Real-time performance

### 다른 데이터셋

- MVSEC (Multi-Vehicle Stereo Event Camera)
- Event Camera Dataset (TUM)
- M3ED (Multimodal Multi-View Event Dataset)

## 참고문헌

1. Gehrig et al., "DSEC: A Stereo Event Camera Dataset for Driving Scenarios", RAL 2021
2. Zhou et al., "ESVO2: Direct Visual-Inertial Odometry with Stereo Event Cameras", arXiv 2022
3. Xu et al., "FAST-LIO: A Fast, Robust LiDAR-Inertial Odometry Package", RA-L 2021
4. Shan et al., "LIO-SAM: Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping", IROS 2020

## 연락처

프로젝트 관련 문의:
- GitHub Issues: [repository URL]
- Email: [contact email]
