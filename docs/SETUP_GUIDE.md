# DSEC Event Camera Evaluation - 상세 설치 가이드

이 문서는 DSEC 이벤트 카메라 평가 프로젝트의 상세 설치 및 설정 가이드입니다.

## 목차

1. [시스템 요구사항](#시스템-요구사항)
2. [단계별 설치](#단계별-설치)
3. [데이터셋 준비](#데이터셋-준비)
4. [검증 및 테스트](#검증-및-테스트)
5. [문제 해결](#문제-해결)

## 시스템 요구사항

### 하드웨어

- **CPU**: Intel Core i7 이상 (멀티코어 권장)
- **RAM**: 16GB 이상 (32GB 권장)
- **저장공간**: 500GB 이상의 여유 공간
  - DSEC 시퀀스 1개당 약 20-50GB 필요
  - 처리 결과를 위한 추가 공간
- **GPU**: (선택사항) NVIDIA GPU with CUDA support
  - LiDAR processing 가속화
  - Event processing 가속화

### 소프트웨어

- **운영체제**: Ubuntu 20.04 LTS (권장)
  - Ubuntu 18.04도 가능하나 ROS Melodic 필요
- **Python**: 3.8 이상
- **ROS**: Noetic (Ubuntu 20.04) 또는 Melodic (Ubuntu 18.04)
- **CUDA**: 11.0 이상 (GPU 사용 시)

## 단계별 설치

### 1. 기본 시스템 패키지 설치

```bash
# 시스템 업데이트
sudo apt-get update
sudo apt-get upgrade -y

# 필수 도구 설치
sudo apt-get install -y \
    build-essential \
    cmake \
    git \
    wget \
    curl \
    unzip \
    python3-pip \
    python3-dev
```

### 2. ROS Noetic 설치

```bash
# ROS 리포지토리 추가
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'

# 키 추가
sudo apt-key adv --keyserver 'hkp://keyserver.ubuntu.com:80' --recv-key C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654

# 패키지 목록 업데이트
sudo apt-get update

# ROS Noetic 전체 설치
sudo apt-get install -y ros-noetic-desktop-full

# 환경 설정
echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
source ~/.bashrc

# ROS 의존성 도구
sudo apt-get install -y \
    python3-rosdep \
    python3-rosinstall \
    python3-rosinstall-generator \
    python3-wstool \
    build-essential

# rosdep 초기화
sudo rosdep init
rosdep update
```

### 3. ROS 추가 패키지 설치

```bash
# Velodyne 드라이버
sudo apt-get install -y ros-noetic-velodyne

# PCL (Point Cloud Library)
sudo apt-get install -y ros-noetic-pcl-ros ros-noetic-pcl-conversions

# TF 및 기타 유틸리티
sudo apt-get install -y \
    ros-noetic-tf \
    ros-noetic-eigen-conversions \
    ros-noetic-cv-bridge
```

### 4. Python 의존성 설치

```bash
# pip 업그레이드
pip3 install --upgrade pip

# 프로젝트로 이동
cd /path/to/desc

# 의존성 설치
pip3 install -r requirements.txt

# ROS Python 패키지 (rospypi)
pip3 install --extra-index-url https://rospypi.github.io/simple/ \
    rospy \
    rosbag \
    sensor-msgs \
    geometry-msgs \
    dvs-msgs
```

### 5. Catkin 워크스페이스 설정

```bash
# 워크스페이스 생성
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws

# 초기 빌드
catkin_make

# 환경 설정
echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 6. FAST-LIO 설치

```bash
cd ~/catkin_ws/src

# FAST-LIO 클론
git clone https://github.com/hku-mars/FAST_LIO.git

# 의존성 확인 및 설치
cd FAST_LIO
git submodule update --init --recursive

# 필요한 라이브러리 설치
sudo apt-get install -y \
    libboost-all-dev \
    libeigen3-dev \
    libopencv-dev \
    libtbb-dev

# 빌드
cd ~/catkin_ws
catkin_make

# 빌드 확인
source devel/setup.bash
rospack find fast_lio
```

### 7. ESVO2 설치

```bash
# ESVO2 워크스페이스 생성
mkdir -p ~/esvo2_ws/src
cd ~/esvo2_ws/src

# ESVO2 및 의존성 클론
git clone https://github.com/NAIL-HNU/ESVO2.git

# rpg_dvs_ros 등 의존성
git clone https://github.com/uzh-rpg/rpg_dvs_ros.git

# 빌드
cd ~/esvo2_ws
catkin_make

# 환경 설정
echo "source ~/esvo2_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc

# 빌드 확인
rospack find esvo2_core
```

## 데이터셋 준비

### DSEC 데이터셋 다운로드

```bash
cd /path/to/desc

# 테스트용 시퀀스 다운로드 (zurich_city_01_a)
python3 scripts/download/download_dsec.py \
    --sequences zurich_city_01_a \
    --modalities all \
    --output-dir data/raw

# 다운로드 확인
ls -lh data/raw/zurich_city_01_a/
```

예상 디렉토리 구조:
```
data/raw/zurich_city_01_a/
├── events/
│   ├── left/
│   │   └── events.h5
│   └── right/
│       └── events.h5
├── lidar_imu/
│   └── lidar_imu.bag
└── calibration.yaml
```

## 검증 및 테스트

### 1. ROS 환경 확인

```bash
# ROS 버전 확인
rosversion -d
# 출력: noetic

# 환경 변수 확인
env | grep ROS
```

### 2. 의존성 확인

```bash
# Python 패키지
python3 -c "import numpy, scipy, matplotlib, h5py, rosbag; print('All Python packages OK')"

# ROS 패키지
rospack list | grep -E "(fast_lio|esvo2|velodyne)"
```

### 3. 간단한 테스트 실행

```bash
# rosbag 정보 확인
rosbag info data/raw/zurich_city_01_a/lidar_imu/lidar_imu.bag

# 토픽 리스트 확인
python3 scripts/preprocessing/extract_rosbag.py \
    data/raw/zurich_city_01_a/lidar_imu/lidar_imu.bag \
    --list-topics
```

### 4. 전체 파이프라인 테스트 (dry-run)

```bash
# 설정 확인
python3 run_evaluation.py --help

# 특정 단계만 테스트
python3 run_evaluation.py \
    --sequence zurich_city_01_a \
    --skip-download \
    --steps extract
```

## 문제 해결

### ROS 빌드 오류

**증상**: catkin_make 실패

**해결**:
```bash
# 워크스페이스 클린
cd ~/catkin_ws
catkin_make clean

# 의존성 재설치
rosdep install --from-paths src --ignore-src -r -y

# 재빌드
catkin_make
```

### Python 패키지 충돌

**증상**: Import error 또는 버전 충돌

**해결**:
```bash
# 가상환경 사용 (권장)
python3 -m venv venv
source venv/bin/activate

# 의존성 재설치
pip install -r requirements.txt
```

### rosbag 읽기 오류

**증상**: "Unable to open bag file"

**해결**:
```bash
# 파일 권한 확인
chmod 644 data/raw/*/lidar_imu/*.bag

# rosbag 검증
rosbag check your_bag.bag

# 손상된 경우 복구 시도
rosbag reindex your_bag.bag
```

### FAST-LIO 실행 오류

**증상**: "livox_ros_driver not found"

**해결**:
```bash
cd ~/catkin_ws/src
git clone https://github.com/Livox-SDK/livox_ros_driver.git

cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### 메모리 부족

**증상**: "Killed" 메시지와 함께 프로세스 종료

**해결**:
```bash
# 스왑 공간 증가
sudo fallocate -l 16G /swapfile
sudo chmod 600 /swapfile
sudo mkswap /swapfile
sudo swapon /swapfile

# 영구 설정
echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab

# 또는 처리할 데이터 양 줄이기
# - 더 짧은 시퀀스 사용
# - 이벤트 샘플링 간격 증가
```

## 다음 단계

설치가 완료되면:

1. [메인 README](../README.md)의 "사용 방법" 참조
2. 샘플 시퀀스로 전체 파이프라인 실행
3. 결과 확인 및 분석

## 추가 리소스

- ROS 튜토리얼: http://wiki.ros.org/ROS/Tutorials
- FAST-LIO 문서: https://github.com/hku-mars/FAST_LIO
- ESVO2 문서: https://github.com/NAIL-HNU/ESVO2
- DSEC 공식 문서: https://dsec.ifi.uzh.ch/
