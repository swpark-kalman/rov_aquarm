# KCAN SDK 6.1.1
- kcan_sdk 6.1은 kcan_hub없이 사용됩니다.
- 필요 시 CAN mirror 기능을 활성화하면 vcan 인터페이스에서 candump로 로그를 확인할 수 있습니다.

# Introduction
- KCAN SDK는 UDP 기반으로 CAN-FD frame payload를 송수신하여 Kalman actuator system을 제어하는 C++ SDK 입니다.
- 지원 기능:
    - Optional CAN mirror (UDP ↔ SocketCAN debug)
    - Joint 상태 수신 (Position / Velocity / Torque)
    - Joint 명령 전송 (Multi-axis broadcast)
    - SDO 기반 파라미터 읽기 / 쓰기
    - 파라미터 영구 저장
    - NMT 상태 제어
    - SYNC 기반 실시간 제어 지원

- 상세 아키텍처 및 프로토콜 설명은 Notion Manual을 참고하세요.   
(https://www.notion.so/httpswwwkalmankr/V6-0-KCAN_SDK-KA-U6017-120-KDH-V2-Manual-318e4c4d0d97803b960fd55a5aca03db?source=copy_link)

## 요구 사항
- 시스템 환경
	- Linux (권장)
    - UDP 네트워크 연결(로봇 IP 접근 가능)
```
sudo apt install can-utils
pip3 install python-can

# Python binding 빌드 시 필요
sudo apt install pybind11-dev
```

## CAN mirror를 사용하는 경우
- can 설치
```
sudo apt install can-utils
pip3 install python-can
```

- VCAN 인터페이스 생성
```bash
# 사용할 vcan을 활성화
sudo modprobe vcan

sudo ip link add dev vcan0 type vcan
sudo ip link set vcan0 up

sudo ip link add dev vcan1 type vcan
sudo ip link set vcan1 up

sudo ip link add dev vcan2 type vcan
sudo ip link set vcan2 up
```

## Build
```
    mkdir build
    cd build

    cmake ..
    make
```

- Python binding 제외 빌드
```
    cmake .. -DBUILD_PYTHON_LIB=OFF
    make
```

- lib folder  : 라이브러리 build 결과물, libkalman_kcan.so
- test folder : 라이브러리의 test용 프로그램
- python folder : python module 결과물 (예: kcan_sdk_py.cpython-3xx-*.so)


## CAN 인터페이스 설정
### 1. 이더넷 설정 (VCAN인 경우)
- Pv4 Method : manual
- Address : 169.254.200.2
- Netmask : 255.255.255.0
- Gateway : 169.254.200.1


## Test

- Joint 상태 모니터링 실행
```
cd build
# 생성자를 통해 사용할 ip, port 생성 가능
./test_monitor <robot_ip> <remote_port> <local_port>
ex. ./test_monitor 169.254.200.10 21000 21001
```

- Joint 명령 전송
```
# 생성자를 통해 사용할 ip, port 생성 가능

# 조인트에 position 명령
./test_position_command <robot_ip> <remote_port> <local_port> <j1> <j2> ... <jN>
```

- Mirror로 값 받아오기
```
# --mirror 옵션을 줄 때만 mirror 활성화
# 원하는 vcan interface를 직접 지정

# 왼팔 예시
./test_mirror 169.254.200.10 21000 21001 --mirror vcan1

# 오른팔 예시
./test_mirror 169.254.200.10 21000 21001 --mirror vcan2
```