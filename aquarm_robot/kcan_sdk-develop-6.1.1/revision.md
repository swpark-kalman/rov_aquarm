# Revision History

## Version 6.1.1
1. Python binding 빌드 타겟 추가
- CMake 옵션 `BUILD_PYTHON_LIB` 추가 (기본 ON)
- `pybind11` 기반 모듈 `kcan_sdk_py` 빌드 지원
- 산출물: `python/kcan_sdk_py.cpython-3xx-*.so`

2. Joint/NMT 피드백 API 확장
- SDK 버전 상수 업데이트: `KCAN_SDK_VERSION = 6.1.1`
- NMT 상태 수신 저장 및 조회 API 추가: `get_nmt_states()`
- Joint 수신 업데이트 플래그 API 추가
    - `is_joint_updated(int idx)`
    - `is_all_joints_updated()`
- SYNC 송신 시 joint update 플래그 초기화 동작 추가

## Version 6.1
1. Optional CAN mirror 기능 추가
- UDP 송수신 frame을 선택적으로 SocketCAN으로 mirror 가능
- candump 기반 frame debugging 지원
- 기본값 OFF, 필요 시 enable_can_mirror()로 활성화

## Version 6.0
1. UDP-only 통신 구조로 전환 (SocketCAN/CAN-FD/KCAN_HUB 불필요)
- CAN 인터페이스에 의존하지 않고 robot_ip + remote_port + local_port 기반 UDP 소켓만으로 송수신
- UDP payload는 CAN-FD frame 포맷을 사용하여 로봇측 게이트웨이와 동일 포맷으로 호환

2. Test 프로그램을 UDP 엔드포인트 기반으로 표준화
- monitor / command / read / write 테스트 코드를 모두 <robot_ip> <remote_port> <local_port> 인자 체계로 통일

## Version 5.0
1. kcan_hub 기능(UDP↔CAN 브릿지)을 SDK 내부로 통합
2. 네트워크 설정(IP, Port)을 생성자 기반 Runtime Configuration 방식으로 지원 (재빌드 없이 설정 변경 가능)
3. CAN 필요

## Version 4.0
1. KA-U6017-120-KDH 펌웨어 지원
- KA-U6017-120-KDH 기반 CAN-FD 통신 구조에 맞춰 SDK 구조 재정비
- Broadcast PDO 기반 다축 Joint 제어 구조 확정

2. SDO 읽기/쓰기 및 Flash 저장 기능 안정화
- SDO Upload / Download 기능 정리
- 파라미터 Flash 저장 기능 추가

## Version 3.0 (for kcan)
1. 기존 grab_sdk를 기반으로 한 구조를 KcanSDK로 리팩토링
- 전역 변수 제거 및 클래스 구조화
- 모든 인터페이스를 KcanSDK 클래스 내부 멤버 함수로 재구성
- 기존 글로벌 함수 제거

2. 조인트 수 가변화를 위한 std::vector 기반 구조 도입
- 고정 배열 → vector로 변경
- 생성자에서 조인트 개수 동적 설정 가능

3. 조인트별 제어 모드 개별 지정 기능 추가
- 생성자 오버로드
    - KcanSDK(int joint_num, ControlMode mode) → 전 조인트 동일 모드
    - KcanSDK(int joint_num, const std::vector<ControlMode>& modes) → 조인트별 개별 모드 지정
    - ControlMode: Position, Velocity, Torque

4. send_joint_hybrid() 기능 추가
- 각 조인트의 제어 모드에 따라 적절한 값 전송
    - Position → 목표 위치
    - Velocity → 목표 속도
    - Torque → 목표 토크
- 하이브리드 명령은 CAN ID = 0x500으로 전송

## Grab_sdk, Kcan_Sdk 비교
### 1. 초기화 및 연결/종료 관련 함수

| 기능        | `grab_sdk`               | `kcan_sdk`                                   |
| --------- | ------------------------ | -------------------------------------------- |
| 연결        | `connect()`              | `KcanSDK::connect()`                         |
| 연결 해제     | `disconnect()`           | `KcanSDK::disconnect()`                      |
| 인터페이스 확인  | `is_interface_up()`      | `is_interface_up()` *(static, 동일 구현)*        |
| 소켓 열기     | `open_can_socket()`      | `open_can_socket()` *(static, 동일 구현)*        |
| 수신 쓰레드 시작 | `start_receive_thread()` | 내부: `pthread_create(&receive_thread_, ...)`  |
| 수신 쓰레드 중지 | `stop_receive_thread()`  | 내부: `pthread_join(receive_thread_, nullptr)` |


### 2. 주기적 SYNC 관련

| 기능         | grab\_sdk              | kcan\_sdk               |
| ---------- | ---------------------- | ----------------------- |
| SYNC 전송    | `send_sync()`          | `send_sync_internal()`  |
| SYNC 루프 시작 | `send_sync_periodic()` | `KcanSDK::start_sync()` |
| SYNC 루프 종료 | `stop_sync_periodic()` | `KcanSDK::stop_sync()`  |

### 3. 제어 명령 관련 (모터에 명령 보내기)

| 기능              | `grab_sdk`              | `kcan_sdk`                                 |
| --------------- | ----------------------- | ------------------------------------------ |
| 모터 활성화          | `send_operational()`    | `KcanSDK::send_operational()`              |
| 긴급 정지           | `send_stop()`           | `KcanSDK::send_stop()`                     |
| 위치 제어           | `send_joint_position()` | `KcanSDK::send_joint_position()`           |
| 속도 제어           | `send_joint_velocity()` | `KcanSDK::send_joint_velocity()`           |
| 토크 제어           | `send_joint_torque()`   | `KcanSDK::send_joint_torque()`             |
| 혼합 제어 (조인트별 모드) | 없음                    | `KcanSDK::send_joint_hybrid()` *(추가 기능)* |


### 4. 상태 수신 및 반환

| 기능           | `grab_sdk`            | `kcan_sdk`                    |
| ------------ | --------------------- | ----------------------------- |
| 개별 조인트 상태 조회 | `get_joint_state()`   | `KcanSDK::get_joint_state()`  |
| 전체 조인트 상태 조회 | `get_joint_states()`  | `KcanSDK::get_joint_states()` |
| 수신 처리 함수     | `receive_thread_fn()` | `receive_thread_fn()`         |
 


## Version 2.0 (for grab)
- grab_sdk.cpp의 disconnect()에서 send_stop() 호출 제거
- ./test_grab_sdk_monitor 전원이 인가된 상태에서 계속 동작 가능하도록 개선
- vcan용 kcan_udp_bridge.c를 kcan_udp_bridge.cpp로 변경 및 CMake 빌드 항목 추가
- setup_can.sh 실행 시 kcan_udp_bridge 백그라운드 실행 문제 수정
    - run_can.sh의 백그라운드 실행 방식 개선
    - delete_can.sh를 통해 잔여 vcan 인터페이스 정리


## Version 1.0 (for grab)
- pcan/vcan 통합 지원
    - setup_can.sh를 통해 CAN 인터페이스(pcan, vcan) 활성화
- vcan용 kcan_udp_bridge.c 기반 빌드
- 버전 관리 체계 도입