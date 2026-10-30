# Caterpillar Robot Console

두 카메라 영상, MPU6050 자세, 더블 디퍼렌셜 Drive/Steering 원격 조종과 로컬 경유점 주행을 묶은 Python 앱이다. **기본 실행은 합성 센서·합성 모터만 쓰는 시뮬레이션**이다. 기존 펌웨어·Pi 코드·설정은 덮어쓰지 않는다.

## 바로 실행: 하드웨어 없는 데모

저장소 루트에서 Python 3.10 이상을 사용한다.

```bash
python3 -m venv .venv-tank
. .venv-tank/bin/activate
python3 -m pip install -r raspberry_pi/tank_stack/requirements.txt
python3 -m raspberry_pi.tank_stack --demo
```

브라우저에서 `http://127.0.0.1:8870`을 열고 터미널의 **UI token**을 입력한다. ARM → 방향키/WASD/화면 버튼을 쓰거나 경유점 주행을 선택한다. 데모의 뒤집기·경사·장애물 입력으로 화면 회전과 정지 동작을 확인할 수 있다. 데모 영상에는 SIMULATION이 표시된다. 데모의 사람 표시와 차량 반응은 YOLO 추론·실제 주행의 검증 결과가 아니다.

Windows는 `python`, 가상환경 활성화는 `.venv-tank\Scripts\Activate.ps1`을 사용하면 된다. Ctrl+C/SIGTERM 종료 시 이 앱이 시작한 모터 세션에 양축 STOP을 시도하고 자기 작업 프로세스만 정리한다.

## 구조

```mermaid
flowchart LR
  C1[전방 카메라 프로세스] --> V[최신 JPEG / UI]
  C2[후방 카메라 프로세스] --> V
  C1 --> Q[크기 제한 최신 프레임 큐]
  C2 --> Q
  Q --> Y[별도 YOLO 프로세스]
  Y --> O[촬영 프레임 + 박스 / 시각 / 정지 구역]
  I[별도 MPU6050 프로세스] --> L[장착축 + gyro bias + LPF]
  L --> K[Quaternion UKF / 예산 초과 시 EKF]
  K --> F[히스테리시스 + 유지시간 / UI 180도 회전]
  K --> S[센서·경사·통신·조종권 검사]
  R[원격 조종] --> S
  A[로컬 경유점 추종 + 거리 입력] --> S
  O --> S
  S --> P[속도 PID / 경사 감속 / 가속도 제한]
  P --> D[실측 DDS 2x2 역변환]
  D --> M[독립 Drive / Steering CTRL + PID]
  M --> E[STM 엔코더 FEED]
  E --> P
```

UKF/EKF는 **자세 추정기**, PID는 **속도 제어기**다. 기본 UKF는 quaternion과 6차원 회전 오차/gyro bias 공분산을 사용한다. Euler 각은 표시만 하므로 뒤집힘에서 Euler 상태 특이점을 통과시키지 않는다. 가속도 크기·혁신·공분산·시각을 검사하며, 연속 계산 예산 초과 시 정상 상태에 한해 EKF로 바꾼다. 수치 이상은 정상이라고 꾸미지 않는다. 추정 품질 저하 때 원격 조종은 보수적 속도 PID로 제한하고, 자율주행은 중단한다. IMU 입력 자체의 이상/신선도 상실은 양축 정지다.

화면은 중력 방향 z의 히스테리시스(±0.35), 0.5초 유지시간과 추정 신뢰도를 사용해 0/180도로 전환한다. 카메라 장착 회전은 카메라마다 추가한다. **화면 회전은 조종 방향 자동 반전이 아니다.** 기본값은 전복·설정한 경사 초과 시 구동을 중단한다. 뒤집힌 상태 주행을 허용하려면 별도 기구·제동 검증이 필요하다.

카메라 2개와 YOLO는 각각 독립 프로세스다. 느린 추론이나 한 카메라의 정지가 다른 영상·IMU·호스트 제어 루프를 직접 기다리게 하지 않는다. 프레임 큐는 제한되며 오래된 영상을 쌓지 않는다. 기본 UI는 실시간 원본이고 **YOLO 분석 프레임 보기**를 켜면 해당 촬영 프레임과 박스를 함께 본다. 오래된 박스를 최신 영상에 겹치지 않는다. 추론 지연/촬영 시각은 따로 관리한다. Python/운영체제/USB의 hard realtime 보장을 뜻하지 않는다.

## Raspberry Pi 준비

Pi 3 B+에서도 설정을 낮춰 사용할 수 있도록 640×360, 영상 10 Hz, YOLO 추론 최대 2 Hz, 단일 추론 CPU thread를 기본으로 했다. 이는 **목표 설정이며 Pi에서 측정한 FPS나 지연 보장이 아니다.** Ultralytics/PyTorch 패키지가 OS·Python·ARM 아키텍처를 지원하는지 먼저 확인한다. 특히 32비트 OS에서 설치가 안 되는 경우 설치를 강제하지 않는다. 이 단계에서는 원본 영상/IMU 모니터를 쓰고 YOLO용 실행 환경을 별도로 준비한다.

```bash
sudo apt update
sudo apt install python3-venv python3-pip i2c-tools
python3 -m pip install -r raspberry_pi/tank_stack/requirements-hardware.txt
# YOLO를 사용할 호환 환경에서만 추가 설치
python3 -m pip install -r raspberry_pi/tank_stack/requirements-yolo.txt
```

CSI 카메라에는 Raspberry Pi OS에서 제공하는 `python3-picamera2`를 별도로 사용한다. pip venv에서 OS Picamera2를 쓰려면 `python3 -m venv --system-site-packages .venv-tank` 방식으로 준비한다. [공식 카메라 문서](https://www.raspberrypi.com/documentation/accessories/camera-software.html)에 따르면 Pi 3 B+의 한 CSI 포트에 mux로 연결한 두 CSI 카메라는 동시에 사용할 수 없다. 두 USB 카메라 또는 CSI 1개+USB 1개 등 실제 가능한 입력을 설정한다. 이 코드가 CSI 포트를 추가하지는 않는다.

MPU6050 배선은 기존 software I2C bus 3 그대로다.

| MPU6050 | Pi 물리 핀 / BCM |
|---|---|
| VCC | 17 / 3.3V |
| GND | 20 / GND |
| SDA | 16 / GPIO23 |
| SCL | 18 / GPIO24 |

현재 OS의 실제 부팅 설정 파일에 다음을 설정하고 필요한 재부팅 후 bus를 확인한다. 이 앱은 부팅 설정을 바꾸거나 sudo를 실행하지 않는다.

```ini
dtoverlay=i2c-gpio,bus=3,i2c_gpio_sda=23,i2c_gpio_scl=24
```

```bash
i2cdetect -l
i2cdetect -y 3
```

주소는 0x68 → 0x69 순서로 WHO_AM_I를 확인한다. ±2g, ±250deg/s, 14-byte 일괄 읽기, LPF 이전 원시값·온도를 보존한다. 장착행렬은 body x=전진, y=좌측, z=위쪽 기준의 **det +1 회전행렬**로 보정한다. 기본 identity/gyro bias 0은 검증된 보정값이 아니다. 다른 센서의 기존 보정 파일을 자동으로 가져오지 않는다.

## 실제 센서·영상 모니터

실제 설정은 저장소 밖 또는 Git 제외된 `*.local.json`에 둔다. 포트 두 개를 채워야 serial 수신이 가능하다. USB라면 `/dev/serial/by-id/...` 등 실제로 각 보드와 대응시킨 주소를 사용한다. `/dev/ttyACM0` 순서만으로 Drive/Steering을 정하지 않는다.

```bash
cp raspberry_pi/tank_stack/config.example.json tank.local.json
# 실제 drive_port / steering_port / camera source를 편집
export TANK_UI_TOKEN="$(python3 -c 'import secrets; print(secrets.token_urlsafe(32))')"
python3 -m raspberry_pi.tank_stack --hardware --config tank.local.json
```

이 명령에는 `--allow-motors`가 없으므로 **수신 전용**이며 ARM 요청을 거부한다. 실제 카메라/I2C/serial을 열지만 모터 명령은 송신하지 않는다. 이 앱 외의 프로그램/STM이 이미 내는 출력까지 끄는 기능은 아니다. 예전 대시보드·IMU reader·다른 motor owner와 동시에 같은 장치를 열지 않는다.

OpenCV `source`는 USB 숫자 index, `/dev/v4l/by-id/...`, 영상 파일 또는 명시적 스트림 URL을 받을 수 있다. Picamera2는 `kind: "picamera2"`, 정수 camera index를 사용한다. URL의 암호를 Git에 커밋하지 않는다. 모터 통신은 기존 GPIO UART 두 경로 또는 두 독립 USB 경로를 사용하며, 실제 UART/VCP TX 충돌과 공통 접지 조건을 먼저 확인한다. 이 앱은 GPIO17/27 software UART factory를 제공하지 않는다. 그 경로를 쓰려면 검증된 별도 serial 인터페이스가 필요하다.

## YOLO

`vision.yolo`를 true로, `model_path`를 **이미 준비한 로컬 Ultralytics 호환 detect 모델 파일**의 경로로 설정한다. `.pt`/`.onnx` 등 실제 설치 환경이 지원하는 형식을 사용한다. 모델 자동 다운로드·학습은 하지 않는다. 클래스 이름·좌표·신뢰도를 [공식 predict API](https://docs.ultralytics.com/modes/predict/)에서 받아 표시하고, 지정 클래스가 영상 중앙 하단의 정지 구역에 들어오면 주행을 중단한다.

모델/라이브러리는 동봉하지 않는다. Ultralytics 및 그 모델의 [AGPL/Enterprise 라이선스](https://www.ultralytics.com/license)를 별도로 확인한다. 이 저장소 전체 라이선스를 자동 변경하지 않는다. 탐지되지 않은 물체·벽·낭떠러지까지 검출한다고 가정하지 않으며 bounding box 크기를 미터 거리로 바꾸지 않는다.

## 실제 모터 연결 전: DDS·펌웨어 계약

모터는 왼쪽/오른쪽 트랙이 아니라 **Drive와 Steering 입력축**이다. 설정의 실측 행렬 K는 다음 단위다.

```text
[차체 전진속도 m/s]       [Drive RPM / 60]
[차체 yaw rate rad/s] = K [Steering RPM / 60]

명령 모터 RPM = 60 × inverse(K) × [전진속도, yaw rate]
```

K의 첫 행은 m/모터회전, 둘째 행은 rad/모터회전이다. 교차항·부호·감속비를 실제 기구에서 식별해야 한다. 기어박스에 결합되지 않은 모터축 엔코더를 차체 이동거리로 사용하지 않는다. 기본 K=null이며 실제 구동은 차단된다. 데모의 행렬은 합성 모델일 뿐이다.

어댑터는 **legacy FEED/CTRL + MODE,PID** 전용이다. `FEED,sample_ms,angle,rpm,applied,encoder_valid,mode,fault,seq`를 받고 양쪽 zero CTRL handshake 후 속도 명령을 전송한다. 2회 이상의 capture 시각 진행, source/수신 신선도, ACK, 모드, fault, writer seq를 검사한다. 부분 송신/timeout/한쪽 오류는 양쪽 STOP을 시도한다. 자동 재접속/재아밍은 없다.

**BENCH ARM/RUN, PROTO4/CMDC4, V5 출력 잠금 ELF는 이 어댑터와 호환되지 않는다.** `commissioning`에 실제 firmware·encoder·장착축·K·독립 정지·제동·역전·영상 지연의 확인 근거와 두 보드의 서로 다른 ID가 필요하다. ID/flags는 외부 확인 주장이고 wire 인증이 아니다. 단지 true로 바꾸는 것으로 보정을 대신하지 않는다. 현재 저장소의 기존 firmware 상태를 이 앱이 자동으로 변경하거나 구동 가능하다고 판정하지 않는다.

검증된 동일 프로토콜의 실제 속도 PID 펌웨어와 기구 준비가 끝난 후에만:

```bash
# 실제 모터 출력이 가능해지는 실행 모드 — 시작 자체로 회전하지는 않음
python3 -m raspberry_pi.tank_stack --hardware --config tank.local.json --allow-motors
```

그 뒤 UI에서 별도 ARM과 조종/자율 명령이 있어야 한다. UI의 armed는 **Pi 조종권/zero handshake 상태**이며 전력단의 실제 아밍 증명은 아니다. 물리적인 모터 전원 차단 수단을 별도로 둔다. 이 작업에서는 실제 보드 flash·Pi SSH 배포·모터 구동을 하지 않았다.

## 경사·원격·자율

- **원격:** 단일 operator lease, 단조 증가 seq, 0.4초 heartbeat 만료, 탭 이탈/blur/ESC/STOP 해제. 만료된 lease는 늦게 도착한 명령으로 살아나지 않는다. 정상 zero 속도와 명시 STOP을 구분한다.
- **경사:** pitch에 비례해 속도를 낮추고, 설정된 pitch/roll 초과·전복·stall/overspeed 시 정지한다. 속도 PID와 anti-windup, 가속도 제한을 적용한다. `grade_feedforward_m_s`는 식별 전 0이다. 실제 등판 능력·마찰/미끄럼·하중·전류/토크·내리막 제동은 실물 확인이 필요하며, 기본 25°가 가능한 등판각이라는 뜻은 아니다.
- **자율:** 앱 시작 기준의 로컬 [x,y] 경유점 추종, geofence, 목표 근처 감속/완료 정지다. 엔코더 RPM과 K로 dead reckoning하며 GPS/SLAM/절대 yaw가 아니다. 센서/통신이 끊기면 오도메트리의 연속성을 상실한 것으로 표시하며 재시작 전 자율 재개를 허용하지 않는다. UKF가 건강하지 않으면 자율을 중단한다.
- **장애물:** YOLO는 추가 시각 정지 조건이다. 자율주행에는 검증된 별도 거리 센서 입력을 0.3초 이내에 계속 받아야 하고, 전진 방향 카메라/YOLO 결과도 신선해야 한다. 경로 우회·SLAM·험지 자유 탐색·낭떠러지 감지는 구현하지 않았다.

별도 거리 센서 driver가 측정값을 전달할 인터페이스:

```bash
export TANK_RANGE_TOKEN="$(python3 -c 'import secrets; print(secrets.token_urlsafe(32))')"
# 앱 시작 전에 위 환경변수를 설정. 다음은 센서 driver가 매번 증가하는 seq로 호출하는 형태.
curl -X POST http://127.0.0.1:8870/api/range \
  -H "X-Tank-Token: $TANK_RANGE_TOKEN" -H 'Content-Type: application/json' \
  -d '{"role":"front","distance_m":1.2,"seq":1}'
```

예제 1.2m를 실제 측정 대신 반복 송신하지 않는다. 센서 driver·장착/제동 거리 보정·취득 지연 검증은 별도이며 서버 수신 시각만으로 실제 취득 신선도를 증명하지 않는다. 기본 0.6m 정지 구역 역시 저속 시험용 소프트웨어 값이며 실측 정지거리 보장이 아니다.

## 원격 접속과 시험

다른 PC에서 보려면 현장 LAN/VPN에서 명시적으로 `--bind 0.0.0.0`을 사용하고 `http://PI의_IP:8870`으로 접속한다. 토큰은 URL에 넣지 않고 헤더로 전송한다. 외부 인터넷에 이 HTTP 서버를 직접 노출하지 않는다. 부팅 자동실행 서비스, 자동 sudo·설치·Git push·flash 기능은 앱에 없다.

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -B -m unittest raspberry_pi.tank_stack.tests.test_stack -v
python3 -m raspberry_pi.tank_stack --demo --run-seconds 3
```

시험은 합성 IMU/모터/시각, 가짜 serial과 detector result, localhost HTTP를 사용한다. 실제 카메라·MPU6050·YOLO 가중치·Pi 성능·배터리·두 STM·모터 검증과 구분한다. 신규 검증 결과와 한계는 [검증 기록](VALIDATION.md)에 기록한다.
