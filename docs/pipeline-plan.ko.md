# Wi-Fi·웹 UI·YOLO·제어 파이프라인 계획

작성일: 2026-10-30. **이 문서는 설계 제안이며 구현·장비 검증 완료를 의미하지 않는다.** Ethernet 성공 기준은 [매뉴얼](ethernet-camera-manual.ko.md)을 따른다.

2026-11-01 구현 메모: M1·M2 초기 코드를 `laptop/`에 추가했다. Windows 일반 OpenCV wheel용
GStreamer 로컬 JPEG bridge와 선택형 appsink backend를 제공한다. 설치·구현 범위와 검증 한계는
[YOLO 실행 매뉴얼](yolo-laptop.ko.md)을 따른다. 아래 단계별 장비 완료 기준은 별도로 검증해야 한다.

## 1. 목표 및 설계 결정

Pi는 카메라 캡처·전송과 최종 구동 제어를 담당하고, Windows 랩탑은 영상 수신·YOLO 추론·제어 판단·웹 UI 제공을 담당한다. 먼저 Ethernet에서 전체 루프를 완성하고 마지막에 영상·제어 주소를 Wi-Fi 주소로 전환한다. 통신 방식과 인식 로직을 동시에 바꾸지 않아 원인을 분리한다.

| 구분 | 현재 근거 / 계획 |
|---|---|
| 확인됨 | Pi 4, U20CAM-720P 2대, MJPEG 720p30, RTP/UDP 5000·5002, Ethernet 동시 표시 |
| 제안 | 랩탑 GStreamer appsink 수신, 최신 프레임 큐, YOLO worker, HTTP 웹 UI, UDP 제어 6000 |
| 미정 | OS·Python·GStreamer 버전, 랩탑 GPU, YOLO 모델/가중치/대상 클래스, 모터 드라이버와 명령 단위, Wi-Fi 장치·AP |
| 미검증 | 전체 지연, 실제 FPS, 패킷 손실, Wi-Fi 거리·간섭, 제어 watchdog 반응 |

## 2. 전체 구성

```mermaid
flowchart LR
  subgraph PI[Raspberry Pi]
    C[USB Cameras 1/2] --> S[GStreamer sender]
    RX[Command receiver] --> G[Validation and watchdog]
    G --> M[Motor adapter]
  end
  subgraph LAPTOP[Windows Laptop]
    R[RTP receiver and decode] --> Q[Latest frame per camera]
    Q --> Y[YOLO worker]
    Y --> P[Control policy]
    P --> TX[Command sender]
    Q --> V[Preview encoder]
    Y --> V
    V --> W[Web backend]
    W --> UI[Browser UI]
    UI -->|Arm / Stop / mode| W
    W --> P
  end
  S -->|Ethernet then Wi-Fi / UDP 5000,5002| R
  TX -->|UDP 6000| RX
  RX -->|ACK and status / UDP 6001| W
```

브라우저에서 현재의 RTP/JPEG UDP 포트를 직접 열어 표시하는 구조는 사용하지 않는다. 랩탑 백엔드가 수신한 영상을 HTTP MJPEG 또는 WebRTC로 변환해 제공한다. 웹 화면의 렌더링 속도가 추론·제어 주기를 막지 않도록 작업을 분리한다.

### 프로토콜과 포트 제안

| 흐름 | 목적지 | 프로토콜 / 포트 | 비고 |
|---|---|---|---|
| Pi Camera 1 → 랩탑 | 랩탑 영상 receiver | RTP/JPEG UDP 5000 | 기존 성공 구성 |
| Pi Camera 2 → 랩탑 | 랩탑 영상 receiver | RTP/JPEG UDP 5002 | 기존 성공 구성 |
| 랩탑 → Pi | Pi command receiver | UDP 6000 | 제안; 영상과 별도 소켓 |
| Pi → 랩탑 | 랩탑 status receiver | UDP 6001 | 제안; ACK·상태, RTP/RTCP 포트 아님 |
| 브라우저 ↔ 랩탑 backend | 127.0.0.1 | HTTP + WebSocket TCP 8000 | 제안; 초기에는 랩탑에서만 접속 |

원본은 RTCP를 구성하지 않았다. 5001/5003 등을 자동으로 열 필요는 없다. WebRTC 도입 시 ICE 미디어 포트 범위를 별도로 정하고 그때 방화벽 문서를 갱신한다.

## 3. 랩탑 영상 수신과 YOLO

### 수신 구현 순서

1. GStreamer 화면 수신으로 Ethernet 기준을 재현한다.
2. Windows에서 GStreamer가 활성화된 OpenCV 빌드 또는 GStreamer 바인딩의 appsink 중 하나를 선택한다. 일반 Python OpenCV 설치만으로 지원된다고 가정하지 않는다.
3. 카메라마다 독립 수신 루프를 두고 JPEG를 BGR 배열로 변환한다. 메모리 stride·크기·수명도 확인한다.
4. 카메라마다 길이 1인 최신 프레임 슬롯을 둔다. 추론 중 새 프레임이 오면 대기 중인 이전 프레임을 덮어쓴다.
5. YOLO는 모델을 한 번 로드하고 두 카메라를 공정하게 처리한다. 우선 단일 추론 worker로 GPU 메모리·동시 호출 문제를 줄이고 처리량 측정 후 확장한다.

[OpenCV의 backend 설정](https://docs.opencv.org/4.x/d0/da7/videoio_overview.html)은 빌드와 런타임 지원에 의존한다. 구현 전 확인 명령:

```powershell
python -c "import cv2; print(cv2.getBuildInformation())"
```

출력에서 GStreamer 지원 여부를 확인한다. 미지원이면 지원 빌드를 준비하거나 GStreamer appsink 바인딩으로 NumPy에 전달한다. DLL 아키텍처와 설치 버전도 일치시킨다.

수신 파이프라인 **설계 예시**(앱에서 사용하는 문자열; `gst-launch` 화면 표시 명령이 아님):

```text
udpsrc port=5000 caps="application/x-rtp,media=video,encoding-name=JPEG,payload=26,clock-rate=90000" ! rtpjitterbuffer latency=30 drop-on-latency=true ! rtpjpegdepay ! jpegdec ! videoconvert ! video/x-raw,format=BGR ! appsink max-buffers=1 drop=true sync=false
```

Camera 2는 5002를 사용한다. [appsink](https://gstreamer.freedesktop.org/documentation/app/appsink.html)의 큐를 제한하며, 최신 버전에서 `drop` 대신 `leaky-type`을 쓰는 경우 설치 버전의 `gst-inspect-1.0 appsink`로 확인하여 대응한다. 앱 큐만 제한해도 OS·decoder 앞단에 지연이 남을 수 있으므로 전체 경로를 측정한다.

### 프레임·검출 인터페이스 제안

| 데이터 | 필수 필드 |
|---|---|
| Frame | camera_id, stream_session_id, frame_id, recv_monotonic_ns, width, height, BGR image |
| Detection | Frame 식별자, infer_start/end_monotonic_ns, model_id, class_id/name, confidence, bbox_xyxy |
| Health | camera_id, last_frame_age_ms, receive_fps, inference_fps, decode_errors, dropped_frames |

frame_id는 초기에는 랩탑 수신 순번이다. Pi 촬영 시각을 뜻하지 않는다. 좌표는 원본 프레임 기준으로 반환하고 리사이즈/letterbox 역변환을 확인한다. 오버레이는 같은 frame_id의 프레임과 검출만 결합한다.

[Ultralytics Predict](https://docs.ultralytics.com/modes/predict/)는 배열 입력과 boxes 결과 처리를 지원한다. 구체 모델은 GPU·대상 클래스·정확도 평가 후 결정하고 패키지 버전, weights 해시, confidence threshold, 입력 크기를 고정한다. YOLO 모델 출력이 곧 모터 명령은 아니다. 별도 정책 계층에서 유효성·신뢰도·영상 최신성·조작 모드를 확인한다.

두 카메라는 동시 송출만 확인되었으며 동기화된 스테레오 카메라가 아니다. 객체 상자 크기를 실제 거리로 바로 환산하지 않는다. 거리 기반 회피가 필요하면 캘리브레이션, 시각 동기화 또는 별도 거리 센서 검증을 추가한다.

## 4. 웹 UI 제공

### 1차 MVP

Python backend(예: FastAPI)와 단순 브라우저 화면을 제안한다. 원본/검출 오버레이 JPEG를 HTTP multipart MJPEG로 전달하고, 상태·설정·정지 요청은 WebSocket/HTTP로 분리한다. HTTP MJPEG는 구현 확인을 위한 선택이며 TCP 정체가 생길 수 있다. 미리보기 프레임을 별도 제한하고 느린 브라우저는 프레임을 버리거나 연결을 종료한다.

제안 endpoint는 `/`(화면), `/streams/{camera_id}.mjpg`(미리보기), `/ws/status`(상태), `/api/control/arm`, `/api/control/disarm`, `/api/control/stop`이다. 아직 존재하는 API가 아니다.

화면에는 두 영상, 카메라 ID, 프레임 나이, 수신/추론 FPS, 모델, 연결 상태, 제어 모드, Pi의 마지막 적용 seq, 오류, 정지 버튼을 표시한다. 네트워크 단절 시 마지막 화면을 생방송처럼 계속 표시하지 않고 STALE/OFFLINE을 표시한다. 시작 상태는 DISARMED이며 재접속만으로 자동 재가동하지 않는다.

### 2차 저지연화

미리보기 지연이 목표를 넘으면 [WebRTC](https://developer.mozilla.org/en-US/docs/Web/API/WebRTC_API)를 평가한다. RTP/JPEG를 WebRTC 소켓에 그대로 넘기는 대신 브라우저와 협상 가능한 코덱으로 인코딩하고 signaling·ICE를 구현한다. 랩탑 내부 시청에는 HTTP MJPEG로 충분한지 먼저 측정한다. 외부 기기 접속이 필요해지면 인증, TLS, 바인딩 주소 및 방화벽을 명시적으로 확장한다.

## 5. Pi 제어 채널 계약

영상과 별도인 UDP 명령은 최신 **목표 상태**를 반복 전송한다. 이동량 누적 명령은 재전송·중복 시 동작이 달라지므로 사용하지 않는다. 초기에는 모터 대신 로그만 출력하는 dry-run receiver로 검증한다.

### 명령 예시와 의미

아래 JSON은 설계 예시다. throttle/steering은 무차원 [-1, 1]이고 실제 속도·조향각 변환은 모터 드라이버 확인 후 정한다.

```json
{
  "version": 1,
  "session_id": "pi-issued-session-token",
  "seq": 42,
  "lease_id": "pi-issued-short-lived-lease",
  "mode": "auto",
  "command": "setpoint",
  "throttle": 0.15,
  "steering": -0.10,
  "source_frame": {"camera_id": "cam1", "frame_id": 218},
  "auth_tag": "hmac-over-canonical-payload"
}
```

Pi는 시작/재무장 시 새 session_id를 발급하고, 주기적으로 짧은 lease_id를 발급한다. Pi가 자체 monotonic clock으로 발급 시각과 만료 시각을 보관한다. 랩탑은 최신 lease를 명령에 넣고 Pi는 **수신 시점에도 살아 있는 lease만** 받아들인다. 만료된 lease는 재사용하지 않는다. 이는 두 장치의 시계 동기화 없이 오래 지연된 명령을 거르는 제안이다. 단순 수신 후 TTL만으로는 네트워크에서 오래 지연된 명령을 판별할 수 없다.

초기 벤치 파라미터 제안: 명령 20 Hz, lease 유효기간 200 ms, 유효 명령 미수신 watchdog 250 ms, 사용 검출의 수신 후 최대 나이 200 ms. 모두 실측 전 임시 값이며 차량 속도·제동거리·최악 지연에 따라 조정한다. 수신 후 프레임 나이는 촬영부터의 실제 나이와 다르므로 촬영 지연도 별도로 측정한다.

### Pi의 수락 조건 및 상태 기계

1. JSON 길이 상한(예: 1 KiB), version, 허용 키/형식, 유한 수치, 범위를 검사한다. NaN/무한대·범위 밖 입력은 거부한다.
2. 공유 비밀에 대한 HMAC, 세션, lease, 단조 증가 seq를 검증한다. 중복·역순·오래된 세션은 적용하지 않고 watchdog도 갱신하지 않는다. 비밀은 저장소에 넣지 않는다.
3. DISARMED에서는 setpoint를 적용하지 않는다. 명시적 arm은 출력 0에서만 허용한다. 모드 전환 시도 정지 후 재무장한다.
4. ARMED에서 유효 setpoint만 적용하며 속도 상한과 변화율 제한을 둔다. 두 카메라를 사용하는 정책이면 하나라도 stale일 때 정지한다.
5. 유효 명령 중단, lease 만료, 통신/프로세스 오류, E-stop 발생 시 출력 0 및 안전 정지로 전이한다. E-stop은 latch하며 명시적 reset·재무장 전까지 유지한다.

정지 요청은 유효 인증·현재 세션 확인 후 seq 역순이라도 정지로 처리할 수 있다. 이후 이전 setpoint로 재출발하지 않도록 세션/arm 상태를 무효화한다. 랩탑은 정지를 반복 전송하고 Pi의 ACK를 확인한다. 정지 패킷도 유실될 수 있으므로 Pi watchdog을 반드시 독립 실행한다.

Pi의 ACK/상태에는 session_id, ack_seq, accepted/reason, applied throttle/steering, armed, fault, watchdog 상태, lease 정보를 담는다. ACK 손실 시 오래된 이동 명령을 재전송하지 않고 새로운 seq의 최신 목표를 보낸다. 랩탑도 ACK timeout이면 DISARMED로 전환한다. heartbeat만 도착한다고 유효 제어 명령 watchdog을 연장하지 않는다.

모터 출력 계층은 애플리케이션 종료·Pi 재부팅에서도 안전 상태가 되도록 드라이버 enable 기본값과 가능하면 독립 하드웨어 watchdog을 확인한다. 소프트웨어 watchdog은 프로세스 전체가 멈추면 동작하지 않을 수 있다. 첫 구동 시험은 바퀴를 띄우고 물리 정지 수단을 확보하여 진행한다.

## 6. Wi-Fi 전환

1. 사용할 Pi 내장 무선 또는 외장 모듈의 모델·드라이버·지원 대역·전원 조건을 확인한다. 외장 USB 모듈은 카메라와 USB 자원을 공유하는지 `lsusb -t`로 확인한다.
2. Pi와 랩탑을 동일한 시험용 AP에 연결하고 클라이언트 격리가 꺼져 있는지 확인한다. SSID 비밀번호는 로컬 설정으로 관리한다.
3. DHCP 할당 주소를 확인하고 필요하면 예약한다. Pi의 `ip -br addr`/`ip route get <LAPTOP_WIFI_IP>`, Windows `ipconfig`로 실제 경로를 확인한다.
4. 영상 송신 목적지, 제어 송신 목적지, 양쪽 수신 바인딩·방화벽 주소/어댑터를 Wi-Fi에 맞춘다. 169.254 Ethernet 설정을 복사하지 않는다.
5. 유선 시험을 종료한 뒤 무선 1대 → 2대 → 추론 → dry-run 제어 → 실제 제어 순으로 확장한다. Wi-Fi 시험 중 유선을 통해 우회 전송되지 않는지 확인한다.
6. 동일 해상도·FPS로 기준을 측정한 뒤 거리·장애물·혼잡을 늘린다. 우선 실제 카메라 지원 범위 내 FPS/해상도를 낮추고 그 다음 코덱 변경을 평가한다.

MJPEG 필요 대역폭은 `평균 JPEG bytes × FPS × 8 × 카메라 수`에 RTP/UDP/IP 및 링크 overhead를 더해 추정한다. 예를 들어 평균 100 kB, 30 fps, 2대면 영상 payload만 약 48 Mbps다(측정값 아님). 평균뿐 아니라 순간 최대와 재전송에 쓰이는 무선 airtime도 여유를 둔다. H.264는 대역폭 절감 후보지만 인코더 지원·부하·GOP·지연을 실측한 뒤 채택한다.

## 7. 구현 단계 및 완료 기준

| 단계 | 산출물 | 통과 기준 |
|---|---|---|
| M0 Ethernet 재현 | 장비/버전 기록, 송수신 로그 | 2대 720p30 요청으로 10분 이상 표시, USB disconnect 없음 |
| M1 앱 수신 | 카메라별 receiver와 최신 프레임 슬롯 | 10분 수신, 프레임 ID 구분, 처리 지연 시 대기열 누적 없음 |
| M2 YOLO | 모델 설정·검출 결과·성능 로그 | 두 카메라 처리, 클래스/좌표 확인, 오래된 결과 폐기 |
| M3 웹 UI | 미리보기·상태·arm/stop | 영상/검출 일치, stale 표시, 브라우저 지연이 제어를 막지 않음 |
| M4 제어 dry-run | 계약·receiver·ACK·watchdog | 유실·역순·중복·재시작·만료 lease 시험 모두 예상대로 거부/정지 |
| M5 벤치 구동 | 모터 adapter·정지 검증 | 통신 단절·프로세스 종료에서 제한 시간 내 정지, 자동 재출발 없음 |
| M6 Wi-Fi | AP/거리별 동일 조건 측정 | 30분 통합 시험, 지연·손실·정지 조건 충족 |
| M7 최적화 | 설정 비교표·고정 버전 | 선택 설정의 재현 결과와 한계 문서화 |

역할 제안: Pi 담당은 캡처·네트워크·모터·watchdog, 랩탑 담당은 receiver·YOLO·backend·UI를 맡고 메시지 계약·통합 시험은 공동 검토한다. 실제 담당자는 팀에서 배정한다.

코드 구현 시 권장 구조는 `pi/`, `laptop/`, `shared/`(메시지 스키마), `configs/`(비밀 없는 예시), `tests/`, `docs/`다. 현재 문서 변경에서는 이 코드가 구현된 것으로 취급하지 않는다.

## 8. 측정과 실패 시험

초기 성능 목표 제안: 카메라별 추론 10 FPS 이상, 영상→명령 적용 end-to-end p95 200 ms 이하, 유효 명령 중단 후 정지 출력 p99 300 ms 이하. 이는 보장값이나 주행 안전성 판정이 아니다. 측정 후 달성 불가 시 속도/정책/영상 설정과 목표를 함께 재검토한다.

랩탑의 monotonic clock으로 수신→추론→명령 송신 구간을 측정한다. Pi clock과 랩탑 clock을 직접 빼서 one-way 지연을 계산하지 않는다. 촬영부터 표시/동작까지는 LED 변화와 화면/출력 표시를 함께 촬영하거나 동기화된 시계 및 오차 범위를 확보한다. RTP timestamp만으로 절대 촬영 시각을 알 수 없다.

카메라별 RTP seq 손실, decode FPS, 큐 drop, inference p50/p95/p99, ACK RTT, 명령 적용 seq, Wi-Fi RSSI·링크 속도, CPU/GPU·온도를 수집한다. RTP 패킷 손실과 프레임 손실을 따로 보고, 계획적인 최신 프레임 drop과 네트워크 손실을 구분한다.

필수 실패 시험: 카메라 한 대 분리, LAN/AP 단절, 랩탑 worker 정지, Pi receiver 강제 종료, 명령 패킷 유실·중복·역순·지연, 이전 세션 replay, 비정상 수치, browser 종료, 재부팅. 각 시험에서 정지 시간과 재무장 필요 여부를 [검증 양식](validation-record.ko.md)에 기록한다.
