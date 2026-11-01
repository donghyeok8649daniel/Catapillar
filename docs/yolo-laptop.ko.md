# Windows 랩탑 YOLO 실행 (M1·M2 초기 구현)

Pi의 기존 RTP/JPEG 송출 명령은 그대로 사용한다. Python 앱이 UDP 5000/5002를
받아 두 화면에 검출 상자를 표시한다. 모터 명령 전송, 웹 UI, Wi-Fi 통합은 아직 없다.
모델은 시험 시작용 `yolo11n.pt`이며 실제 대상 클래스·GPU·정확도에 맞춘 최종 선택은 아니다.

## 1. 설치

64-bit Python 3.11 이상(검증 환경 3.12), 기존 GStreamer MSVC x86_64 Runtime이 필요하다.
아래 명령은 저장소 루트에서 일반 PowerShell로 실행한다. 방화벽 설정 외에는 관리자 권한이 필요 없다.

```powershell
cd F:\KAIST\MR\Catapillar
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-tested-windows.txt
.\.venv\Scripts\python.exe -m pip install --no-deps -e .
.\.venv\Scripts\python.exe -m laptop --doctor
```

이 작업에서 만든 `.venv`가 이미 있으면 재생성하지 않고 마지막 진단 명령부터 실행한다.
`py` 또는 `python`이 Microsoft Store 안내로 연결되면 Python 3.12를 설치하거나 실제
`python.exe` 경로를 지정한다. PowerShell 실행 정책 변경 없이 가상환경 실행 파일을 직접 사용한다.

일반 설치는 `python -m pip install -e .`로도 가능하지만 버전이 달라질 수 있다.
`requirements-tested-windows.txt`는 CPU 검증 환경의 패키지 버전 목록이다. GPU용 PyTorch는
장치·드라이버에 맞춰 별도 설치하고 그 환경을 다시 기록한다.

## 2. 수신 방식

기본 `receiver.backend = "gst-bridge"`는 pip OpenCV에서 동작한다.

```text
Pi RTP/JPEG UDP → GStreamer rtpjpegdepay → 제한 큐 → multipart JPEG
  → 랩탑 내부 127.0.0.1 TCP → 최신 JPEG 슬롯 → OpenCV decode
  → 카메라별 최신 BGR 슬롯 → 단일 YOLO worker → OpenCV 화면
```

계획의 appsink를 Windows에서 바로 쓰려면 GStreamer 지원 OpenCV 빌드가 필요하므로,
기존 GStreamer 설치를 활용하는 로컬 bridge를 추가했다. 원격 영상 전송은 계속 UDP다.
TCP는 랩탑 내부의 임시 포트만 사용하며 외부용 방화벽 포트를 추가할 필요가 없다.
GStreamer subprocess는 종료 시 정리하고, 통신 실패 시 새 세션으로 재연결한다.
JPEG·BGR 대기 슬롯은 각각 하나이며 추론이 느리면 이전 대기 프레임을 덮어쓴다.
OS/TCP 버퍼에 남는 지연까지 제거했다고 간주하지 말고 장비에서 종단 지연을 측정한다.

GStreamer 지원 OpenCV가 이미 있다면 `backend = "opencv-gst"`로 appsink를 선택할 수 있다.
`cv2.videoio_registry.hasBackend(cv2.CAP_GSTREAMER)`가 True여야 한다. GStreamer Runtime만
설치하거나 PATH만 수정해도 일반 wheel의 OpenCV backend가 활성화되지는 않는다.
커스텀 빌드는 OpenCV의 `WITH_GSTREAMER=ON`과 Python 바인딩 빌드가 필요하며 이번 환경에서는 미검증이다.

## 3. 실행 순서

1. Pi 송신은 기존 매뉴얼대로 유지한다.
2. Windows에서 기존 `gst-launch ... autovideosink` 수신기 두 개를 Ctrl+C로 종료한다.
   동일 UDP 포트를 여러 수신기가 공유하지 않게 한다.
3. 우선 추론 없이 두 화면을 확인한다.

```powershell
.\.venv\Scripts\python.exe -m laptop --receive-only
```

`q` 또는 Esc로 종료한 뒤 YOLO를 실행한다.

```powershell
.\.venv\Scripts\python.exe -m laptop
```

최초 모델 로딩 시 가중치를 다운로드할 수 있다. 이번 개발 환경에는 `yolo11n.pt`를
다운로드했다(가중치는 Git에 포함하지 않음). 오프라인에서는 미리 준비한 파일을
`configs/laptop.toml`의 `weights`에 지정한다. 경로는 실행 디렉터리 기준이다.
시작 시 모델을 한 번 로딩하고 한 worker에서 두 카메라를 번갈아 처리한다.

카메라 없이 설치 확인:

```powershell
.\.venv\Scripts\python.exe -m laptop --synthetic --headless --seconds 15
```

`--synthetic`은 두 개의 로컬 640×480 테스트 패턴을 사용한다. 객체가 없어 검출 상자가
없어도 정상이다. 이것만으로 Pi RTP 경로 또는 실제 객체 인식 정확도를 검증한 것은 아니다.

## 4. 설정과 로그

`configs/laptop.toml`에서 수정한다.

| 항목 | 의미 |
|---|---|
| ports | 카메라 순서대로 5000, 5002 |
| weights | 기본 YOLO11n 또는 직접 준비한 detection 가중치 경로 |
| device | 기본 `"cpu"`; CUDA PyTorch 설치 후 GPU는 `"0"` |
| classes | `[]`는 전체 클래스, 기본 COCO 모델의 사람만은 `[0]` |
| confidence / imgsz | 기본 0.25 / 640 |
| max_age_ms | 수신 이후 200 ms 초과 입력·추론 결과 폐기 |
| stale_ms | 1000 ms 이상 새 영상이 없으면 화면을 검게 하고 STALE/OFFLINE 표시 |

수신 시각은 촬영 시각이 아니다. bridge에서는 완전한 JPEG가 Python에 도착한 시각,
appsink에서는 디코딩된 배열을 받은 시각이다. 서로 다른 backend의 수신 후 지연을
직접 동일한 측정 기준으로 비교하지 않는다. 상자는 원본 좌표이며 정확히 추론한
프레임에만 그린다. 사용 가능한 최신 검출이 없으면 상자 없는 최신 원본을 표시한다.

`logs/laptop.jsonl`에 실행 설정, 패키지 버전, 모델 SHA-256과 주기별 상태를 기록한다.
수신 FPS, 추론 FPS, 추론 시간 p95(최근 300회), 슬롯 덮어쓰기 수, 오래된 프레임
폐기 수, 읽기/디코딩 오류 수를 구분한다. FPS는 최근 2초 내 이벤트 기준이다.
`read_errors`는 디코더 전용 카운터가 아니라 수신 오류를 포함한다.
의도적 슬롯 덮어쓰기는 RTP 패킷 손실이 아니다. RTP 손실률 측정은 아직 구현하지 않았다.
처음 추론은 워밍업 때문에 200 ms를 넘겨 폐기될 수 있다.

## 5. 검증과 한계

```powershell
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
$env:CATAPILLAR_INTEGRATION = '1'
.\.venv\Scripts\python.exe -m unittest discover -s tests -p test_transport.py -v
Remove-Item Env:CATAPILLAR_INTEGRATION
```

단위 테스트는 최신 슬롯, 공정한 처리 순서, 오래된 입력·결과 폐기, 세션 변경,
프레임/검출 일치, FPS 만료, multipart 분할·합쳐진 입력과 크기 제한을 검사한다.
통합 테스트는 별도 임시 UDP 포트에서 GStreamer 720p30 RTP/JPEG 두 스트림을 만들어
실제 수신·디코딩하고 한 송신기 중단·재시작 및 다른 카메라의 지속 수신을 검사한다.

실제 Pi 두 카메라 10분 수신, 객체 클래스·상자 좌표의 시각 확인, 카메라 분리,
화면 지연, GPU 추론 및 전체 FPS 기준은 장비 시험 후 검증 양식에 기록해야 한다.
M1·M2 소프트웨어의 초기 구현이며 계획의 장비 완료 기준을 통과한 것으로 표시하지 않는다.
M3 웹 UI, M4 dry-run 제어, M5 모터 구동은 후속 작업이다.

참조: [Ultralytics 배열 추론](https://docs.ultralytics.com/modes/predict/),
[OpenCV backend](https://docs.opencv.org/4.x/d0/da7/videoio_overview.html),
[GStreamer multipartmux](https://gstreamer.freedesktop.org/documentation/multipart/multipartmux.html).
