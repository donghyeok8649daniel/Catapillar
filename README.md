# Catapillar

Raspberry Pi 카메라 영상 전송 및 랩탑 기반 인식·제어 프로젝트.

## 카메라 대시보드

Pi와 노트북이 각각 인터넷에 연결되면 Tailscale SSH로 스테레오 영상과 상태를 볼 수 있다. [장비 연결과 Windows 실행 방법](raspberry_pi/deploy/README.md#현재-장비-운용)

## 문서

1. [Ethernet 카메라 송출 매뉴얼](docs/ethernet-camera-manual.ko.md): 장비 준비, 두 카메라 송수신 명령, 점검 및 장애 복구.
2. [Wi-Fi·웹 UI·YOLO·제어 파이프라인 계획](docs/pipeline-plan.ko.md): 구성, 인터페이스, 제어 안전장치, 단계별 완료 기준.
3. [실험 검증 기록 양식](docs/validation-record.ko.md): 환경·성능·장애 주입 결과 기록.
4. [Windows YOLO 실행](docs/yolo-laptop.ko.md): 가상환경 설치, 두 카메라 수신·YOLO, 설정 및 테스트.

## 현재 상태

2026-09-27 실험 기록상 Raspberry Pi 4와 Innomaker U20CAM-720P USB 카메라 2대에서 MJPEG 1280×720 @ 30 fps를 Ethernet으로 Windows 랩탑에 약 10분 이상 동시 송출했다. 이는 해당 실험의 성공 기록이며 새로운 환경에서의 재검증 결과는 아니다.

`laptop/`에 두 카메라 최신 프레임 수신, 단일 YOLO worker, 검출 화면과 상태 로그를 구현했다.
기본 Windows 수신은 GStreamer CLI와 pip OpenCV를 연결하며 GStreamer 지원 OpenCV의 appsink도 선택 가능하다.
설치 후 저장소 루트에서 `python -m laptop`으로 실행한다. 자세한 절차는 위 YOLO 매뉴얼을 따른다.
실제 Pi 장비에서 M1·M2 완료 기준은 추가 검증이 필요하다. 카메라 상태 대시보드는 위 실행 방법을 따른다. 제어 채널 통합은 별도 단계다.

원본: [2026-09-27 Notion 기록](https://app.notion.com/p/2026-09-27-3e7fd9e37723815e826ad63f682db273), [하위 명령어 매뉴얼](https://app.notion.com/p/3e7fd9e37723815ca508ffbc5fc529cf). 문서 정리일: 2026-10-30.
