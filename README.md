# Catapillar

Raspberry Pi 카메라 영상 전송 및 랩탑 기반 인식·제어 프로젝트.

## 문서

1. [Ethernet 카메라 송출 매뉴얼](docs/ethernet-camera-manual.ko.md): 장비 준비, 두 카메라 송수신 명령, 점검 및 장애 복구.
2. [Wi-Fi·웹 UI·YOLO·제어 파이프라인 계획](docs/pipeline-plan.ko.md): 구성, 인터페이스, 제어 안전장치, 단계별 완료 기준.
3. [실험 검증 기록 양식](docs/validation-record.ko.md): 환경·성능·장애 주입 결과 기록.

## 현재 상태

2026-09-27 실험 기록상 Raspberry Pi 4와 Innomaker U20CAM-720P USB 카메라 2대에서 MJPEG 1280×720 @ 30 fps를 Ethernet으로 Windows 랩탑에 약 10분 이상 동시 송출했다. 이는 해당 실험의 성공 기록이며 새로운 환경에서의 재검증 결과는 아니다.

OpenCV 수신, YOLO, 웹 UI, 제어 채널과 Wi-Fi 통합은 **구현 예정**이다. 이 저장소의 초기 산출물은 문서이며 실행 애플리케이션은 포함하지 않는다.

원본: [2026-09-27 Notion 기록](https://app.notion.com/p/2026-09-27-3e7fd9e37723815e826ad63f682db273), [하위 명령어 매뉴얼](https://app.notion.com/p/3e7fd9e37723815ca508ffbc5fc529cf). 문서 정리일: 2026-10-30.
