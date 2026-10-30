# 검증 범위 — 2026-10-31

이번 기능은 새 `raspberry_pi/tank_stack/`와 새 안내 문서에만 추가했다. 기존 STM·Pi 변경, 미커밋 자료, 이전 V5–V8 코드와 패키지는 수정하지 않았다. 실제 센서/모터를 자동으로 실행하거나 펌웨어를 flash하지 않았다.

| 검사 | 결과 | 범위 |
|---|---|---|
| 신규 unittest 33개 | PASS | quaternion 자세·뒤집힘, UKF→EKF 예산 전환, 수치/시간 이상, 보수적 PI/PID 정책, 경사 제한, DDS 역변환, 목표 완료, 통신/단일 조종권/정지, HTTP 인증, 카메라/추론 프로세스 분리 |
| localhost 합성 앱 smoke | PASS, 약 4.64초 | 실제 HTTP 서버·제어 thread·합성 영상 자식 프로세스, JPEG 2개, 조종권/원격 목표/STOP, 뒤집힘 180°, 자기 thread/process 정리 |
| JavaScript 구문 | PASS | `node --check` |
| 신규 Python 13개 AST | PASS | 하드웨어 import/실행 없이 문법 확인 |
| 예제 설정 | PASS | 엄격한 loader로 기본값과 일치, 실물 보정 flag 모두 false |

수치 검사에서는 입력·시간·serial·detector result를 합성했다. 실제 YOLO 모델 추론, 카메라·MPU6050 수신, Pi3B+ 성능, 두 STM·엔코더·전력단·실제 등판/제동/주행은 **미검증**이다. 자율주행은 로컬 경유점 추종과 장애물 정지 정책이며 SLAM/우회 경로 계획/전 지형 운전이 아니다.

## 발견·수정한 문제

- 첫 검사에서 Windows sandbox의 temp 쓰기와 loopback 연결이 막혀 4개 환경 오류가 발생했다. 파일 fixture는 메모리 입력으로 바꾸고 localhost 검사만 필요한 실행 권한으로 수행했다. 이후 한 수치 검사의 호스트 실시간 예산에 대한 고정 UKF 가정도 수정했다. 수치 검사는 주입 clock을 사용하고 실제 budget 전환은 별도 사례로 검사한다.
- 전체 데모 실행에서 초기 JPEG/font 작업이 제어 thread를 지연시키는 것을 발견해 합성 영상도 별도 프로세스로 이동했다.
- 늦은 타이머 슬롯을 몰아서 처리하던 경로와 Windows 저해상도 host timestamp의 중복 dt 문제를 수정했다. 누락 슬롯을 건너뛰고, 모든 수집·조종권·제어 timestamp를 공통 고해상도 단조 clock으로 통일했다. 실제 100ms 제어 공백/시각 역전 차단 조건은 유지했다. [Python clock 문서](https://docs.python.org/3/library/time.html#time.perf_counter)를 참고했다.
- 이 수정 중 한 번의 구문 오류와 실패 smoke 기록도 보존했다. 최종 smoke는 종료 코드 0이고, 그 후 신규 33개 검사도 다시 통과했다. 시도 횟수를 서로 다른 검사 수로 합산하지 않는다.

로컬 상세 로그는 `output/tank_stack_2026-10-31/`에 별도 보존하며 credentials·실사용 설정과 함께 Git에 올리지 않는다. 공개 묶음은 소스·예제·설치 안내·위 검증 범위만 포함한다. 원본 firmware/pipeline에 대한 이전 검사들을 이번 기능의 검사 수로 포함하지 않는다.
