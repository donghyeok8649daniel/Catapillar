# Raspberry Pi 배포

## 데이터 흐름

1. Raspberry Pi가 좌우 카메라 영상을 취득해 노트북으로 보낸다.
2. 노트북이 YOLO 객체 검출과 SLAM 위치·자세 추정을 수행한다.
3. 노트북이 연산 결과를 Raspberry Pi로 보낸다.
4. Raspberry Pi가 연결된 통신 모듈을 통해 결과를 원격 수신 측으로 전달한다.

## 이 디렉터리의 역할

- Pi의 패키지 설치와 장비별 설정 예시를 관리한다.
- 카메라 취득·송출과 노트북 결과 수신·원격 전달 서비스를 관리한다.
- Pi는 부팅 시 로컬에 설치된 버전을 실행한다.
- 첫 검증 범위는 IMU·모터·엔코더 없이 동작하는 카메라 파이프라인이다.

## 배포 검증 순서

- [ ] 전원 재인가 후에도 패키지와 설정이 유지된다.
- [ ] Pi 로그인 없이 좌우 영상이 노트북에 도착한다.
- [ ] 노트북에서 보낸 시험 결과가 Pi 통신 모듈을 거쳐 원격 수신 측에 도착한다.
- [ ] 같은 경로로 실제 YOLO·SLAM 결과가 도착한다.

## 현재 장비 운용

Pi가 부팅되면 `catapillar-camera@richard1of2` 서비스가 카메라 A/B를 연다. 서비스는 홈 디렉터리의 로컬 체크아웃에서 시작한다. 부팅 시 GitHub 접속은 필요하지 않다. 물리 포트와 굵은 케이블 배치는 `cameras.env`에 있다.

Pi와 노트북은 각각 인터넷에 연결하고 같은 팀 Tailscale 네트워크에 로그인한다. 로봇의 Tailscale IPv4는 `100.101.6.119`다. 팀 접근 정책에서 노트북의 Pi SSH 접속을 허용하고 Pi의 OpenSSH 서버에서 로컬 TCP 전달을 사용할 수 있어야 한다. 처음에는 아래 SSH 명령으로 Pi 호스트 키의 지문을 기존 신뢰한 키와 대조하고 키 인증을 확인한다.

Windows PowerShell에서 현재 랩탑의 모니터를 시작한다. 이미 실행 중이면 브라우저에서 [상태 화면](http://127.0.0.1:8765)을 연다.

```powershell
cd F:\KAIST\MR\Catapillar-deploy
.\laptop\start-status.ps1 -Python F:\KAIST\MR\Catapillar\.venv\Scripts\python.exe
```

노트북이 Pi의 Tailscale 주소로 SSH 연결을 열어 최신 JPEG 한 쌍씩 요청한다. 카메라 원본은 720p MJPEG이며 재인코딩 품질, 목표 송신률 및 시차는 Pi의 `/etc/catapillar/camera-service.env`에 있다. 상태 화면은 Pi 취득률, 송신용 쌍 생성률, 실제 노트북 디코딩률, 완전 도착 쌍, Pi의 Tailscale 인터페이스 총 송신률, 온도와 서비스 상태를 표시한다. 짝이 없으면 카메라별 저속 진단 영상으로 전환한다. 브라우저는 새 완전 쌍이 도착하면 A/B 영상을 함께 그린다. 채널별 노트북 디코딩 FPS와 현재 탭의 화면 표시 FPS를 최근 2초 기준으로 비교할 수 있다. 상태 지표는 별도 주기로 갱신된다. 프리뷰의 20 ms 허용 범위와 원시 시차 10 ms 이내 부분집합을 별도 표시한다. IMU와 엔코더 데이터는 현재 연결되지 않았다.

대시보드의 **영상 방향**은 기본적으로 첫 장면을 정방향으로 간주한다. 노트북이 연속 영상의 특징점 회전을 추적해 차체가 위아래로 뒤집히면 두 화면을 180° 돌린다. A/B 채널과 녹화·SLAM 좌표계는 유지된다. 어두운 장면, 빠른 전복, 수신 공백 또는 뒤집힌 상태에서 시작해 자동 추정이 맞지 않으면 **정방향 고정** 또는 **180° 고정**을 선택한다.

### 배경 추적과 크롭 좌표 기록
자동 방향 추정은 8×4 크롭의 특징점을 병렬로 추출한다. 별도 YOLO 작업자가 사람·차량·책 등의 검출 신뢰도를 제공하고, 화면 전체의 움직임에 일치하는 정도와 추적 오차로 실행 중 가중치를 갱신한다. 관측 근거가 부족하면 회전 누적을 보류한다. 검출 모델은 시작 스크립트의 `-RollWeights`로 지정할 수 있다. 절대 위치 추정이나 물체 재식별은 수행하지 않는다.

실장 상태의 스테레오 보정 JSON이 있으면 시작 명령에 `-StereoCalibration <파일> -CalibrationLeft A -CropLog <새 JSONL 파일>`을 추가한다. 보정의 첫 카메라가 B라면 B를 지정한다. 최대 2 Hz로 기록하며 첫 줄에 각 원본 카메라 기준의 타일 중심 방위각·고도각을 저장한다. 각 관측은 프레임 키, 노트북 시각, 채널별 타일 특징점 수를 포함한다. 보정 영상 양쪽에서 같은 시각에 대응한 점이 3개 이상인 타일은 거리 중앙값에 해당하는 점의 구면좌표를 첫 카메라 광학 중심 기준으로 기록한다. 방향은 오른쪽·위쪽이 양수이고 거리는 m다. 한쪽에만 나타난 영역과 시간차를 두고 다른 카메라에 나타난 영역의 거리는 계산하지 않는다.

### 원격 정비

```powershell
ssh richard1of2@100.101.6.119
sftp richard1of2@100.101.6.119
```

Pi 셸에서 상태와 로그를 확인한다. 서비스 설정은 SSH로 `sudoedit /etc/catapillar/camera-service.env`를 실행해 수정하고 재시작한다. 추후 측정한 보정 파일은 SFTP로 사용자 홈에 전송할 수 있다. 현재 카메라 서비스는 보정 전 영상을 제공한다.

```bash
cd ~/Catapillar
git status -sb
systemctl status catapillar-camera@$USER
journalctl -u catapillar-camera@$USER -b -n 40
sudo systemctl restart catapillar-camera@$USER
```

원본 녹화기처럼 USB 장치를 직접 여는 도구를 사용할 때는 카메라 서비스를 잠시 중지하고 작업 후 다시 시작한다. 노트북으로 YOLO·SLAM 결과를 읽거나 장비를 제어하는 기능은 이 모니터의 범위 밖이다.

### 새 Pi에 설치

사용자 홈에 저장소를 `Catapillar`라는 이름으로 복제한다. 인터넷 연결, Tailscale의 팀 네트워크 등록과 SSH 키 인증을 먼저 준비한다. 기존 설정 파일을 유지하면서 서비스와 의존성을 설치한다.

```bash
cd ~/Catapillar
sudo apt install python3-opencv python3-gi gir1.2-gstreamer-1.0 gir1.2-gst-plugins-base-1.0 gstreamer1.0-plugins-good openssh-server
sudo install -d /etc/catapillar
test -e /etc/catapillar/camera-service.env || sudo install -m 644 raspberry_pi/deploy/camera-service.env.example /etc/catapillar/camera-service.env
sudo install -m 644 raspberry_pi/deploy/catapillar-camera@.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now ssh tailscaled catapillar-camera@$USER
```

Pi 카메라 서비스는 루프백 포트 18766에서 기다린다. 노트북은 같은 Tailscale SSH 대상에서 상태를 읽고 이 포트로 영상을 요청한다. 노트북 주소 등록은 필요 없다. Pi 또는 노트북의 인터넷 연결이 복구되면 실행 중인 대시보드가 다시 연결한다. 기존 환경 파일의 `LAPTOP_IP`, `MEDIA_TRANSPORT` 항목은 새 서비스가 사용하지 않는다.
