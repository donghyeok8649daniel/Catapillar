# Caterpillar Stereo Visual–Inertial SLAM

사람 눈처럼 같은 방향을 보는 좌·우 카메라 두 대와 MPU6050을 사용한다. Pi가 영상을 취득하고, 계산용 PC에서 ORB-SLAM3의 `IMU_STEREO` 모드로 위치·자세·희소 지도를 추정한다. 로컬 웹 UI가 영상, 깊이 미리보기, 최적화된 키프레임 궤적, 지도점, 동기화와 초기화 상태를 표시한다.

새 모듈은 기존 `tank_stack` 브랜치 작업에 이어 추가했다. 기본 UI 데모는 합성 데이터로 실행한다. 실제 카메라·IMU 보정과 Linux 네이티브 백엔드 빌드는 현장 준비 단계다. Python 처리·보정 검사는 Windows에서 수행했으며, 실제 장비 SLAM 정확도와 Pi의 처리율은 실측이 필요하다.

## 화면 먼저 실행

저장소 루트에서 Python 3.10 이상을 사용한다.

```bash
python3 -m venv .venv-stereo
. .venv-stereo/bin/activate
python3 -m pip install -r raspberry_pi/stereo_slam/requirements.txt
python3 -m raspberry_pi.stereo_slam serve --demo
```

브라우저에서 `http://127.0.0.1:8890/`을 연다. Windows에서는 `python`과 `.venv-stereo\Scripts\Activate.ps1`을 사용한다.

화면에서 지도 드래그·휠 확대, 추적 중지·새 지도, 녹화 시작·중지, 궤적 CSV·지도 PLY 내보내기를 사용할 수 있다. 데모 화면과 저장한 데모 데이터에는 합성 출처가 표시된다.

## 하드웨어 배치

두 카메라를 단단한 브래킷에 고정하고 광축을 같은 방향으로 둔다. 렌즈 사이의 겹치는 시야를 확보한다. 왼쪽 카메라는 `cam0`, 오른쪽은 `cam1`이다. 각 장치의 `/dev/v4l/by-id/...` 경로를 설정에 기록한다. 체커보드의 실제 한 칸 길이를 m 단위로 측정하면 스테레오 보정에서 기준 거리와 카메라 간 변환을 계산한다.

Pi 3 B+에는 USB 카메라 두 대 구성을 적용한다. 카메라 해상도·노출·초점·장착 위치를 바꾼 뒤에는 다시 보정한다. 모션 블러, 롤링 셔터, USB 버퍼 지연과 두 카메라의 노출 시각 차이를 실제로 측정한다. 현재 OpenCV 취득기는 `read()` 전후의 호스트 시각 중간값을 기록하며, 패킷마다 `host_read_midpoint` 출처를 남긴다. 이 경로의 실제 SLAM 실행은 실험 설정을 명시해야 한다.

| MPU6050 신호 | Pi 3 B+ 물리 핀 | 기능 |
|---|---|---|
| VCC | 17 | 3.3 V |
| GND | 20 | GND |
| SDA | 16 | GPIO23 |
| SCL | 18 | GPIO24 |

Pi의 실제 부팅 설정 파일에 기존 설정과 충돌하지 않게 software I2C bus 3을 구성한다.

```ini
dtoverlay=i2c-gpio,bus=3,i2c_gpio_sda=23,i2c_gpio_scl=24
```

```bash
sudo apt update
sudo apt install python3-venv python3-pip i2c-tools
i2cdetect -l
i2cdetect -y 3
python3 -m pip install -r raspberry_pi/stereo_slam/requirements-pi.txt
```

주소 0x68, 0x69 순으로 WHO_AM_I를 검사한다. ±2 g, ±250 deg/s, 44 Hz 하드웨어 DLPF와 기본 100 Hz 호스트 취득을 사용한다. `imu_rate_hz`는 20–100 범위에서 1000을 나누는 정수로 설정한다. 단위는 가속도 m/s², 각속도 rad/s이며 중력을 포함한 특정력을 전달한다. ORB-SLAM3가 바이어스와 중력 방향을 추정한다. 정지 가속도 평균을 통째로 빼는 처리는 관성 입력을 바꾸므로 적용하지 않는다.

## 영상과 IMU 녹화

Pi에서 설정 파일을 복사하고 두 장치 경로를 편집한다.

```bash
cp raspberry_pi/stereo_slam/config.example.json stereo.local.json
# left_camera, right_camera, width, height, fps, imu_bus 편집
python3 -m raspberry_pi.stereo_slam capture --config stereo.local.json \
  --record raspberry_pi/stereo_slam/runs --duration 30
```

새 녹화 폴더를 만들고 경로를 출력한다. `mav0/cam0/data.csv`, `mav0/cam1/data.csv`, JPEG 원본, `mav0/imu0/data.csv`, `source.json`을 저장한다. IMU CSV는 EuRoC 순서인 timestamp_ns, gx, gy, gz, ax, ay, az를 따른다. `source.json`은 취득 시각 출처와 센서 세션을 보존한다.

체커보드 촬영에서는 양쪽 영상에 보드 전체가 보이도록 다양한 거리·기울기·화면 위치에서 20쌍 이상을 수집한다. 코드의 `--columns`, `--rows`는 내부 교차점 개수다.

```bash
python3 -m raspberry_pi.stereo_slam calibrate-stereo RECORDING_DIRECTORY \
  --columns 9 --rows 6 --square-m 0.025 --out stereo-camera.local.json
```

명령이 두 내부 행렬·왜곡 계수와 `X_right = R_right_left X_left + t_right_left_m`을 구한다. 실제 인쇄한 보드의 한 칸 길이로 `--square-m`를 지정한다. 출력 RMS, 기준 거리, 정렬 영상의 수평 대응과 실제 거리 측정을 확인한 후 `verified.stereo`를 설정한다. 잘못된 좌우 순서나 수직 스테레오는 검사에서 거부한다. OpenCV pinhole/radtan 모델을 사용한다.

IMU를 움직이지 않고 별도 녹화를 수집해 영점과 샘플 주기를 검사한다.

```bash
python3 -m raspberry_pi.stereo_slam imu-static STATIONARY_RECORDING \
  --out imu-static.local.json
```

정지 자이로 평균, 중력을 포함한 가속도 평균과 표준편차, 실제 중간 샘플 주파수를 출력한다. 확인한 자이로 영점은 최종 보정 파일의 `imu_gyro_bias_rad_s`에 넣을 수 있다. 가속도 축별 오프셋·스케일에는 별도의 다자세 보정 결과를 사용한다.

## 카메라–IMU 공간·시간 보정

IMU와 카메라를 한 강체에 고정한 상태에서 카메라–IMU 캘리브레이션을 수행한다. Kalibr는 카메라와 IMU 사이의 회전·이동 및 시간차를 추정한다. 가속도계·자이로 잡음 밀도와 바이어스 랜덤워크는 같은 센서 범위·필터·샘플 설정으로 측정한다. 기존 녹화의 이미지와 IMU CSV를 Kalibr의 bag 생성 절차에 맞춰 변환하고, 보정 보고서와 잔차를 검사한다. Kalibr 준비 절차는 공식 문서를 따른다. [Kalibr camera–IMU calibration](https://github.com/ethz-asl/kalibr/wiki/camera-imu-calibration), [bag 생성 형식](https://github.com/ethz-asl/kalibr/wiki/bag-format)

Kalibr의 pinhole/radtan 스테레오 결과와 IMU noise 설정을 가져올 수 있다.

```bash
python3 -m raspberry_pi.stereo_slam import-kalibr \
  camchain-imucam.yaml imu.yaml --out rig.local.json
```

변환기는 `T_cam_imu`의 역행렬을 `T_imu_left`로 저장한다. Kalibr의 `t_imu = t_cam + shift`를 이 코드의 `t_camera = t_imu + imu_to_camera_offset_sec`로 변환하므로 시간차 부호도 반전한다. 카메라 간 변환 일관성, 잡음 수치, 좌우 시간차와 기준 거리도 검사한다. [Kalibr YAML 규약](https://github.com/ethz-asl/kalibr/wiki/yaml-formats)

`T_imu_left`는 원래 좌카메라 좌표를 IMU 좌표로 옮기는 4×4 행렬이며 이동 단위는 m다. 전처리에서 스테레오 영상을 정렬한 만큼 `T_imu_rectified = T_imu_left × diag(R1ᵀ, 1)`로 회전도 함께 갱신한다. IMU 샘플의 시간차를 적용한 뒤 카메라 구간 양 끝에서 선형 보간한다.

최종 보정 파일에는 다음 항목이 필요하다.

| 항목 | 의미 |
|---|---|
| image_size, K_left, D_left, K_right, D_right | 실제 촬영 해상도의 pinhole 내부 보정 |
| R_right_left, t_right_left_m | 좌카메라에서 우카메라로 가는 변환 |
| T_imu_left | 원래 좌카메라에서 IMU로 가는 변환 |
| imu_to_camera_offset_sec | IMU 시각에 더해 카메라 시각으로 변환하는 시간차 |
| imu_noise.gyro, accel | 자이로·가속도 잡음 밀도 |
| imu_noise.gyro_walk, accel_walk | 바이어스 랜덤워크 |
| imu_noise.frequency_hz | 실제 관성 샘플 주파수 |
| imu_gyro_bias_rad_s | 측정한 초기 자이로 바이어스 |
| imu_accel_matrix, imu_accel_bias_m_s2 | 가속도 보정 행렬·오프셋 |
| verified.stereo, imu_extrinsics, timing, imu_noise | 보정 보고서·실측 확인 상태 |

보정 보고서와 실측을 검토한 항목의 `verified`를 true로 설정한다. 해당 값은 작업자가 입력하는 확인 기록이며 코드가 센서 정확도를 독립 인증하는 값으로 해석하지 않는다. 준비가 끝난 파일은 다음 명령으로 검증한다.

```bash
python3 -m raspberry_pi.stereo_slam prepare-orb rig.local.json \
  --fps 15 --out orb-ready.local.yaml
```

## ORB-SLAM3 백엔드 빌드

Pi 3 B+는 기본적으로 취득·전송을 맡는다. 네이티브 SLAM 백엔드는 계산용 Linux PC에서 빌드·실행하도록 구성했다. Windows 데모·보정·모니터 UI는 Python으로 실행할 수 있다. Linux에서 계산할 때는 동일 Linux 환경 안에서 Python 서버와 네이티브 프로세스를 실행한다. WSL을 쓴다면 Pi에서 접속 가능한 WSL 주소·포트 전달 설정을 별도로 확인한다.

ORB-SLAM3는 GPLv3이며 별도 소스·의존성·vocabulary가 필요하다. 어댑터는 공식 커밋 `4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4`의 공개 API를 기준으로 작성했다. upstream README의 Pangolin, OpenCV, Eigen, Boost 의존성 준비·빌드 절차를 사용한다. [ORB-SLAM3 공식 저장소](https://github.com/UZ-SLAMLab/ORB_SLAM3)

```bash
# 프로젝트 루트에서 실행. 모듈의 third_party 하위는 Git 제외 경로다.
mkdir -p raspberry_pi/stereo_slam/third_party
git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git raspberry_pi/stereo_slam/third_party/ORB_SLAM3
git -C raspberry_pi/stereo_slam/third_party/ORB_SLAM3 checkout 4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4
# upstream README에 따라 Pangolin/OpenCV/Eigen/Boost를 준비한 뒤
(cd raspberry_pi/stereo_slam/third_party/ORB_SLAM3 && bash build.sh)

sudo apt install cmake g++ nlohmann-json3-dev
cmake -S raspberry_pi/stereo_slam/native -B raspberry_pi/stereo_slam/build \
  -DORB_SLAM3_ROOT="$PWD/raspberry_pi/stereo_slam/third_party/ORB_SLAM3" -DCMAKE_BUILD_TYPE=Release
cmake --build raspberry_pi/stereo_slam/build -j2
```

이 작업 환경에는 Linux C++·ORB-SLAM3 의존성이 없어 네이티브 컴파일·실제 추적 실행을 검증하지 못했다. 해당 빌드와 장비 시운전은 위 환경에서 수행해야 한다. 어댑터가 추적·관성 초기화 상태를 UI에 전달하며 시작 오류는 `runs/slam-.../orb-stderr.log`에 남긴다.

## 실제 영상·IMU 수신과 추적

서버용 `stereo.local.json`에 경로를 지정한다. 두 토큰은 서로 다르게 만들고 Pi에는 센서 토큰만 공유한다. 토큰과 현장 보정 파일은 Git에 저장하지 않는다.

```json
{
  "calibration": "/absolute/path/rig.local.json",
  "bridge_executable": "/absolute/path/catapillar_stereo_imu",
  "orb_vocabulary": "/absolute/path/ORB_SLAM3/Vocabulary/ORBvoc.txt",
  "allow_experimental_host_timestamps": true
}
```

`allow_experimental_host_timestamps`는 현재 USB 취득 경로를 시험할 때 명시한다. UI에서 USB 시각 입력을 표시하며, 실제 노출·시간차 검증 결과에 따라 입력기를 개선한다. 하드웨어 동기화 카메라의 노출 시각을 사용할 때는 같은 source clock으로 IMU 시각을 맞춘 전용 입력기에서 `timestamp_kind=sensor`를 전달한다.

```bash
# 서버 터미널에서 생성. 각 값을 안전한 로컬 환경변수로 유지한다.
export STEREO_UI_TOKEN="$(python3 -c 'import secrets; print(secrets.token_urlsafe(32))')"
export STEREO_SENSOR_TOKEN="$(python3 -c 'import secrets; print(secrets.token_urlsafe(32))')"
python3 -m raspberry_pi.stereo_slam serve --config stereo.local.json \
  --host 0.0.0.0 --port 8890
```

브라우저에서 `http://SERVER_IP:8890/`을 열고 UI 토큰으로 연결한다. HTTP는 신뢰하는 로컬 네트워크나 암호화된 터널에서 사용한다. 서버를 외부에서 접근하게 할 경우 HTTPS 프록시 또는 SSH 터널로 보호한다.

Pi 터미널에 동일 센서 토큰을 설정하고 전송한다.

```bash
export STEREO_SENSOR_TOKEN='COPY_THE_SAME_SENSOR_TOKEN_HERE'
python3 -m raspberry_pi.stereo_slam capture --config stereo.local.json \
  --to http://SERVER_IP:8890
```

Pi와 서버의 `stereo.local.json`은 각 기기의 용도에 맞게 따로 둔다. Pi 설정에는 카메라 장치·해상도·프레임율·I2C 설정을 넣고, 서버에는 보정·백엔드 경로를 넣는다. 수신 화면에서 같은 프레임 번호의 좌우 영상, 시간차, IMU 샘플 주기를 확인한 뒤 추적 시작을 누른다. 보정 확인 항목이 준비되면 버튼이 활성화된다. 카메라를 부드럽게 움직여 시각·관성 초기화가 완료되는지 확인한다. 단조로운 평면 운동은 관성 바이어스·중력 초기화를 어렵게 할 수 있다.

녹화 데이터도 같은 경로로 재생할 수 있다.

```bash
python3 -m raspberry_pi.stereo_slam replay RECORDING_DIRECTORY \
  --to http://SERVER_IP:8890
```

재생은 기본적으로 취득 시간 간격을 따른다. `--fast`는 UI 부하 검사용으로 빠르게 보낸다. 소스가 바뀌면 2초의 비활성 간격을 두고 연결하며, 새 센서 세션에서는 추적을 다시 시작한다. 다른 세션의 궤적과 시각을 이어 붙이지 않는다.

## 데이터 처리와 화면 해석

- 센서 시계는 Pi의 `perf_counter` 단조 시계다. 서버는 별도의 수신 시계를 사용하며, UI의 수신 후 경과는 서버 수신 기준이다. 두 컴퓨터 시계를 직접 빼서 촬영 지연을 계산하지 않는다.
- 좌우 시각 차이가 기본 10 ms를 넘으면 해당 쌍을 거부한다. IMU 구간이 이어지지 않거나 버퍼가 넘치면 추적 오류로 표시하고 재초기화한다. 처리할 영상은 최신 한 쌍으로 제한하며 생략한 프레임 사이의 IMU는 보존한다.
- IMU 시간축 경계는 보간한다. 네이티브 엔진에는 같은 IMU 시각을 중복 주입하지 않는다. 센서 단위, 축·장착 변환, 정렬 카메라 변환, 시간 오프셋을 각각 유지한다.
- 추적 상태가 유효하고 IMU 초기화가 완료되면 추적 중으로 표시한다. 시각 추적이 먼저 확보된 단계는 IMU 초기화 중으로 표시한다. 데이터가 끊기면 STALE 표시로 마지막 화면을 구분한다.
- 지도점과 궤적은 현재 활성 지도에서 읽은 희소 지도점과 최적화된 카메라 키프레임이다. 루프·번들 조정으로 지도 좌표가 바뀌면 현재 최적화 결과로 갱신한다. 지도 갱신 수치는 루프 횟수와 전역 BA를 합친 엔진의 변경 신호다.
- 깊이 미리보기는 정렬된 같은 좌우 쌍의 SGBM 결과로 계산한다. 화면에는 그 결과의 프레임 번호를 별도로 표시한다. 기본 0.2–10 m 범위의 유효 추정치를 표시하며 미측정 영역은 검정으로 나타낸다. 지도점과 깊이 미리보기는 각각 희소 SLAM 지도와 영상 기반 깊이 자료다.
- UI의 위치와 키프레임은 좌카메라의 world 좌표, 단위 m다. IMU 초기화 중·재로컬라이즈·지도 교체 시 좌표 기준과 보정이 달라질 수 있으므로 상태와 map_id를 함께 사용한다.
- 추적 중지 시 백엔드가 `Shutdown()`을 거쳐 최적화된 EuRoC 궤적 파일을 해당 실행 폴더에 저장한다. 실행 중 CSV·PLY 내보내기는 현재 UI에 제공된 활성 지도 스냅샷을 저장한다.

기존 YOLO는 객체 분류를 맡고 이 모듈은 기하·위치 추정을 맡는다. 같은 카메라 장치를 여러 캡처 프로그램이 동시에 열면 충돌할 수 있으므로 기존 RTP 송신기와 새 취득기의 장치 소유를 조정한다. 기존 모터 콘솔과 SLAM 사이의 조종·경유점 인터페이스 연결은 별도 통합 단계다.

## 검증

```bash
python3 -m unittest discover -s raspberry_pi/stereo_slam/tests -v
```

패킷·샘플 시각·프레임 생략 시 IMU 보존, 단위, 보정 변환, Kalibr 시간차 부호, 알려진 시차의 스테레오 깊이, 녹화·재생과 입력 오류를 검사한다. 실제 보드·카메라 지연과 네이티브 SLAM 빌드·정확도는 장비에서 별도로 확인한다.

## 구현 파일

| 파일 | 역할 |
|---|---|
| acquisition.py | Pi USB 두 대와 MPU6050 취득 |
| model.py, sync.py | 패킷, SI 단위, 시각·IMU 구간 검사 |
| calibration.py, kalibr.py | 스테레오 보정, 정렬, 공간·시간 보정 적용 |
| backend.py, native/bridge.cpp | ORB-SLAM3 프로세스와 공개 API 어댑터 |
| runtime.py, server.py | 최신 쌍 처리, 상태·인증 API, 녹화·내보내기 |
| dataset.py, transport.py | EuRoC 녹화·재생과 센서 전송 |
| static/ | 오프라인 자산으로 구성된 브라우저 UI |
| demo.py, tests/ | 합성 UI 입력과 회귀 검사 |

네이티브 어댑터의 라이선스는 `native/NOTICE.md`를 따른다.
