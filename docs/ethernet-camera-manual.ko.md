# Ethernet 카메라 송출 매뉴얼

## 1. 범위와 근거

이 문서는 [2026-09-27 성공 기록](https://app.notion.com/p/2026-09-27-3e7fd9e37723815e826ad63f682db273)과 [하위 Linux/GStreamer 매뉴얼](https://app.notion.com/p/3e7fd9e37723815ca508ffbc5fc529cf)을 재현 가능한 순서로 정리했다. **USB UVC 카메라용**이며 CSI 카메라용 rpicam 명령과 혼용하지 않는다.

송수신 핵심 명령과 아래 장비·주소는 원본 기록에 있다. 설치 보완, 제한된 방화벽 규칙, 진단·종료 절차는 이번에 추가한 운영 안내로, 실제 장비에서 재검증해야 한다. OS 이미지, GStreamer 정확한 버전, 지연·손실률 실측값은 원본에 없다.

| 항목 | 성공 당시 구성 |
|---|---|
| 송신 장치 | Raspberry Pi 4 |
| 카메라 | Innomaker U20CAM-720P × 2, UVC, USB 링크 480M |
| 영상 | MJPEG 1280×720, 30 fps 요청 |
| 수신 장치 | Windows 랩탑, GStreamer MSVC 64-bit |
| 연결 | Pi와 랩탑 Ethernet 직접 연결 |
| 랩탑 / Pi | 169.254.115.250/16 / 169.254.115.10/16 |
| Camera 1 / 2 | 목적지 UDP 5000 / 5002 |
| 검증 범위 | 두 영상 약 10분 이상 안정적 동시 표시; 정량 성능 미측정 |

```mermaid
flowchart LR
  C1[USB Camera 1] --> P[Raspberry Pi 4]
  C2[USB Camera 2] --> P
  P -->|RTP JPEG / UDP 5000| L[Windows Laptop]
  P -->|RTP JPEG / UDP 5002| L
```

두 흐름은 하나의 케이블을 공유하며 목적지 포트로 구분한다. USB 480 Mbps는 링크 속도이지 영상에 모두 쓸 수 있는 처리량이 아니다. UDP 자체가 오래된 프레임을 자동으로 제거하는 것은 아니므로, 향후 수신 애플리케이션에는 큐 제한이 필요하다.

## 2. 준비 및 설치

정상 카메라 두 대를 정해진 USB 포트에 연결하고 케이블과 전원을 고정한다. 카메라에 Camera 1/2 표식을 붙인다. 원본의 LEFT/RIGHT 이름은 포트 변수명이며 실제 좌우 배치는 렌즈를 하나씩 가려 확인한다.

Pi의 Debian/Raspberry Pi OS 계열 터미널:

```bash
sudo apt update
sudo apt install -y v4l-utils usbutils ffmpeg gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-libav
gst-launch-1.0 --version
gst-inspect-1.0 v4l2src
gst-inspect-1.0 rtpjpegpay
```

Windows는 [공식 설치 안내](https://gstreamer.freedesktop.org/documentation/installing/on-windows.html)에 따라 MSVC x86_64 Runtime을 설치한다. 개발·빌드 시 같은 버전의 Development 패키지도 설치한다. 설치된 실제 `bin` 경로를 PATH에 추가한 뒤 새 PowerShell을 연다. 원본 경로 예시는 `C:\gstreamer\1.0\msvc_x86_64\bin`이며 설치 위치가 다르면 바꾼다.

```powershell
Get-Command gst-launch-1.0
gst-launch-1.0 --version
gst-inspect-1.0 udpsrc
gst-inspect-1.0 rtpjpegdepay
gst-inspect-1.0 jpegdec
gst-inspect-1.0 autovideosink
```

## 3. 카메라 식별과 로컬 확인

Pi에서 실행한다.

```bash
lsusb -t
v4l2-ctl --list-devices
ls -l /dev/v4l/by-path/
ls -l /dev/v4l/by-id/
```

원본 장비의 두 카메라는 serial이 동일하여 by-id로 구별하기 어려웠다. `/dev/video0` 등은 재연결 시 바뀌므로 물리 포트를 고정하고 by-path를 쓴다. 아래 전체 경로는 원본 장비 기준이다. 실제 출력과 다르면 반드시 바꾼다.

```bash
CAM_LEFT=/dev/v4l/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.1:1.0-video-index0
CAM_RIGHT=/dev/v4l/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.2:1.0-video-index0
v4l2-ctl -d "$CAM_LEFT" --list-formats-ext
v4l2-ctl -d "$CAM_RIGHT" --list-formats-ext
```

두 노드가 MJPEG 1280×720 30 fps를 지원하는지 확인한다. 원본의 index1은 포맷 목록이 비어 있었다. 모든 UVC 장치의 index1이 동일하다고 가정하지 않는다.

Pi 데스크톱에서 각각 별도 터미널로 아래를 실행한다. 각 터미널에서 위 변수를 먼저 정의한다.

```bash
# 터미널 1
ffplay -f v4l2 -input_format mjpeg -video_size 1280x720 -framerate 30 "$CAM_LEFT"
```

```bash
# 터미널 2
ffplay -f v4l2 -input_format mjpeg -video_size 1280x720 -framerate 30 "$CAM_RIGHT"
```

화면 없는 SSH 환경에서는 ffplay 표시가 실패할 수 있다. 그 경우 각 카메라를 다음처럼 별도 실행하여 캡처가 유지되는지 확인한다. 이 검사는 시각적 품질을 확인하지 못한다.

```bash
gst-launch-1.0 -v v4l2src device="$CAM_LEFT" ! image/jpeg,width=1280,height=720,framerate=30/1 ! fakesink sync=false
```

두 카메라를 10분 이상 관찰한 후 **로컬 검사 프로세스를 종료**하여 송신 프로세스와 장치 점유가 충돌하지 않게 한다.

## 4. Ethernet 주소 설정

Windows PowerShell에서 `ipconfig`와 `Get-NetAdapter`로 유선 어댑터 이름·IPv4·마스크를 확인한다. Wi-Fi 주소를 혼동하지 않는다. 원본의 169.254.115.250은 매번 보장되는 주소가 아니다.

원본 구성 그대로 재현하려면 Windows의 해당 Ethernet 어댑터 IPv4 속성을 수동으로 `169.254.115.250`, 마스크 `255.255.0.0`으로 설정한다. 직접 연결용 어댑터의 게이트웨이와 DNS는 비운다. 변경 전 설정을 기록하고 다른 장치와 주소가 중복되지 않는지 확인한다. Windows가 다른 link-local 주소를 이미 사용한다면 그것을 유지하고 이후 송신 목적지와 방화벽 LocalAddress를 실제 주소로 바꿔도 된다.

Pi:

```bash
ip addr show eth0
sudo ip link set eth0 up
# 같은 주소가 이미 있으면 다음 add는 생략한다.
sudo ip addr add 169.254.115.10/16 dev eth0
ip addr show eth0
ip route get 169.254.115.250
ip neigh show dev eth0
```

경로 출력이 eth0를 사용해야 한다. 인터페이스 이름이 다르면 실제 이름으로 바꾼다. `ip addr add`는 임시 설정으로 재부팅·네트워크 관리자의 재설정 후 사라질 수 있다. 영구 설정은 사용 OS와 네트워크 관리자를 확인한 후 별도 적용한다. 169.254/16은 로컬 링크용이며 향후 Wi-Fi에서 이 주소를 그대로 사용하지 않는다.

## 5. Windows 방화벽

관리자 PowerShell에서 실제 유선 어댑터 이름과 주소로 설정한다. 아래는 이번에 추가한 규칙 예시다. 동일 이름의 규칙이 있으면 중복 생성하지 않고 기존 설정을 확인한다.

```powershell
Get-NetAdapter
$ethernetAlias = 'Ethernet' # 실제 Name으로 수정
New-NetFirewallRule -Name 'Catapillar-Camera-UDP' -DisplayName 'Catapillar Camera UDP' -Direction Inbound -Action Allow -Protocol UDP -LocalPort 5000,5002 -LocalAddress 169.254.115.250 -RemoteAddress 169.254.115.10 -InterfaceAlias $ethernetAlias -Profile Any
Get-NetFirewallRule -Name 'Catapillar-Camera-UDP' | Get-NetFirewallPortFilter
```

직접 연결이 Public으로 분류되어도 동작하도록 Profile Any를 쓰되, 주소·어댑터·포트로 범위를 제한한다. 전체 방화벽을 끄지 않는다. 상세 인자는 [Microsoft New-NetFirewallRule](https://learn.microsoft.com/en-us/powershell/module/netsecurity/new-netfirewallrule)을 참고한다.

Pi → Windows ping 실패만으로 UDP 실패라고 판단하지 않는다. ICMP와 UDP 규칙은 별개다. `Test-NetConnection -Port`의 TCP 검사는 이 UDP 수신을 검증하지 않는다.

## 6. 두 카메라 송수신

먼저 Windows의 서로 다른 PowerShell 창에서 수신기를 실행한다.

```powershell
# Camera 1
gst-launch-1.0 -v udpsrc port=5000 caps="application/x-rtp,media=video,encoding-name=JPEG,payload=26,clock-rate=90000" ! rtpjpegdepay ! jpegdec ! videoconvert ! autovideosink sync=false
```

```powershell
# Camera 2
gst-launch-1.0 -v udpsrc port=5002 caps="application/x-rtp,media=video,encoding-name=JPEG,payload=26,clock-rate=90000" ! rtpjpegdepay ! jpegdec ! videoconvert ! autovideosink sync=false
```

Pi의 서로 다른 두 터미널에서 송신한다. 다음은 원본의 전체 경로를 사용한 명령이다.

```bash
# Camera 1
gst-launch-1.0 -v v4l2src device=/dev/v4l/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.1:1.0-video-index0 ! image/jpeg,width=1280,height=720,framerate=30/1 ! rtpjpegpay ! udpsink host=169.254.115.250 port=5000 sync=false
```

```bash
# Camera 2
gst-launch-1.0 -v v4l2src device=/dev/v4l/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.2:1.0-video-index0 ! image/jpeg,width=1280,height=720,framerate=30/1 ! rtpjpegpay ! udpsink host=169.254.115.250 port=5002 sync=false
```

JPEG를 다시 인코딩하지 않고 [rtpjpegpay](https://gstreamer.freedesktop.org/documentation/rtp/rtpjpegpay.html)로 RTP 패킷화한다. 수신 측은 RTP 해제 → JPEG 디코딩 → 표시를 수행한다. payload 26과 clock-rate 90000은 양쪽에서 일치해야 한다.

렌즈를 하나씩 가려 포트와 화면 대응을 확인한다. 10분 이상 두 화면을 관찰하고 USB disconnect·정지·깨진 프레임·지연 증가를 기록한다. 설정 30 fps와 실제 수신 FPS를 구분하며, [검증 양식](validation-record.ko.md)에 결과를 남긴다.

## 7. 종료와 복구

각 송신 터미널에서 Ctrl+C, 이어 수신기도 Ctrl+C로 종료한다. 실험용 설정을 되돌릴 때만 다음을 사용한다.

```bash
# 이번 실험에서 추가한 임시 주소만 제거
sudo ip addr del 169.254.115.10/16 dev eth0
```

```powershell
# 관리자 PowerShell: 이번에 만든 규칙만 제거
Remove-NetFirewallRule -Name 'Catapillar-Camera-UDP'
```

Windows IPv4는 변경 전 설정으로 복원한다. 카메라 재연결 후에는 경로를 다시 확인하고 송신 프로세스를 재시작한다. by-path는 식별을 안정화하지만 이미 끊어진 장치 핸들을 복구하지 않는다.

## 8. 장애 진단

| 증상 | 확인 순서 및 조치 |
|---|---|
| No such device / 움직이면 끊김 | `sudo dmesg -w`, `udevadm monitor --kernel --udev`; 같은 포트에서 정상 모듈로 교체 비교. 원본에서는 모듈/일체형 케이블 접촉 불량 가능성이 높았음 |
| 장치 경로 없음 | `lsusb -t` → by-path 확인 → 고정 포트/허브 구성 확인 |
| Device busy / Permission denied | 로컬 검사·기존 송신기 종료; `ls -l`과 사용자 video 그룹 권한 확인 |
| not-negotiated / 포맷 오류 | `--list-formats-ext`, index0, 해상도·FPS 확인; 카메라별 지원 형식 적용 |
| gst-launch 또는 element 없음 | PATH, Runtime 설치, `gst-inspect-1.0` 확인 |
| Pi 로컬 정상, 랩탑 무영상 | 주소·eth0 경로·목적지 포트·방화벽 범위 확인; 수신기 중복 종료 |
| 포트 점유 | Windows `Get-NetUDPEndpoint -LocalPort 5000,5002`; 다른 수신기 종료 |
| ping만 실패 | ICMP 차단 여부 확인; UDP 수신 결과와 별도 판단 |
| 깨짐·끊김·지연 누적 | USB 로그, RTP 손실, CPU/네트워크 부하 구분; 낮은 FPS/해상도를 한 항목씩 비교 |

필요하면 Pi에서 `sudo tcpdump -ni eth0 'udp port 5000 or udp port 5002'`로 송출을 확인한다(tcpdump 별도 설치 필요). Windows의 Wireshark 표시 필터는 `udp.port == 5000 || udp.port == 5002`다. 패킷 도착은 디코딩 성공과 다르므로 caps와 decoder 로그까지 확인한다.

## 9. 재현 후 개선 실험

원본 수신기는 jitter buffer가 없다. Wi-Fi에서는 `udpsrc`와 `rtpjpegdepay` 사이에 `rtpjitterbuffer latency=30 drop-on-latency=true`를 넣어 비교한다. **30 ms는 제안 시작값이지 성공 기록이 아니다.** [공식 문서](https://gstreamer.freedesktop.org/documentation/rtpmanager/rtpjitterbuffer.html)에 따르면 패킷 재정렬과 지연 제한을 제공하며, 버퍼 자체가 지연을 추가한다. 0/30/60 ms 등의 조건을 비교하여 프레임 손실과 지연을 함께 평가한다.
