# 두 카메라·IMU·원격/자율 주행 앱

소스와 설치·조작 방법은 [tank_stack 안내](../raspberry_pi/tank_stack/README.md), 검증 범위는 [VALIDATION](../raspberry_pi/tank_stack/VALIDATION.md)에 있다.

```bash
python3 -m pip install -r raspberry_pi/tank_stack/requirements.txt
python3 -m raspberry_pi.tank_stack --demo
```

기본 데모에는 실제 센서·YOLO 추론·모터 출력이 없다. `http://127.0.0.1:8870`에서 실행 터미널의 토큰을 입력하면 두 합성 영상, IMU 화면 회전, 원격 조종과 로컬 경유점 주행을 확인할 수 있다.

실물에는 별도 설정·기구/센서 보정과 호환 FEED/CTRL 속도 PID 펌웨어가 필요하다. 현재 V5/CMDC4 출력 잠금 이미지나 BENCH 이미지를 호환 펌웨어로 취급하지 않는다. 이번 앱 추가는 기존 STM 펌웨어 수정·자동 flash·실제 주행 시험을 수행하지 않는다. 펌웨어 업로드는 이후 별도 단계로 진행한다.
