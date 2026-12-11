# 현장 신입 교육 로봇독 (13팀 대북이)

현장 신입을 직접 데리고 다니며 가르치는 **로봇 사수**. Hiwonder MechDog가 바닥 안내선을 따라
교육 구역을 돌고, 카메라로 현장 상태를 확인해 **정답은 초록 LED, 오답은 빨간 LED**(+소리)로 알려 준다.
*청년 피지컬AI 일경험 2기 최종 성과공유회 과제 — AI 비전 기반 현장 안전·품질 교육.*

> 이 저장소는 그 데모를 돌린 **실제 코드**다. 발표에서 보여 준 4개 기능 + 통합 시연이 전부 들어 있다.

## 발표·시뮬레이션 자료

| 자료 | 링크 |
|---|---|
| 발표자료 (PPT) | https://dididip.github.io/safy-field-robotdog-ppt/ |
| 스크롤 웹 | https://dididip.github.io/safy-field-robotdog-web/ |
| 실습 게임 (보호구 착용) | https://dididip.github.io/safy-ppe-game/ |
| 3D 시뮬레이터 | https://dididip.github.io/safy-robotdog-sim/ |
| 보고서 | https://dididip.github.io/safy-field-robotdog-web/report/ |
| 발표 슬라이드 PDF | [`docs/현장신입교육로봇독_발표.pdf`](docs/현장신입교육로봇독_발표.pdf) |

## 교육 흐름 — 선을 따라 4개 구역

로봇독이 바닥 선을 따라 다음 구역으로 신입을 안내하고, 구역마다 카메라로 판정한다.
**구역마다 정답 → 초록 LED, 오답 → 빨간 LED** (틀린 구역은 다시 찾아가 재교육).

| # | 구역 | 하는 일 | 구현 파일 |
|---|---|---|---|
| ① | **선 따라 보행** | 바닥 검정 선을 따라 다음 구역으로 이동 | `line_follow_auto.py`, `linevision.py`, 로봇 `robot/main_cafe.py` |
| ② | **보호구 점검** | **안전조끼(형광색) 착용 여부**를 판정 (⚠️ 아래 참고) | `vest_check.py` |
| ③ | **위험지대 바리게이트 인지** | 라바콘·바리게이트/장애물을 인식해 LED로 경고 | `hazard_check.py` |
| ④ | **품질 검사** | 공 색으로 정품·불량을 구별 → LED·소리 | `sort_check.py` |
| ⑤ | **통합 시연** | 선 따라 이동 → 품질 검사까지 한 코스로, 라즈베리파이 5 단독 | `mission_pi.py` |

> 참고: ⑤ 최종 시연은 보행 정확도·카메라 성능 한계(아래 *실패사례*) 때문에 **품질 검사 한 구역**으로
> 압축해서 시연했다. 나머지 구역은 개별 실습으로 각각 검증했다.

> ⚠️ **미구현 (팀원 담당 예정) — ② 전체 보호구/의류 판정:** 발표 실습③은 안전모·조끼·작업복 등
> 보호구 전체 착용을 PPE 게임 화면으로 판정하는 것이었지만, 현재 코드(`vest_check.py`)는 **안전조끼
> (형광색) 하나만** 판정한다. 안전모·작업복을 포함한 전체 의류 판정은 아직 구현되지 않았다.

## 시스템 구성

```
                     Wi-Fi 스트림 :81/stream
 ESP32-S3 카메라  ───────────────────────────►  추론 1곳에서 영상 판정
 (firmware/mechdog_cam)                          ├─ 라즈베리파이 5 온보드 : mission_pi.py  (통합 시연)
 GC2145, 소프트웨어 JPEG                          └─ 또는 PC OpenCV         : *_check.py     (기능별 실습)
                                                             │
                                          판정 결과(초록/빨강/대기 + 소리)
                                                             ▼
                                              MechDog 메인 ESP32 (MicroPython)
                                              ├─ robot/main_cafe.py  : 라인 주행 + UDP/USB 수신 + LED·소리
                                              └─ robot/mechdog_rx.py : USB 전용 수신 (헤드램프만)
```

- **카메라**는 공유기에 클라이언트 모드로 붙어 영상을 Wi-Fi로 송신(전원은 로봇 IIC 4핀). 예전에는 카메라
  자체 AP에 노트북이 직접 붙어 인터넷이 끊겼는데, 공유기 접속으로 바꿔 **인터넷을 유지**한다.
- **추론**은 라즈베리파이 5가 로봇 위에서 통합 코드로 단독 처리하거나(`mission_pi.py`), 개발·실습 때는
  PC OpenCV로 기능별로 돌린다(`vest_check.py` 등). 검출 로직은 두 경우 동일하다.
- **로봇 메인 ESP32**는 바닥 검정 선을 따라 걷고, 추론 쪽에서 온 판정을 헤드 LED와 부저로 표시한다.

## 빠른 시작

### A. 기능별 실습 — PC + Wi-Fi 카메라

```powershell
py -m pip install opencv-python pyserial numpy

# 선 따라 보행 (로봇이 걷는다 — 전원/배터리 확인)
py line_follow_auto.py                 # SPACE 일시정지 · Q 종료
py line_follow_auto.py --calibrate     # 카메라 위치 바꿨으면 좌우 방향 재보정

# 비전 판정 + 헤드램프 (로봇은 걷지 않고 램프/소리만)
py vest_check.py                       # 보호구(안전조끼) 판정
py hazard_check.py                     # 바리게이트·라바콘 판정
py sort_check.py                       # 품질 검사(정품/불량 공)
#   공통 옵션:  --no-robot(화면만) · --source 사진.jpg|0(웹캠) · --selftest
```

- 로봇 USB를 PC에 연결(기본 `COM9`, 다르면 `--port COMx`). USB는 **로봇**에 꽂고 **카메라는 Wi-Fi로만** 송신.
- 헤드램프 = 초음파 센서 RGB. **초록 = 정답/정상**, **빨강 = 오답/불량**, **꺼짐/파랑 = 대기**.
  판정이 1~1.5초 유지돼야 램프가 바뀐다(떨림 방지).

### B. 통합 시연 — 라즈베리파이 5 온보드

```bash
# 라즈베리파이 위에서 (로봇에 올린 상태)
python3 mission_pi.py                   # 미션 'sort', 웹페이지 :8080
python3 mission_pi.py --mission hazard  # sort | hazard | vest | off
```

- 노트북 브라우저에서 `http://<pi-ip>:8080/` → 바닥 카메라 라인뷰 + 로봇 상태, 측면 카메라 판정뷰,
  미션 버튼, 배경 저장, (sort) 좌/우 보드 드래그 지정.
- 로봇 피드백은 Wi-Fi(UDP 9100) 또는 USB로 로봇에 전달: `K`=초록+삐삐, `X`=빨강+저음, `I`=파랑+틱.

## 기능별 상세

### ② 보호구 점검 — `vest_check.py` (안전조끼만)
- 형광 연두·노랑·주황 색 영역 합계 ≥ 화면 3% = 조끼. 얼굴(OpenCV YuNet, `models/`)이 조끼 바로 위에
  있으면 폭도 확인. 카메라에 바짝 붙은 큰 얼굴(조작자)은 무시 → 대기.
- 조끼 색이 다르면 창에서 `v` + 조끼 클릭, `s` 저장(`vest_config.json`, 각자 로컬).
- 실습에서는 보호구 착용 **웹 게임**(`safy-ppe-game`) 화면을 로봇 카메라에 보여 주고 판정했다.
- ⚠️ **판정 범위는 안전조끼(형광색) 하나뿐.** 안전모·작업복 등을 포함한 전체 보호구/의류 판정은
  아직 구현되지 않았다(팀원 담당 예정). `--zones`로 공구 태그(A~D 색) 위치 검사만 선택적으로 추가 가능.

### ③ 바리게이트 인지 — `hazard_check.py`
- 카메라 고정 후 **빈 책상에서 `b` 한 번**(배경 저장, `hazard_bg.png`). 이후 배경 대비 새로 생긴
  검은 물체 = 장애물, 흰 물체 = 라바콘. 겹친 컵은 바닥 테두리 높이로 분리해서 센다.
- 책상 뒤 사람·벽은 무시. 카메라나 조명이 바뀌면 `b`를 다시 누른다.

### ④ 품질 검사 — `sort_check.py`
- **왼쪽 밝은 보드 = 정품 자리**(검은 선 부품), **오른쪽 어두운 보드 = 불량 자리**(색깔 볼).
- **양쪽 다 올바를 때만 `OK`→초록.** 색깔 볼이 왼쪽에 있거나, 부품이 오른쪽에 있거나, 한쪽 보드에
  기대한 게 없으면 `FAIL`→빨강. 둘 다 비면 `CLEAR`→대기.
- 보드 지정(처음 1회): 창에서 `l`+드래그 = 왼쪽(정품), `r`+드래그 = 오른쪽(불량) (`sort_config.json`).
- 카메라(GC2145)가 설정한 프레임 크기를 항상 지키지 않아 160×120/320×240로 들쭉날쭉 → 매 프레임을
  320×240으로 리사이즈해 ROI가 항상 맞게 했다.

### (참고) 이어버드 케이스 결품 검사 — `buds_check.py`
품질 검사의 확장 실험. YOLO(메인) + 규칙 기반(비교/백업)으로 양쪽 버드 유무를 판정. 학습 도구는
`tools/buds_*.py`. 데이터셋·학습 모델은 저장소에 포함하지 않는다(용량). 자세한 사용법은 파일 주석 참고.

## 실패사례 (발표에 그대로 넣은 현실적 한계)

- **보행 정확도 한계** → 퀴즈마다 정해진 카메라 위치에 정확히 서지 못함(방향·거리 오차 누적).
- **카메라 각도 조절 불가** + **낮은 해상도/성능** → 도착 후 인지까지 시간이 오래 걸림.
- 그래서 퀴즈 3개를 한 코스에서 연속 진행하는 것은 불가 → 최종 시연은 **한 구역으로 압축**.

## 폴더 구조

```
robotdog-field-training/
├── mission_pi.py            # [Pi5] 통합 시연: 라인 + 보호구/바리게이트/품질 + 웹UI + 로봇 피드백
├── line_follow_auto.py      # [PC] 자율 라인 주행 메인 (비례 조향, 커브 감속, 라인 소실 복구)
├── linevision.py            # 테이프 검출 (밝기+색 엣지, 그림자/조명 기울기에 강함)
├── vest_check.py            # ② 보호구 점검 (+ 공용 카메라/안정화 코드: open_source, Stabilizer)
├── hazard_check.py          # ③ 바리게이트·라바콘 (배경 비교)
├── sort_check.py            # ④ 품질 검사 (보드 위치 + 공/부품)
├── buds_check.py            # (참고) 이어버드 결품 검사: YOLO + 규칙
├── line_follow_pc_v2.py     # 수동 시험용(W/A/D 펄스) + 공용 Camera/Robot 클래스
├── main.py, line_follow_pc.py, README_KO.txt   # 초기 버전(참고용)
├── firmware/mechdog_cam/
│   └── mechdog_cam.ino      # ESP32-S3 카메라 펌웨어 (STA/AP, 소프트웨어 JPEG, :81/stream)
├── robot/                   # MechDog 메인 ESP32 (MicroPython) — RAM 업로드/설치형
│   ├── main_cafe.py         #   라인 주행 + UDP/USB 수신 + LED·소리 (설치형 main)
│   ├── mechdog_rx.py        #   USB 전용 수신기 (헤드램프만, 모터 무관)
│   ├── lf_touch.py, main_boot.py, pong_test.py
├── tools/                   # 플래싱·배포·진단·수집 유틸
│   ├── mdlink.py            #   시리얼/raw-paste REPL (DTR/RTS 미토글 → 보드 리셋 방지)
│   ├── cam_flash.py         #   카메라 펌웨어 빌드/플래시/백업
│   ├── robot_deploy.py, robot_exec.py, robot_main_switch.py
│   ├── led_test.py, diag_robot.py, run_pong_test.py, rx_test.py, init_test.py
│   ├── find_my_camera.py, wifi_bssid.py, find_devices.py
│   ├── buds_capture.py, buds_label.py, buds_train.py
│   └── cam_view.html, cam_view2.html, udp_remote.py, start_mission.sh
├── models/face_detection_yunet_2023mar.onnx   # OpenCV 공식 얼굴 검출 (opencv_zoo)
├── docs/                    # 발표 슬라이드 PDF
├── CLAUDE.md                # 디버깅 경위·안전 수칙
└── README.md
```

## 카메라 Wi-Fi (주의)

- 주변 팀 카메라도 이름이 전부 `HW_ESP32S3CAM`이라, 내 카메라 BSSID를 한 번 지정해 둔다:
  ```powershell
  py tools\find_my_camera.py                        # 카메라별 화면을 logs\cam_<bssid>.jpg 로 저장
  py tools\find_my_camera.py --set 8c:bf:ea:87:28:25   # 내 카메라 저장 (cam_bssid.txt, 각자 로컬)
  ```
- 카메라 스트림은 **클라이언트 1명**만 받는다. `mission_pi.py` 실행 중에는 브라우저가 아니라 그 쪽에서 본다.

## 프로토콜 (PC/Pi → 로봇)

**USB 1바이트 명령** (`robot/mechdog_rx.py`):
`P` PONG · `I` MechDog 초기화 · `A` 시동 · `D`/`S` 정지 · `F`/`L`/`R` 고정 이동 ·
`0`~`8` 비례 조향(4=직진) · `Q` 상태 · `X` 수신기 종료. 명령이 500 ms 끊기면 로봇 자체 정지.
헤드램프: `G` 초록 · `E` 빨강 · `B` 파랑 · `O` 끔 (초기화 없이 사용 가능, 모터 무관).

**통합 피드백** (`mission_pi.py` → `robot/main_cafe.py`, UDP 9100 또는 USB):
`K` 초록+삐삐(정답) · `X` 빨강+저음(오답) · `I` 파랑+틱(대기/도착).

## 로봇 측 주의 (중요)

- **`/main.py`가 없으면 펌웨어가 기본 앱(BLE+WiFi) `main.py`를 재생성한다.** 이 앱은 힙을 거의 다 써서
  추가 `MechDog()`/스레드 시 `can't create thread`, `i2c command link malloc error`를 유발했다.
- 서보 보정(`set_offset`/`save_offset`), `erase_flash`, 펌웨어 재설치는 하지 않는다.
- `robot/main_cafe.py`의 `AP_PASSWORD`는 **배포 전 각자 바꾼다**(공개 저장소라 placeholder로 둠).

## 문제 해결

- **주행 중 `ClearCommError ... 액세스가 거부` 후 종료**: 모터에 힘이 들어갈 때 보드가 재부팅돼 USB가 끊긴 것.
  거의 항상 **배터리 부족 또는 전원 스위치 OFF**(USB 전원만으로는 서보 구동 불가). 충전된 배터리로 교체.
- 같은 COM 포트를 쓰는 프로그램(miniterm, Hiwonder 에디터)은 한 번에 하나만.

## 안전

소프트웨어 정지는 비상정지 장치가 아니다. 시험 중엔 전원 스위치를 바로 끌 수 있게 하고, USB 케이블이
다리에 걸리지 않게 한다.

## 팀 — 13팀 대북이

이희용(기획·PPT/시뮬레이션) · 황인주(발표) · 장우진 · 김준한 · 오수진(기술 구현·자료 수집)

사용 기술: MechDog · ESP32-S3 카메라 · Raspberry Pi 5 · 색 인식·라인 추적 · 3D 시뮬레이터
