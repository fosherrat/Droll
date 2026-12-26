# 덕트 동축 드론 v1 · 구매 목록과 호환성 (draft, 2026-12-21)

기준: 지름 20–25 cm, 5인치 프롭 2개 동축(위 CW, 아래 CCW), 날개판 4개, 4S, ArduPilot `FRAME_CLASS = 9` (Coax).
가격은 검색 시점 판매가이며 재고·가격은 바뀜. 환율은 1달러 ≈ 1,450원으로 가정.
해외 직구는 한 번 주문이 150달러(미국 발송 200달러) 이하면 관세가 면제되므로 주문을 나눠서 하는 게 유리함.

## 1. 구매 목록

| # | 부품 | 선택 | 수량 | 단가 | 링크 | 지원 |
|---|---|---|---|---|---|---|
| 1 | 비행 컨트롤러 | **Matek H743-WING V3** (전원 분배·전류 센서·서보 BEC 내장) | 1 | £96–110 (약 18–20만 원) | [HobbyRC UK](https://hobbyrc.co.uk/matek-h743-wing-v3-flight-controller) · [3DXR](https://www.3dxr.co.uk/products/matek-systems-flight-controller-h743-wing-v3) · [FPV24](https://fpv24.com/en/matek-systems/mateksys-h743-wing-v3-flight-controller) | 자체 |
| 2 | 모터 | **iFlight XING2 2207 2755KV** (4S용) | 2 + 예비 1 | $21.99 | [iFlight 공식](https://shop.iflight.com/xing2-2207-4s-6s-fpv-motor-unibell-pro1464) · [RobotShop](https://robotshop.com/products/iflight-xing2-2207-fpv-motor-unibell-2755kv) | 지원 |
| 3 | ESC | **SpeedyBee BLS 50A 4-in-1** 30×30, 3–6S (4채널 중 2개 사용) | 1 | 약 $45 | [RaceDayQuads](https://www.racedayquads.com/products/speedybee-bls-50a-3-6s-30x30-4in1-esc) · [Unmanned Tech](https://www.unmannedtechshop.co.uk/products/speedybee-bls-50a-4in1-esc) | 지원 |
| 4 | 프롭 | **HQProp 5×4.3×3 V1S** (1봉 = CW 2 + CCW 2) | 3봉 | $3.69–4.99 | [GetFPV](https://www.getfpv.com/hqprop-dp-5x4-3x3-pc-v1s-light-green-propeller-3-blade-2cw-2ccw-bag.html) · [RaceDayQuads](https://www.racedayquads.com/products/hq-v1s-5x4-3x3-5-prop-choose-your-color) | 지원 |
| 5 | 날개판 서보 | **EMAX ES08MD II** (디지털, 금속 기어, 12 g) | 4 + 예비 1 | 약 $11.5 | [RaceDayQuads](https://www.racedayquads.com/products/emax-es08md-ii-12g-digital-metal-gear-servo) | 지원 |
| 6 | 옵티컬 플로우 + 거리센서 | **Matek 3901-L0X** | 1 | $35.99 / £29.90 | [RaceDayQuads](https://www.racedayquads.com/collections/new-products/products/matek-3901-l0x-optical-flow-lidar-sensor) · [3DXR](https://www.3dxr.co.uk/products/matek-systems-optical-flow-lidar-sensor-3901-l0x) | 지원 |
| 7 | 수신기 | **RadioMaster RP1 V2** (ELRS 2.4 GHz) | 1 | $18.99 | [RadioMaster 공식](https://www.radiomasterrc.com/products/rp1-expresslrs-2-4ghz-nano-receiver) | 지원 |
| 8 | 배터리 | **CNHL Black Series 2S 1500 mAh 100C** XT60 (102 g, 20×34×75 mm). 2개를 **직렬**로 묶어 4S로 사용. **4S 팩을 넣으면 안 됨** (직렬이면 33.6 V로 ESC 한계 6S 초과) | 비행 1회분 2개, 예비까지 4개 | 가격 미확인 | [CNHL 공식](https://chinahobbyline.com/products/cnhl-black-series-1500mah-7-4v-2s-100c-lipo-battery-with-xt60-plug) | 지원 |
| 9 | 조종기 (없으면) | **RadioMaster Pocket ELRS** | 1 | $55–78 | [RaceDayQuads](https://www.racedayquads.com/products/radiomaster-pocket-edgetx-rc-transmitter-choose-version) · [HobbyRC UK](https://www.hobbyrc.co.uk/radiomaster-pocket-transmitter-elrs-clear) | ? |
| 10 | 충전기 (없으면) | **ISDT 608AC** (AC 내장) | 1 | $60–65 | [Progressive RC](https://www.progressiverc.com/products/isdt-608ac) | ? |
| 11 | 추력 시험대 로드셀 | 5 kg 4선식 풀브리지 | 1 | 13,000원 | [디바이스마트](https://www.devicemart.co.kr/goods/view?no=1360976) | 지원 |
| 12 | 추력 시험대 앰프 | HX711 모듈 | 1 | 1,700–5,000원 | [디바이스마트](https://www.devicemart.co.kr/goods/view?no=15008022) | 지원 |
| 13 | 기타 | XT60 커넥터, 실리콘 전선 16/22 AWG, M3·M2 볼트, Ø3 카본봉 (MR63 안지름이 3 mm), MR63 베어링, PETG 필라멘트 | — | 약 5–10만 원 | 국내 (디바이스마트, 엘레파츠) | 지원 |
| 14 | 옵니휠 (v2) | **Nexus 14184** 38 mm 더블, 구멍 3 mm, 20 g | 3 | 가격 미확인 | [Nexus 공식](https://www.nexusrobot.com/products/14184-38mm-plastic-omni-wheel) · [RobotShop](https://www.robotshop.com/products/nexus-38mm-plastic-omni-wheel) | ? |
| 15 | 휠 모터 (v2) | **Pololu 50:1 Micro Metal Gearmotor HP 6V** (N20, 9.5 g) | 3 | 가격 미확인 | [Pololu](https://www.pololu.com/product/998) | ? |
| 16 | 휠 모터 드라이버 (v2) | DRV8833 보드 (채널 2개짜리) | 2 | 가격 미확인 | 링크 미확인 | ? |
| 17 | 고정용 구슬 (v2) | 19.05 mm (3/4인치) 아세탈(POM) 구슬 + 바깥지름 12 mm 압축 스프링 | 3세트 | 가격 미확인 | 링크 미확인 | ? |
| 18 | 구껍질 잠금 (v2) | M3×5 접시머리 볼트 + M3 3 mm 인서트 | 3세트 | — | 국내 | ? |

**알리익스프레스:** 프롭, 서보, 배터리, HX711, 볼트처럼 싼 소모품은 알리가 가장 쌈 ([검색: HQProp 5x4.3x3](https://ko.aliexpress.com/w/wholesale-hqprop-5x4.3x3.html), [검색: ES08MD II](https://ko.aliexpress.com/w/wholesale-es08md-ii.html)).
단 **Matek 비행 컨트롤러는 알리에서 가짜가 팔린다는 보고가 있으니** 공인 판매점에서만 살 것 ([ArduPilot 포럼](https://discuss.ardupilot.org/t/fake-matek-flight-controllers/118247)).

### 합계 (대략)
| 구분 | USD | 원 |
|---|---|---|
| 지원 대상 부품 (2–8, 11–13) | 약 $300 + 국내 약 10만 원 | **약 53만 원** |
| 자체 구매: 비행 컨트롤러 | 약 $130 | **약 19만 원** |
| 조종기 + 충전기 (없을 때) | 약 $120–140 | 약 17–20만 원 |

위 합계는 v1(4S 팩 2개) 기준이며, 2S 팩으로 바뀐 차액과 v2 부품(14–18번) 가격은 아직 넣지 않음.

이전 페이지에서 따로 잡았던 **파워 모듈과 BEC는 H743-WING V3에 내장**돼 있어 빠짐.

## 2. 호환성 확인

| 연결 | 확인한 내용 | 결과 |
|---|---|---|
| 배터리 ↔ 비행 컨트롤러 | H743-WING V3 입력 3–8S. 2S 두 개 직렬 = 4S(14.8 V) OK. XT60 직렬 하네스 필요, "2S 전용" 표시 | OK |
| 배터리 ↔ ESC | BLS 50A는 3–6S. 4S OK | OK |
| 모터 ↔ ESC 전류 | XING2 2755KV 최대 전류 40.35 A, ESC 연속 50 A | OK |
| 모터 ↔ 배터리 | 2755KV는 4S용으로 나온 권선 (6S면 과열) | OK, 4S 고정 |
| 모터 ↔ 프롭 | 모터 축 M5, 프롭 구멍 5 mm. 마운트 16×16 M3 | OK |
| 동축 회전 방향 | 위 CW·아래 CCW. 모터 회전 방향은 ESC 설정으로 뒤집음, 프롭은 봉지에 CW·CCW 둘 다 있음 | OK |
| 서보 ↔ 서보 전원 | ES08MD II는 4.8–6.0 V. H743-WING 서보 레일은 점퍼로 5 / 6 / 7.2 V, 8 A | **점퍼를 6 V로**. 7.2 V면 서보가 탐 |
| 수신기 ↔ 조종기 | 둘 다 ELRS 2.4 GHz. ELRS 메이저 버전(v3)과 바인딩 문구를 맞춰야 함 | OK |
| 수신기 ↔ 비행 컨트롤러 | CRSF, 송수신 둘 다 되는 UART 필요. `SERIALx_PROTOCOL = 23`, `RC_OPTIONS` 13번 비트(ELRS 420 kbaud) | OK |
| 플로우 센서 ↔ 비행 컨트롤러 | MSP over UART, ArduPilot 4.1 이상. `SERIALx_PROTOCOL = 32`, `FLOW_TYPE = 7`, `RNGFND1_TYPE = 32` | OK |
| 플로우 센서 거리 | VL53L0X 거리센서는 실내 약 2 m까지 | 실내 저고도용 |
| **ESC 신호 ↔ 출력 핀 묶음** | 아래 참고 | **설정 바꿔야 함** |
| 휠 모터 ↔ 전원 (v2) | N20은 6 V, DRV8833은 최대 약 10.8 V. **배터리(최대 16.8 V)에 직접 연결하면 안 됨.** 서보와 같은 6 V 레일 사용. 모터 3개 정지 전류 합 약 4.8 A라 서보와 합쳐 8 A 안에 드는지 확인 필요 | 6 V 레일만 |
| 휠 드라이버 ↔ 출력 핀 (v2) | 모터 3개에 PWM 6개. 남은 7–12번 출력으로 가능할 것으로 보이나 ArduPilot 설정은 확인 안 됨 | **확인 필요** |
| 플로우 센서 ↔ 구껍질 (v2) | 센서가 구르는 메쉬 너머로 바닥을 보므로 고도·위치 값이 튈 수 있음 | **시험 필요** |
| 덕트 ↔ 프롭 | 5인치 = 127 mm. 덕트 안지름 약 129 mm (프롭 끝 간격 1 mm), 바깥 지름 20–25 cm 안에 들어감 | OK |

### 꼭 알아야 할 설정: 모터를 출력 1·2번으로 옮길 것
- ArduPilot Coax 기본값은 **날개판 = 출력 1–4번, 모터 = 출력 5·6번** (Motor5 = CCW, Motor6 = CW). 출처: ArduPilot 소스 `AP_MotorsCoax.cpp`.
- Matek H743 보드의 출력은 타이머로 묶여 있음: **1–2번 / 3–6번 / 7–10번 / 11–12번**. 출처: ArduPilot `hwdef/MatekH743/hwdef.dat`.
- 같은 묶음 안에서는 DShot과 서보용 PWM을 섞을 수 없음. 기본값대로면 모터(5·6번)와 날개판(3·4번)이 같은 묶음이라 **날개판 서보 2개가 동작하지 않음**.
- 해결: `SERVO1_FUNCTION = 37` (Motor5), `SERVO2_FUNCTION = 38` (Motor6), `SERVO3`–`6_FUNCTION = 33`–`36` (날개판 4개). 모터는 1–2번(DShot), 날개판은 3–6번(PWM)으로 배선.
- 보드의 S1–S12 패드 번호가 PWM 1–12와 같은지는 받은 보드 핀맵으로 한 번 더 확인할 것.

### 무게와 추력 (추정, 시험대로 확인할 것)
- 무게: 모터 63 + 프롭 8 + ESC 14 + 서보 48 + 비행 컨트롤러·센서·수신기 약 40 + 배터리 183 + 덕트·프레임 150–200 + 전선 30 ≈ **540–590 g**.
- 3D 모델 기준 갱신 (2026-12-26): PETG 약 312 g, TPU 약 18 g 출력. 배선을 뺀 전체 약 **730 g**, 전선 30 g을 더하면 약 **760 g**. 프레임이 위 추정보다 무거움.
- v2 기준 (2026-12-26): 옵니휠·구슬 롤러·구껍질까지 배선을 뺀 전체 약 **1,120 g**, 전선 30 g을 더하면 약 **1,150 g**. 그중 구껍질이 약 175 g.
- 2207 / 5인치 / 4S 모터 1개 최대 추력은 보통 1.2–1.5 kg (이 모터의 실측표는 못 찾음). 동축 ×1.6이면 약 2 kg → v2는 추력이 무게의 약 1.7배 (추정). 메쉬가 바람을 막는 손실은 빼지 않은 값이라 실제는 더 낮음.

### 3D 모델과 렌더링
- 돌려 볼 수 있는 모델: https://claude.ai/artifact/VtUgrem25SLn9gfi4nzfyv
- 그림: [`renders/`](renders/) (전체, 구껍질 연 모습, 단면, 구슬 롤러 확대, 본체, 아래쪽 옵니휠). 전선은 그리지 않음.
- 배치: 배터리는 덕트 바깥 좌우에 하나씩, 구동 옵니휠 3개는 아래 커버에 120° 간격, 구슬 롤러 3개는 몸체 어깨에 120° 간격. 구껍질 지름 약 284 mm (적도 잠금부는 약 290 mm).
- 무게중심: 중심축에서 0.2 mm 이내, 구 중심보다 약 4 mm 아래 (모델 계산값, 배선 제외).
- 부품 크기는 판매처 표기값. 커넥터·칩 배치, 모터 내부, 프로펠러 날개 모양은 어림한 것.

### v2 안전 점검에서 나온 것 (아직 설계에 반영 안 됨)
자동 점검 결과라 빠진 것이 있을 수 있음. 실제 사용 전에 잘 아는 사람의 확인이 필요함.
- **아래쪽 센서가 구껍질을 봄:** 거리센서가 바닥 대신 메쉬를 읽어 고도 유지 중 갑자기 올라가거나 움직일 수 있음. 구껍질을 씌운 상태에서는 플로우·거리센서를 고도·위치 기준으로 쓰지 말고, 첫 비행은 그물 안에서 할 것.
- **밖에서 전원을 끊을 수 없음:** 배터리 커넥터가 문과 구껍질 안쪽에 있음. 위쪽에 전원 분리용 루프 플러그와 손이 들어가는 뚜껑을 다는 안이 있음. 그 전에는 프롭을 뺀 상태로 배터리를 갈고, 조종기에 시동 스위치를 둘 것.
- **2S 팩 두 개의 충전량이 다를 수 있음:** 비행 컨트롤러는 합계 전압만 봄. 팩을 짝으로 번호를 붙여 같이 충전·교체하고, 팩마다 셀 전압 알람을 달 것.
- **모터 열:** PETG는 70–80 °C에서 물러짐. 초기 비행마다 모터 마운트와 볼트를 확인할 것.

## 출처
- ArduPilot 소스: [AP_MotorsCoax.cpp](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Motors/AP_MotorsCoax.cpp), [MatekH743 hwdef.dat](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_HAL_ChibiOS/hwdef/MatekH743/hwdef.dat)
- [Matek H743-WING 제품 페이지](https://www.mateksys.com/?p=7109), [ArduPilot Matek H743 문서](https://ardupilot.org/plane/docs/common-matekh743-wing.html), [ArduPilot Coax 문서](https://ardupilot.org/copter/docs/singlecopter-and-coaxcopter.html)
- [ArduPilot 3901-L0X 문서](https://ardupilot.org/copter/docs/common-mateksys-optflow-3901L0X.html), [ArduPilot ELRS 문서](https://ardupilot.org/copter/docs/common-tbs-rc.html)
- [EMAX ES08MD II 매뉴얼](https://www.rotorama.com/assets/docs/394dce6cabeb549fc55e8793485c6253/48060-1/emax-es08md-ii-manual-en.pdf)
