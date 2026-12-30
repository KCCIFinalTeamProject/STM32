# Pan/Tilt 서보 및 솔레노이드 원격 제어 통신 프로토콜 (270° 서보 + 12V 솔레노이드 발사 모드 반영)

- **문서 버전**: `v1.3` (270° 서보 + DC 12V 솔레노이드 TAU-0530T 단발/3점사/연사 100ms 반영)
- **작성일**: `2026-12-29`
- **적용 범위**: 단일 조이스틱(상/하/좌/우) 기반 2축 서보(Pan/Tilt, **270°**) + Raspberry Pi 4 GPIO 버튼 2개(발사 버튼 + 발사 모드 전환 버튼) 기반 **솔레노이드(`TAU-0530T`, 100 ms 간격)** 원격 제어
- **중요 안내**: 본 프로토콜은 **ROS2와 완전히 독립된(Non-ROS2) 단독 통신 규격**입니다. 기존 ROS2 원격 제어 포트(`9000/9001`) 및 토픽과 분리되어 동작합니다.

---

## 1. 개요 및 시스템 아키텍처

```mermaid
flowchart LR
    PI["Raspberry Pi 4\n(조이스틱 + 발사 버튼 + 모드 버튼)"] -->|"Wi-Fi / LAN\nUDP :5005 (UTF-8 JSON)\n30~50 Hz"| JET["Jetson Orin Nano\n(데드존·적분·워치독·중계)"]
    JET -->|"UART1 /dev/ttyTHS1\n115200 8N1 (12B Binary + CRC16)\n50 Hz"| STM["STM32\n(하드 리미트·Slew-rate·PWM\n+ 솔레노이드 단발/3점사/연사 100ms)"]
    STM -.->|"STAT / ACK (12B Binary)"| JET
    JET -.->|"상태 응답 (JSON, 선택)"| PI
```

### 담당자별 역할 분담

| 담당 | 입력 | 처리 책임 | 출력 |
| --- | --- | --- | --- |
| **Raspberry Pi 4** | 조이스틱 축 `(X, Y)`, GPIO 발사 버튼(`BCM22`), GPIO 모드 전환 버튼(`BCM23`) | `-1.0 ~ +1.0` 정규화, `seq` 증가, `center`/`estop`/`fire`/`fire_mode`(`single`/`burst`/`auto`) 생성, 주기 송신(하트비트 겸용) | Jetson `UDP :5005` JSON 송신 |
| **Jetson Orin Nano** | Pi UDP JSON, STM32 UART STAT | `seq` 역전 무시, 데드존 적용, `vel`/`abs` 모드 처리(목표 각도 계산), `fire` → `flags bit3` · `fire_mode` → `flags bit4..5` 매핑, Pi 타임아웃(`300 ms`) 감시, 12B 프레임 패킹/CRC | STM32 `/dev/ttyTHS1` 12B 프레임 송신 (선택: Pi 상태 ACK) |
| **STM32** | Jetson UART1 12B CMD | `SOF` 동기화, CRC-16 검증, 통신 타임아웃(`500 ms`) 감시, 기구 한계각 클램핑, Slew-rate 제한, 서보 PWM(50 Hz) 및 **솔레노이드 100 ms ON / 100 ms OFF (단발·3점사·연사)** 구동 | 서보 PWM(500~2500 µs), 솔레노이드 GPIO(`PD14`), Jetson UART1 12B STAT/ACK |

---

## 2. 좌표계, 제어 모드 및 합의 기본값

### 2.1 축 및 부호 규칙

| 조이스틱 축 | 입력 값 | 방향 | 대상 서보 | 각도/속도 변화 (기본) |
| --- | --- | --- | --- | --- |
| `x` | `-1.0` | 왼쪽 (Left) | Pan | 각도 감소 (`-` 방향) |
| `x` | `0.0` | 중앙 (Neutral) | Pan | 정지 (`vel`) / `135.0°` (`abs`) |
| `x` | `+1.0` | 오른쪽 (Right) | Pan | 각도 증가 (`+` 방향) |
| `y` | `-1.0` | 아래 (Down) | Tilt | 각도 감소 (`-` 방향) |
| `y` | `0.0` | 중앙 (Neutral) | Tilt | 정지 (`vel`) / `135.0°` (`abs`) |
| `y` | `+1.0` | 위 (Up) | Tilt | 각도 증가 (`+` 방향) |

> 기구 조립 방향이 반대일 경우 송신 측(Pi)이 아닌 **수신 측(STM32 또는 Jetson 설정)의 방향 부호(`±1`)**에서 반전하여 프로토콜 일관성을 유지합니다.

### 2.2 제어 모드 정의

1. **`vel` (속도/증분 모드 — 권장 기본값)**
    - 조이스틱을 민 방향으로 서보가 계속 이동하며, **손을 놓아 중앙 `(0, 0)`으로 복귀하면 현재 각도에서 정지**합니다.
    - 카메라 팬/틸트, 조준 장치 등 미세 각도 유지가 필요한 용도에 적합합니다.
2. **`abs` (절대각 모드)**
    - 조이스틱 위치 `-1.0 ~ +1.0`이 서보 각도 범위(`MIN ~ MAX`, 기본 `0.0° ~ 270.0°`)에 1:1 매핑됩니다.
    - 손을 놓아 중앙으로 복귀하면 서보도 중앙(`135.0°`)으로 복귀합니다.

### 2.3 공통 기본 파라미터 (270° 서보 기준)

| 항목 | 기본값 | 비고 |
| --- | --- | --- |
| **Pi → Jetson 포트** | `UDP 5005` | 기존 ROS2 포트(`9000/9001`)와 비중복 |
| **Pi 송신 주기** | `30 ~ 50 Hz` (`20 ~ 33 ms`) | 입력 변화가 없어도 주기 송신 권장(하트비트) |
| **Jetson ↔︎ STM32 UART** | `/dev/ttyTHS1`, `115200 bps`, `8N1` | Flow Control 없음, Little-Endian (STM32 `USART2` `PD5/PD6`) |
| **Jetson → STM32 주기** | `50 Hz` (`20 ms`) | 일반 RC 서보 PWM 주기(50 Hz)와 동기 |
| **Pan / Tilt 각도 범위** | **`0.0° ~ 270.0°` (`0 ~ 2700`, 0.1° 단위)** | 기구 간섭 시 STM32에서 별도 리미트 적용 |
| **중앙(Center) 각도** | **`135.0°` (`1350`)** | Pan/Tilt 공통 기본값 |
| **조이스틱 데드존** | `0.08` | `|x| < 0.08 → 0.0`, `|y| < 0.08 → 0.0` |
| **최대 각속도 (`vel` 모드)** | `135.0 °/s` (`2.7 °/20ms`) | 필요 시 조정 (`VEL_MAX_DEG10_PER_TICK`) |
| **Slew-rate 제한 (STM32)** | `5.4 °/20ms` (`270.0 °/s`) | 0°↔270° 약 1.0초 (`SLEW_STEP_DEG10`) |
| **서보 PWM 규격** | `50 Hz` (`20 ms`), `500 ~ 2500 µs` | **`0.0° = 500 µs`, `135.0° = 1500 µs`, `270.0° = 2500 µs`** |
| **솔레노이드 출력 핀** | STM32 `PD14` (Arduino `D10`), `Active-High` | `IRLZ44N` MOSFET + 플라이백 다이오드(`1N4007`) + 외부 DC 12V 필수 (`TAU-0530T`) |
| **솔레노이드 작동 간격** | **`100 ms ON / 100 ms OFF`** (주기 `200 ms`, 5 Hz) | 단발(`1발`) / 3점사(`3발`) / 연사(`누르는 동안 반복`, 최대 50발 연속 안전 제한) |

---

## 3. 구간 1: Raspberry Pi ↔︎ Jetson (Wi-Fi / LAN UDP JSON)

- **전송 계층**: UDP (실시간 스트리밍에서 TCP 재전송 블로킹/지연 방지)
- **인코딩**: UTF-8 JSON (1 패킷 = 1 UDP 데이터그램, 줄바꿈 문자 불필요)
- **포트**: Jetson 수신 대기 `0.0.0.0:5005`
- **전송 주기**: `30 ~ 50 Hz`

### 3.1 요청 스키마 (Pi → Jetson)

| 필드 | 타입 | 범위 / 허용 값 | 필수 | 설명 |
| --- | --- | --- | --- | --- |
| `seq` | `uint32` | `0 ~ 4294967295` | O | 패킷 순번. UDP 순서 역전 시 이전 `seq` 패킷 무시 |
| `x` | `float` | `-1.0 ~ +1.0` | O | 좌(`-1.0`) / 중앙(`0.0`) / 우(`+1.0`) → Pan 서보 |
| `y` | `float` | `-1.0 ~ +1.0` | O | 하(`-1.0`) / 중앙(`0.0`) / 상(`+1.0`) → Tilt 서보 |
| `mode` | `string` | `"vel"` \| `"abs"` | O | `"vel"` = 증분/속도 제어, `"abs"` = 절대각 제어 |
| `center` | `bool` | `true` \| `false` | O | `true` 시 Pan/Tilt 중앙(`135.0°`, `135.0°`) 복귀 명령 |
| `estop` | `bool` | `true` \| `false` | O | `true` 시 비상정지 활성화 (서보 정지 및 솔레노이드 즉시 OFF) |
| `fire` | `bool` | `true` \| `false` | 선택(기본 `false`) | Pi4 GPIO 발사 버튼(`BCM22`) 눌림 상태 (`estop` 시 무조건 `false`) |
| `fire_mode` | `string` | `"single"` \| `"burst"` \| `"auto"` | 선택(기본 `"single"`) | Pi4 GPIO 모드 전환 버튼(`BCM23`)으로 선택한 발사 모드 (`단발` / `점사(3발)` / `연사`) |

#### JSON 예시

- **오른쪽 위로 이동 (`vel` 모드)**

```json
{"seq": 1024, "x": 0.50, "y": 1.00, "mode": "vel", "center": false, "estop": false, "fire": false, "fire_mode": "single"}
```

- **중립/정지 (손을 놓은 상태)**

```json
{"seq": 1025, "x": 0.00, "y": 0.00, "mode": "vel", "center": false, "estop": false, "fire": false, "fire_mode": "single"}
```

- **중앙 복귀 요청**

```json
{"seq": 1026, "x": 0.00, "y": 0.00, "mode": "vel", "center": true, "estop": false, "fire": false, "fire_mode": "single"}
```

- **비상정지(E-STOP)**

```json
{"seq": 1027, "x": 0.00, "y": 0.00, "mode": "vel", "center": false, "estop": true, "fire": false, "fire_mode": "single"}
```

- **3점사 발사 요청 (100 ms ON / 100 ms OFF × 3회)**

```json
{"seq": 1028, "x": 0.00, "y": 0.00, "mode": "vel", "center": false, "estop": false, "fire": true, "fire_mode": "burst"}
```

### 3.2 상태 응답 스키마 (Jetson → Pi, 선택)

```json
{"ack_seq": 1028, "pan_deg": 147.5, "tilt_deg": 124.0, "stm_ok": true, "estop": false, "sol_on": true, "shot_count": 5}
```

| 필드 | 타입 | 설명 |
| --- | --- | --- |
| `ack_seq` | `uint32` | 마지막으로 처리한 Pi 요청 `seq` |
| `pan_deg` | `float` | STM32가 보고한 현재 Pan 각도 (`°`, `0.0 ~ 270.0`) |
| `tilt_deg` | `float` | STM32가 보고한 현재 Tilt 각도 (`°`, `0.0 ~ 270.0`) |
| `stm_ok` | `bool` | STM32 UART 응답 정상 여부 (최근 `500 ms` 이내 STAT 수신 시 `true`) |
| `estop` | `bool` | 현재 비상정지 상태 |
| `sol_on` | `bool` | STM32 솔레노이드 실제 통전 상태 (`STAT flags bit3`) → Pi `BCM17` LED |
| `shot_count` | `uint32` | STM32 누적 실제 발사 횟수 (`STAT flags bit4..7` `shot_seq` 4비트 순환 카운터 기반 복원) |

### 3.3 Raspberry Pi 담당자 구현 체크리스트

- [ ] 조이스틱 X/Y 원시값을 `-1.0 ~ +1.0`으로 정규화 및 클램핑
- [ ] 매 전송 시 `seq` 1씩 증가 (`uint32` 래핑)
- [ ] 입력 변화가 없어도 **최소 20 Hz 이상(권장 30~50 Hz)** 하트비트 겸 주기 송신
- [ ] **발사 버튼(GPIO `BCM22`)** 디바운싱 후 `"fire"` 필드 반영
- [ ] **모드 전환 버튼(GPIO `BCM23`)** 누를 때마다 `"single"` → `"burst"` → `"auto"` 순환 전환 후 `"fire_mode"` 필드 반영
- [ ] JSON UTF-8 단일 데이터그램으로 Jetson `<JETSON_IP>:5005` 전송

---

## 4. 구간 2: Jetson ↔︎ STM32 (UART1 고정 12바이트 바이너리)

- **물리 인터페이스**: Jetson UART1 (`/dev/ttyTHS1`, `3100000.serial`) ↔︎ STM32 `USART2` (`PD5`/`PD6`)
- **통신 설정**: `115200 bps`, `8 data bits`, `No parity`, `1 stop bit` (`8N1`), **Flow Control = None**
- **바이트 오더**: **Little-Endian (LE)** (Jetson ARM64 / STM32 Cortex-M 동일)
- **전송 주기**: `50 Hz` (`20 ms`) — 12B 전송 시간 ≈ `1.04 ms` (대역폭 점유율 약 5%)

### 4.1 하드웨어 배선 (Jetson Orin Nano 40-pin J12 ↔︎ STM32F767ZI)

| Jetson Orin Nano (J12) | STM32F767ZI (`USART2`) | 신호 | 비고 |
| --- | --- | --- | --- |
| **Pin 8** (`UART1_TXD`) | **`PD6`** (`USART2_RX`) | 3.3V TTL | 교차 연결 |
| **Pin 10** (`UART1_RXD`) | **`PD5`** (`USART2_TX`) | 3.3V TTL | 교차 연결 |
| **Pin 6** 또는 **Pin 9** (`GND`) | **`GND`** | GND | 공통 접지 필수 |

> **주의 (TXB0108 레벨 시프터)**: Jetson 40핀 헤더에는 자동 양방향 레벨 시프터(TXB0108)가 내장되어 있습니다. STM32 핀에 **강한 외부 풀업/풀다운 저항**이 연결되어 있으면 신호가 왜곡될 수 있으므로, STM32 측은 기본 **Push-Pull TX / Pull-up 없는 RX** 구성을 권장합니다.
|

### 4.2 명령 프레임: Jetson → STM32 (`12 bytes`)

| Byte Offset | 크기 | 필드 | 타입 | 설명 |
| --- | --- | --- | --- | --- |
| `0..1` | 2B | `sof` | `uint8[2]` | 프레임 시작 마커: `0xAA`, `0x55` |
| `2` | 1B | `msg_id` | `uint8` | `0x01` (서보 제어 명령) |
| `3` | 1B | `seq` | `uint8` | 시퀀스 번호 (`0 ~ 255` 순환) |
| `4` | 1B | `mode` | `uint8` | 제어 모드 (아래 표 참조) |
| `5` | 1B | `flags` | `uint8` | 제어 플래그 비트마스크 (아래 표 참조) |
| `6..7` | 2B | `pan` | `int16` (LE) | 좌/우 Pan 값 (`mode`에 따라 단위 상이) |
| `8..9` | 2B | `tilt` | `int16` (LE) | 상/하 Tilt 값 (`mode`에 따라 단위 상이) |
| `10..11` | 2B | `crc16` | `uint16` (LE) | **CRC-16/CCITT-FALSE** (`Byte 2..9`, 총 8B 대상) |

#### `mode` 값 정의

| 값 | 이름 | `pan` / `tilt` 단위 및 범위 | 설명 |
| --- | --- | --- | --- |
| `0x00` | `VEL` | `-1000 ~ +1000` | 정규화 조이스틱 속도 (`-1.0 ~ +1.0` × 1000) |
| `0x01` | `ANGLE` | **`0 ~ 2700` (0.1° 단위)** | 목표 절대각 (예: `1350` = `135.0°`, `2055` = `205.5°`) |
| `0x02` | `PWM` | `500 ~ 2500` (**µs 단위**) | 서보 펄스 폭 직접 제어 (보정/테스트용) |

#### `flags` 비트마스크 정의

| 비트 | 마스크 | 이름 | 설명 |
| --- | --- | --- | --- |
| `bit 0` | `0x01` | `ENABLE` | `1`: PWM 및 솔레노이드 출력 활성화, `0`: 출력 해제 (솔레노이드 즉시 OFF) |
| `bit 1` | `0x02` | `ESTOP` | `1`: 비상정지 활성화 (`ENABLE`보다 최우선, 솔레노이드 즉시 OFF) |
| `bit 2` | `0x04` | `CENTER` | `1`: Pan/Tilt 중앙(`135.0°`, `135.0°`) 복귀 |
| `bit 3` | `0x08` | `FIRE` (`SOLENOID`) | `1`: 발사 버튼 눌림, `0`: 뗌 |
| `bit 4..5` | `0x30` | `FIRE_MODE` | 발사 모드 2비트 (`0=single(0x00)`, `1=burst(0x10)`, `2=auto(0x20)`, `3=예약`) |
| `bit 6..7` | `0xC0` | `RESERVED` | `0`으로 유지 |

### 4.3 상태/응답 프레임: STM32 → Jetson (`12 bytes`, 동일 구조)

| Byte Offset | 크기 | 필드 | 타입 | 설명 |
| --- | --- | --- | --- | --- |
| `0..1` | 2B | `sof` | `uint8[2]` | 프레임 시작 마커: `0xAA`, `0x55` |
| `2` | 1B | `msg_id` | `uint8` | `0x81` (STM32 상태/ACK) |
| `3` | 1B | `ack_seq` | `uint8` | 마지막으로 정상 수신한 명령의 `seq` |
| `4` | 1B | `status` | `uint8` | 상태 코드 (아래 표 참조) |
| `5` | 1B | `flags` | `uint8` | `bit0`: PWM 출력중, `bit1`: E-STOP 활성, `bit3`: 솔레노이드 실제 통전(`sol_on`), `bit4..7`: 실제 발사 4비트 순환 카운터(`shot_seq`, `0..15`) |
| `6..7` | 2B | `cur_pan` | `int16` (LE) | 현재 Pan 각도 (`0.1°` 단위, 예: `1350` = `135.0°`) |
| `8..9` | 2B | `cur_tilt` | `int16` (LE) | 현재 Tilt 각도 (`0.1°` 단위, 예: `1350` = `135.0°`) |
| `10..11` | 2B | `crc16` | `uint16` (LE) | **CRC-16/CCITT-FALSE** (`Byte 2..9`, 총 8B 대상) |

#### `status` 코드 정의

| 값 | 이름 | 설명 |
| --- | --- | --- |
| `0x00` | `OK` | 정상 수신 및 구동 |
| `0x01` | `CRC_ERR` | CRC 불일치 (프레임 폐기) |
| `0x02` | `CLAMPED` | 요청 값이 기구 한계각을 벗어나 클램핑됨 |
| `0x03` | `WATCHDOG_TIMEOUT` | `500 ms` 이상 Jetson 명령 미수신 (현재 각도 홀드) |
| `0x04` | `ESTOP` | 비상정지 상태 |

### 4.4 CRC-16/CCITT-FALSE 규격 및 검증 벡터 (270° 기준)

- **알고리즘**: `CRC-16/CCITT-FALSE`
- **다항식 (Poly)**: `0x1021`
- **초기값 (Init)**: `0xFFFF`
- **입출력 반전 (RefIn / RefOut)**: `False` / `False`
- **최종 XOR (XorOut)**: `0x0000`
- **계산 범위**: `frame[2..9]` (총 8바이트, `SOF`와 `crc16` 제외)
- **직렬화**: Little-Endian (`low byte` 먼저 전송)

#### 검증된 12바이트 테스트 벡터

| 시나리오 | 필드 값 | `crc16` | 12바이트 HEX (송신 순서) |
| --- | --- | --- | --- |
| 중앙 각도 명령 (135.0°) | `id=0x01, seq=1, mode=1, flags=0x01, pan=1350, tilt=1350` | `0x7447` | `AA 55 01 01 01 01 46 05 46 05 47 74` |
| 조이스틱 속도 (우상) | `id=0x01, seq=2, mode=0, flags=0x01, pan=500, tilt=1000` | `0x77AB` | `AA 55 01 02 00 01 F4 01 E8 03 AB 77` |
| 비상정지 (E-STOP) | `id=0x01, seq=3, mode=1, flags=0x02, pan=1350, tilt=1350` | `0xFA76` | `AA 55 01 03 01 02 46 05 46 05 76 FA` |
| 솔레노이드 단발 (`SINGLE`, `VEL`) | `id=0x01, seq=4, mode=0, flags=0x09, pan=0, tilt=0` | `0x1F57` | `AA 55 01 04 00 09 00 00 00 00 57 1F` |
| 솔레노이드 3점사 (`BURST`, `VEL`) | `id=0x01, seq=5, mode=0, flags=0x19, pan=0, tilt=0` | `0xA36C` | `AA 55 01 05 00 19 00 00 00 00 6C A3` |
| 솔레노이드 연사 (`AUTO`, `VEL`) | `id=0x01, seq=6, mode=0, flags=0x29, pan=0, tilt=0` | `0x7700` | `AA 55 01 06 00 29 00 00 00 00 00 77` |
| 중앙 + 트리거 ON (`single`, `ANGLE`) | `id=0x01, seq=4, mode=1, flags=0x09, pan=1350, tilt=1350` | `0x0FCD` | `AA 55 01 04 01 09 46 05 46 05 CD 0F` |
| 중앙 + 트리거 ON (`burst`, `ANGLE`) | `id=0x01, seq=5, mode=1, flags=0x19, pan=1350, tilt=1350` | `0xB3F6` | `AA 55 01 05 01 19 46 05 46 05 F6 B3` |
| 중앙 + 트리거 ON (`auto`, `ANGLE`) | `id=0x01, seq=6, mode=1, flags=0x29, pan=1350, tilt=1350` | `0x679A` | `AA 55 01 06 01 29 46 05 46 05 9A 67` |
| E-STOP (솔레노이드 강제 OFF) | `id=0x01, seq=7, mode=1, flags=0x02, pan=1350, tilt=1350` | `0x3BB0` | `AA 55 01 07 01 02 46 05 46 05 B0 3B` |
| STM32 상태 응답 (135.0°, `shot_seq=0`) | `id=0x81, ack_seq=1, status=0x00, flags=0x01, cur_pan=1350, cur_tilt=1350` | `0xCC66` | `AA 55 81 01 00 01 46 05 46 05 66 CC` |
| STM32 상태 응답 (통전 중, `shot_seq=3`) | `id=0x81, ack_seq=4, status=0x00, flags=0x39, cur_pan=1350, cur_tilt=1350` | `0xBB02` | `AA 55 81 04 00 39 46 05 46 05 02 BB` |
| STM32 상태 응답 (발사 완료/OFF, `shot_seq=3`) | `id=0x81, ack_seq=4, status=0x00, flags=0x31, cur_pan=1350, cur_tilt=1350` | `0xB92F` | `AA 55 81 04 00 31 46 05 46 05 2F B9` |

---

## 5. 안전 및 타이밍 규약 (Failsafe / Watchdog)

1. **조이스틱 데드존**: Pi/Jetson에서 `|x| < 0.08 → 0.0`, `|y| < 0.08 → 0.0` 처리하여 미세 노이즈 드리프트를 차단합니다. (STM32는 전달받은 값을 그대로 적용)
2. **Jetson 워치독 (Pi 통신 두절)**: 마지막 정상 UDP 패킷 수신 후 **`300 ms` 경과** 시 조이스틱 입력을 `(0.0, 0.0)`으로 강제 전환합니다(`vel` 모드 기준 현재 각도 홀드).
3. **STM32 워치독 (Jetson 통신 두절)**: 마지막 정상 CRC 통과 UART 프레임 수신 후 **`500 ms` 경과** 시 속도를 `0`으로 처리(현재 각도 홀드)하고 `status = 0x03 (WATCHDOG_TIMEOUT)`을 보고합니다.
4. **E-STOP 래칭/해제 규칙**:
    - `ESTOP` 플래그(`true` / `bit1=1`) 수신 시 즉시 동작을 정지하고 E-STOP 상태를 래치합니다. (정책에 따라 PWM 홀드 또는 PWM 해제 선택)
    - 명시적으로 `estop=false` (`bit1=0`) 명령을 수신하고 조이스틱이 중립 근처(`|x|,|y| < 0.08`)일 때 해제합니다.
5. **전원 인가 시(Power-on) 안전 동작**: STM32는 부팅 시 안전한 중앙 각도(`135.0°`, `1500 µs`) 대기 상태를 유지합니다.
6. **하드웨어 보호 (STM32 최종 방어선)**:
    - 모든 명령 각도를 기구 한계각(`PAN_MIN~MAX`, `TILT_MIN~MAX`)으로 클램핑하고, 클램핑 발생 시 `status = 0x02 (CLAMPED)`를 반환합니다.
    - `20 ms` 주기당 최대 각도 변화량(`SLEW_STEP_DEG10`)을 제한하여 급발진 및 순간 과전류를 방지합니다.
7. **솔레노이드 발사 모드 및 안전 규약 (`100 ms ON / 100 ms OFF`, 최대 연속 통전 `300 ms` 제한)**:
    - **단발 (`single`)**: 발사 버튼 `0 → 1` 상승 엣지 1회당 `100 ms ON` → `100 ms OFF` 후 대기 (버튼을 누르고 있어도 1발만 작동)
    - **점사 (`burst`)**: 발사 버튼 `0 → 1` 상승 엣지 1회당 `100 ms ON / 100 ms OFF`를 **정확히 3회** 수행 후 대기 (버튼을 누르고 있어도 3발 후 정지, 뗐다 다시 눌러야 다음 3점사)
    - **연사 (`auto`)**: 발사 버튼을 누르고 있는 동안 `100 ms ON / 100 ms OFF` 반복, **버튼을 떼면 즉시 OFF**. 코일 과열 방지를 위해 연속 최대 **50발(약 10초)** 후 자동 정지(버튼을 뗐다 다시 누르면 재개)
    - **모드 변경 안전 초기화**: 발사 중 모드 변경 시 진행 중이던 펄스를 즉시 OFF하고 상태를 초기화
    - **코일 과열 보호**: 어떤 이유로든 단일 통전이 `SOLENOID_MAX_CONTINUOUS_ON_MS` (`300 ms`) 이상 지속되면 강제 OFF
    - **즉시 차단**: `ESTOP=1`, `ENABLE=0`, 또는 UART 워치독 타임아웃(`500 ms`) 발생 시 진행 중인 점사/연사를 즉시 중단하고 OFF 처리

---

## 6. 담당자별 레퍼런스 코드

### 6.1 Raspberry Pi 4 (기존 GPIO 22/23 버튼: 발사 + 단발/3점사/연사 모드 전환 UDP 송신)

> - **발사 버튼**: 기존 `BCM 22` (물리 핀 15) ↔︎ 스위치 ↔︎ `GND` (내부 풀업)
> - **모드 전환 버튼**: 기존 `BCM 23` (물리 핀 16) ↔︎ 스위치 ↔︎ `GND` (내부 풀업, 누를 때마다 `single` → `burst3` → `auto` 순환)

```python
import json
import socket
import time
from gpiozero import Button  # 라즈베리파이 OS 기본 내장

JETSON_IP = "10.10.16.134"  # 실제 Jetson IP
JETSON_PORT = 5005

FIRE_BTN_PIN = 22  # 기존 발사 버튼 (BCM 22, 물리 15번)
MODE_BTN_PIN = 23  # 기존 모드 전환 버튼 (BCM 23, 물리 16번)

FIRE_MODES = ("single", "burst", "auto")  # 단발 -> 점사(3발) -> 연사
fire_mode_idx = 0

fire_btn = Button(FIRE_BTN_PIN, pull_up=True, bounce_time=0.02)
mode_btn = Button(MODE_BTN_PIN, pull_up=True, bounce_time=0.05)

def on_mode_button_pressed():
    global fire_mode_idx
    fire_mode_idx = (fire_mode_idx + 1) % len(FIRE_MODES)
    print(f"[PI4] Fire mode -> {FIRE_MODES[fire_mode_idx]}")

mode_btn.when_pressed = on_mode_button_pressed

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
seq = 0

def send_control(
    x: float,
    y: float,
    mode: str = "vel",
    center: bool = False,
    estop: bool = False,
    fire: bool = False,
    fire_mode: str = "single",
):
    global seq
    payload = {
        "seq": seq,
        "x": max(-1.0, min(1.0, float(x))),
        "y": max(-1.0, min(1.0, float(y))),
        "mode": mode,
        "center": bool(center),
        "estop": bool(estop),
        "fire": bool(fire),
        "fire_mode": fire_mode,
    }
    sock.sendto(json.dumps(payload).encode("utf-8"), (JETSON_IP, JETSON_PORT))
    seq = (seq + 1) & 0xFFFFFFFF

if __name__ == "__main__":
    print(f"[PI4] Ready. Initial fire_mode={FIRE_MODES[fire_mode_idx]}")
    try:
        while True:
            joy_x, joy_y = 0.0, 0.0  # 기존 조이스틱 입력값으로 대체
            send_control(
                x=joy_x,
                y=joy_y,
                mode="vel",
                center=False,
                estop=False,
                fire=fire_btn.is_pressed,
                fire_mode=FIRE_MODES[fire_mode_idx],
            )
            time.sleep(0.02)  # 50 Hz
    except KeyboardInterrupt:
        send_control(0.0, 0.0, mode="vel", fire=False, fire_mode=FIRE_MODES[fire_mode_idx])
```

### 6.2 Jetson Orin Nano (Python CRC-16 및 12B 패킹/언패킹)

```python
import struct
from typing import Optional, Tuple

SOF = b"\xAA\x55"
MSG_CMD = 0x01
MSG_STAT = 0x81

MODE_VEL = 0x00
MODE_ANGLE = 0x01
MODE_PWM = 0x02

FLAG_ENABLE = 0x01
FLAG_ESTOP = 0x02
FLAG_CENTER = 0x04
FLAG_FIRE = 0x08
FLAG_FIRE_MODE_SHIFT = 4
FLAG_FIRE_MODE_MASK = 0x30

FIRE_MODE_MAP = {"single": 0, "burst": 1, "auto": 2}
FIRE_MODE_REV = {0: "single", 1: "burst", 2: "auto"}

ANGLE_MIN_DEG10 = 0
ANGLE_MAX_DEG10 = 2700
ANGLE_CENTER_DEG10 = 1350

def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc

def build_flags(
    enable: bool = True,
    estop: bool = False,
    center: bool = False,
    fire: bool = False,
    fire_mode: str = "single",
) -> int:
    flags = 0
    if enable:
        flags |= FLAG_ENABLE
    if estop:
        flags |= FLAG_ESTOP
    if center:
        flags |= FLAG_CENTER
    if fire:
        flags |= FLAG_FIRE
    fm = FIRE_MODE_MAP.get(fire_mode, 0)
    flags |= (fm << FLAG_FIRE_MODE_SHIFT) & FLAG_FIRE_MODE_MASK
    return flags

def pack_servo_cmd(seq: int, mode: int, flags: int, pan: int, tilt: int) -> bytes:
    body = struct.pack("<BBBBhh", MSG_CMD, seq & 0xFF, mode & 0xFF, flags & 0xFF, pan, tilt)
    crc = crc16_ccitt(body)
    return SOF + body + struct.pack("<H", crc)

def unpack_servo_stat(frame: bytes) -> Optional[Tuple[int, int, int, int, int]]:
    """Returns (ack_seq, status, flags, cur_pan, cur_tilt) or None if invalid.
    sol_on = bool(flags & FLAG_FIRE)
    shot_seq = (flags >> 4) & 0x0F
    """
    if len(frame) != 12 or frame[:2] != SOF:
        return None
    body = frame[2:10]
    (rx_crc,) = struct.unpack("<H", frame[10:12])
    if crc16_ccitt(body) != rx_crc:
        return None
    msg_id, ack_seq, status, flags, cur_pan, cur_tilt = struct.unpack("<BBBBhh", body)
    if msg_id != MSG_STAT:
        return None
    return ack_seq, status, flags, cur_pan, cur_tilt
```

### 6.3 STM32 (C 구조체, CRC-16, 프레임 검증, 270° PWM 변환)

```c
#include <stdint.h>
#include <stdbool.h>

#define SERVO_SOF0                 0xAAu
#define SERVO_SOF1                 0x55u
#define SERVO_MSG_CMD              0x01u
#define SERVO_MSG_STAT             0x81u

#define SERVO_MODE_VEL             0x00u
#define SERVO_MODE_ANGLE           0x01u
#define SERVO_MODE_PWM             0x02u

#define SERVO_FLAG_ENABLE          0x01u
#define SERVO_FLAG_ESTOP           0x02u
#define SERVO_FLAG_CENTER          0x04u
#define SERVO_FLAG_SOLENOID        0x08u
#define SERVO_FLAG_FIRE            SERVO_FLAG_SOLENOID
#define SERVO_FLAG_FIRE_MODE_SHIFT 4u
#define SERVO_FLAG_FIRE_MODE_MASK  0x30u
#define SERVO_STAT_SHOT_SEQ_SHIFT  4u
#define SERVO_STAT_SHOT_SEQ_MASK   0xF0u

#define SERVO_STAT_OK      0x00u
#define SERVO_STAT_CRC_ERR 0x01u
#define SERVO_STAT_CLAMPED 0x02u
#define SERVO_STAT_TIMEOUT 0x03u
#define SERVO_STAT_ESTOP   0x04u

#define SERVO_MIN_US       500u
#define SERVO_MAX_US       2500u
#define SERVO_MIN_DEG10    0
#define SERVO_MAX_DEG10    2700
#define SERVO_CENTER_DEG10 1350

typedef struct __attribute__((packed)) {
    uint8_t  sof[2];   /* 0xAA, 0x55 */
    uint8_t  msg_id;   /* 0x01: CMD, 0x81: STAT */
    uint8_t  seq;      /* 0..255 (STAT에서는 ack_seq) */
    uint8_t  mode;     /* CMD: 0=vel, 1=angle(0.1deg), 2=pwm(us) | STAT: status */
    uint8_t  flags;    /* CMD: bit0=enable, bit1=estop, bit2=center, bit3=fire, bit4..5=fire_mode | STAT: bit3=sol_on, bit4..7=shot_seq */
    int16_t  pan;      /* Left/Right (STAT에서는 cur_pan) */
    int16_t  tilt;     /* Down/Up (STAT에서는 cur_tilt) */
    uint16_t crc16;    /* CRC-16/CCITT-FALSE over bytes [2..9] */
} ServoFrame_t;

_Static_assert(sizeof(ServoFrame_t) == 12, "ServoFrame_t must be 12 bytes");

uint16_t crc16_ccitt(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFFu;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= ((uint16_t)data[i] << 8);
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x8000u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

bool servo_verify_frame(const uint8_t *raw12, ServoFrame_t *out) {
    if (raw12[0] != SERVO_SOF0 || raw12[1] != SERVO_SOF1) {
        return false;
    }
    uint16_t calc_crc = crc16_ccitt(&raw12[2], 8u);
    uint16_t recv_crc = (uint16_t)raw12[10] | ((uint16_t)raw12[11] << 8);
    if (calc_crc != recv_crc) {
        return false;
    }
    const uint8_t *src = raw12;
    uint8_t *dst = (uint8_t *)out;
    for (uint8_t i = 0; i < 12; i++) {
        dst[i] = src[i];
    }
    return true;
}

uint16_t angle_0p1deg_to_pwm_us(int16_t angle_0p1) {
    if (angle_0p1 <= SERVO_MIN_DEG10) return SERVO_MIN_US;
    if (angle_0p1 >= SERVO_MAX_DEG10) return SERVO_MAX_US;
    /* 0 (0.0°) -> 500 us, 1350 (135.0°) -> 1500 us, 2700 (270.0°) -> 2500 us */
    return (uint16_t)(SERVO_MIN_US + ((uint32_t)angle_0p1 * 2000u + 1350u) / 2700u);
}
```

---

## 7. 단계별 통합 테스트 체크리스트

1. **Jetson UART1 루프백 확인** (J12 Pin 8 ↔︎ Pin 10 점퍼 연결 후)

    ```bash
    python3 -c "import serial, time; s=serial.Serial('/dev/ttyTHS1', 115200, timeout=1); s.write(b'HELLO\n'); time.sleep(0.05); print('RX:', s.readline()); s.close()"
    ```

    - 기대 결과: `RX: b'HELLO\n'`
    - (만약 점퍼 연결 후에도 `RX: b''`라면 `serial@3100000`의 PIO 모드 DT 오버레이 적용 필요)
2. **Pi → Jetson UDP 수신 확인**

    ```bash
    python3 -c "import socket; s=socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(('0.0.0.0', 5005)); print('Listening :5005'); print(s.recvfrom(1024))"
    ```

    - 기대 결과: Pi 송신 JSON 데이터그램 수신
3. **STM32 테스트 벡터 검증 (270° 기준)**
    - §4.4의 4개 테스트 벡터(`AA 55 01 01 01 01 46 05 46 05 47 74` 등)를 STM32에 송신해 CRC 통과 및 `0x81` 상태 응답 확인
    - 임의 1바이트를 변조해 전송 시 `status = 0x01 (CRC_ERR)` 응답 또는 프레임 폐기 확인
4. **서보 방향 및 안전 동작 확인 (저속 테스트)**
    - 서보 혼을 제거하거나 안전한 공간에서 Pan 좌(`-`)/우(`+`), Tilt 하(`-`)/상(`+`) 방향 확인
    - 기구 한계각(`0.0° ~ 270.0°`) 초과 명령 시 클램핑 및 `status = 0x02` 확인
    - Pi 송신 중단 후 `300 ms` 정지, Jetson 송신 중단 후 `500 ms` 홀드(`status = 0x03`) 확인
    - `ESTOP` 전송 시 즉시 정지 및 `status = 0x04` 확인
5. **솔레노이드 발사 모드 (단발 / 3점사 / 연사, 100 ms 간격) 검증**
    - PC 시리얼(`USART3`, 115200)에서 `M` 입력 시 `SOL:MODE=SINGLE` → `BURST3` → `AUTO` 순환 확인, `F` 또는 보드 `B1(PC13)` 입력 시 현재 모드대로 `100 ms ON / 100 ms OFF` 동작 및 `LD3` 점멸 확인
    - UART2(`PD5/PD6`)로 단발(`AA 55 01 04 00 09 00 00 00 00 57 1F`), 3점사(`AA 55 01 05 00 19 00 00 00 00 6C A3`), 연사(`AA 55 01 06 00 29 00 00 00 00 00 77`) 벡터 전송 시 동작 확인
    - Pi4 모드 버튼(`BCM 23`)으로 모드 전환 후 발사 버튼(`BCM 22`) 입력 시 단발(1회)·3점사(3회)·연사(누르는 동안 반복) 및 `ESTOP` 즉시 차단 확인
