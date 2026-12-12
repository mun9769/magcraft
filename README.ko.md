<p align="center">
  <img src="docs/img/icon.png" width="96" alt="MagCraft 아이콘">
</p>

<h1 align="center">MagCraft</h1>

<p align="center">
  <b>영구자석 모터를 위한 2차원 유한요소 설계 · 파라메트릭 스윕 프로그램</b><br>
  다운로드 → 압축 풀기 → 더블클릭. 설치 프로그램도, 라이선스 서버도, Python·MATLAB도 필요 없습니다.
</p>

<p align="center">
  <a href="https://github.com/mun9769/magcraft/releases/latest"><img alt="Release" src="https://img.shields.io/github/v/release/mun9769/magcraft?label=download&color=2563eb"></a>
  <a href="https://github.com/mun9769/magcraft/actions/workflows/ci.yml"><img alt="CI" src="https://github.com/mun9769/magcraft/actions/workflows/ci.yml/badge.svg"></a>
  <img alt="Platforms" src="https://img.shields.io/badge/platform-Windows%20%7C%20macOS%20%7C%20Linux-555">
  <a href="LICENSE"><img alt="License" src="https://img.shields.io/badge/license-GPL--3.0-555"></a>
</p>

<p align="center">
  <a href="README.md">English</a> · <b>한국어</b>
</p>

![MagCraft: V형 IPM 모터의 자속밀도와 자속선](docs/img/field.png)

치수 몇 개만 넣으면 MagCraft가 모터 단면을 그리고, 메시를 만들고,
dq 전류 격자 × 회전자 위치마다 비선형 정자장 해석을 수행합니다.
결과로 토크·쇄교자속 맵, 토크 리플, 파형, MTPA, 토크-속도 곡선, 동손과 철손을 반영한 효율 맵을 얻습니다.
역기전력, 코깅 토크, Ld/Lq 맵, 자석 감자 검토, 자장 애니메이션도 함께 나옵니다.
모든 계산은 내 컴퓨터에서, 약 13 MB짜리 프로그램 하나로 끝납니다.

---

## 다운로드

| 운영체제 | 파일 | 다음 단계 |
|---|---|---|
| **Windows 10 / 11** (64비트) | [**MagCraft-windows-x64.zip**](https://github.com/mun9769/magcraft/releases/latest/download/MagCraft-windows-x64.zip) | 압축 풀고 `magcraft.exe` 실행 |
| **macOS 11 이상** (Apple Silicon · Intel 모두) | [**MagCraft-macos-universal.zip**](https://github.com/mun9769/magcraft/releases/latest/download/MagCraft-macos-universal.zip) | 압축 풀고 `MagCraft.app`을 응용 프로그램 폴더로 |
| **Linux** (x86-64) | [**MagCraft-linux-x64.tar.gz**](https://github.com/mun9769/magcraft/releases/latest/download/MagCraft-linux-x64.tar.gz) | 압축 풀고 `./magcraft` 실행 |

전체 릴리스 목록: <https://github.com/mun9769/magcraft/releases>

### Windows 사용자

1. **MagCraft-windows-x64.zip**을 받아 원하는 곳(예: 바탕화면)에 압축을 풉니다. 관리자 권한은 필요 없습니다.
2. **`magcraft.exe`**를 더블클릭합니다.
3. 처음 실행할 때 *"Windows의 PC 보호"* 창이 뜰 수 있습니다. 코드 서명이 없는 프로그램이라서 그렇습니다.
   **추가 정보 → 실행**을 누르세요. 한 번만 하면 됩니다.

삭제는 폴더를 지우면 끝입니다. 설정은 `%APPDATA%\MagCraft`에 저장됩니다.

### Mac 사용자

1. **MagCraft-macos-universal.zip**을 받습니다. Safari는 보통 자동으로 압축을 풀고, 아니면 zip을 더블클릭하세요.
2. **MagCraft.app**을 **응용 프로그램(Applications)** 폴더로 끌어다 놓습니다.
3. Apple 공증(notarization)을 받지 않은 앱이라 처음 한 번은 아래 중 하나가 필요합니다.
   - MagCraft.app을 **우클릭(또는 Control+클릭) → 열기 → 열기**
   - 한 번 실행을 시도한 뒤 **시스템 설정 → 개인정보 보호 및 보안**으로 가서 맨 아래 **그래도 열기(Open Anyway)** 클릭
   - 터미널에서:
     ```sh
     xattr -dr com.apple.quarantine /Applications/MagCraft.app
     ```
   그다음부터는 더블클릭으로 바로 열립니다.

같은 파일이 Apple Silicon(M1 ~ M4)과 Intel Mac 양쪽에서 네이티브로 동작합니다.
명령줄 도구 `magcraft-cli`도 같은 zip 안에 들어 있습니다.

### Linux 사용자

```sh
tar xzf MagCraft-linux-x64.tar.gz
cd MagCraft-linux-x64
./magcraft
```

X11 또는 Wayland 데스크톱과 OpenGL이 필요합니다(일반적인 데스크톱이면 이미 있습니다).

### 소스에서 직접 빌드

[Rust](https://rustup.rs)를 설치한 뒤:

```sh
git clone https://github.com/mun9769/magcraft
cd magcraft
cargo run --release -p magcraft-app      # 데스크톱 앱
cargo run --release -p magcraft-cli      # 명령줄
```

---

## 2분 만에 써 보기

1. MagCraft를 실행하고 시작 화면에서 **Example: V-shape IPM**을 누릅니다.
2. **Run sweep**(또는 **F5**)을 누릅니다. 전류 81점 × 회전자 위치 31개가 몇 초 안에 풀립니다.
3. **Results**에서 **Maps**, **No-load**, **Waveforms**, **Torque-speed**, **Field** 탭을 차례로 봅니다.
4. **Rotor**에서 자석 폭 같은 치수를 바꾸고 다시 돌려 보세요. 모든 실행 결과가 남아 있어서 서로 바꿔 가며 볼 수 있습니다.

---

## 주요 기능

### 치수로 모터 모델링

고정자·회전자·권선을 단위와 설명이 붙은 치수로 입력합니다. 회전자는 **V형 매입형(IPM)**과
**표면부착형(SPM)** 두 종류입니다. 입력하는 즉시 단면이 다시 그려지고, 형상 검사가
*"인접 극의 포켓이 겹침"*처럼 무엇이 잘못됐는지 알려 줍니다.

![Machine 화면: 전체 단면, 핵심 수치, 속성 패널](docs/img/machine.png)

| 회전자 (IPM) | 표면부착형 예제 (10극 12슬롯) |
|---|---|
| ![Rotor 화면](docs/img/rotor.png) | ![SPM 예제](docs/img/spm-machine.png) |

### 권선

극수·슬롯수·코일 피치로 권선 배치를 자동 생성합니다(2층 분포권, 집중권 모두 지원).
슬롯 배치표, 권선계수, 직렬 턴수, 해석에 쓰인 대칭(주기/반주기 섹터)을 보여 줍니다.

![Winding 화면](docs/img/winding.png)

### 재료

무방향성 전기강판, CoFe, NdFeB 등급별, 본드 NdFeB, 페라이트, 구리, 공기를 기본 제공합니다.
강판은 B-H 점(텍스트로 편집), 밀도, 철손 계수를 넣어서, 자석은 Br·μr·Hcj와 각각의 온도계수를 넣어서 직접 추가할 수 있습니다.
B-H 곡선은 로그 축으로 그려집니다.

![Materials 화면](docs/img/materials.png)

### 메시

자체 메셔를 내장했습니다. 공극에서는 촘촘하고 멀어질수록 굵어지는 메시를 만듭니다.
최소 대칭 섹터만 해석하고, 회전자는 공극 슬라이딩 경계를 따라 돌아갑니다.

![Mesh 화면](docs/img/mesh.png)

### 파라메트릭 스윕

- **Id / Iq** 또는 **전류 / 위상각** 전류 격자
- 전기각 한 주기 동안의 회전자 위치
- **철손**(기본으로 켜짐): 각 전류점을 전기각 한 주기 전체에 대해서도 풉니다.
- 선택 사항인 **설계 변수**: 자석 폭, V 각도, 공극 등 아무 치수나 여러 값으로 바꿔 가며 스윕 전체를 반복합니다.
- 작업 스레드 수 지정, 기본값은 **낮은 프로세스 우선순위**(긴 스윕 중에도 컴퓨터를 계속 쓸 수 있음)

![Sweep 화면: dq 평면의 운전점과 전류 제한](docs/img/sweep.png)

### 결과

| | |
|---|---|
| **Maps**: dq 평면의 토크·리플·λd·λq·겉보기 Ld/Lq·철손(속도 지정)·자석 여유 맵. 등고선, MTPA 선, 전류 제한 원이 함께 표시되고 클릭으로 점을 고릅니다. | ![Maps](docs/img/maps.png) |
| **No-load**: 자석 쇄교자속, 역기전력 파형과 고조파(THD), 코깅 토크, 공극 자속밀도 분포 | ![No-load](docs/img/no-load.png) |
| **Waveforms**: 회전자 위치에 따른 토크(평균·리플), abc 또는 dq 쇄교자속 | ![Waveforms](docs/img/waveforms.png) |
| **Torque-speed**: 기저 속도까지 MTPA, 그 위로는 전압 타원 안에서 약계자 운전. 출력 곡선과 효율 맵(동손 + 철손)을 함께 보여 줍니다. | ![Torque-speed](docs/img/torque-speed.png) |
| **Drive simulation**: 모터를 전원·제어기·부하에 연결한 시간 영역 해석. 기동, 인버터 리플, 속도 제어, 고조파를 봅니다. [아래에 단계별 설명](#구동-시뮬레이션-시스템-수준-시간-영역)이 있습니다. | ![Drive simulation](docs/img/simulation.png) |
| **Field**: 전체 모터의 \|B\| 색상과 자속선, 회전자 위치에 따른 애니메이션. **Magnets**를 고르면 자석 요소마다 knee까지의 여유를 색으로 보여 주고, 빨간색은 감자 위험입니다. | ![Field](docs/img/field.png) |
| **Compare**: 설계안별 비교(전류 제한 내 최대 토크, 리플, 코깅, 역기전력, 자석 여유) | ![Compare](docs/img/compare.png) |
| **Table**: 풀린 모든 운전점과 Ld·Lq, 클릭 한 번으로 CSV 복사 | ![Table](docs/img/table.png) |

**Machine constants** 패널에는 λpm, 역기전력 상수, 코깅, 상저항, Ld/Lq, 돌극비, 특성 전류, knee 자계,
철심 질량이 나옵니다. **Copy MATLAB tables**는 자속 맵 룩업 테이블(Ψd, Ψq, 토크, Ld, Lq, 철손 계수)을
MATLAB / Octave 스크립트로 복사해 줘서 구동·시스템 모델에 바로 쓸 수 있습니다.

| Ld 맵 | 최대 토크점의 자석 여유 |
|---|---|
| ![Ld 맵](docs/img/maps-ld.png) | ![감자 검토](docs/img/demag.png) |

### 구동 시뮬레이션 (시스템 수준, 시간 영역)

결과의 **Drive simulation** 탭은 모터를 전원·제어기·부하에 연결해 시간에 따라 풉니다.
정적인 맵으로는 알 수 없는 질문에 답해 줍니다. 얼마나 빨리 기동하는지, 전류 제어기가 전류를 잘 잡는지,
인버터가 리플을 얼마나 더하는지, 속도 루프가 오버슈트하는지 같은 것들입니다.
모터 모델은 그 실행의 자속 맵 그대로입니다(d-q 전류에 대한 쇄교자속과 토크).
회로 시뮬레이터가 유한요소 해의 등가회로 모델을 연성 해석하는 방식과 같습니다.
따로 준비할 것은 없습니다. 스윕이 끝나 있으면 탭이 바로 동작합니다.

#### 첫 실행: 부하를 달고 기동 (1분)

1. 스윕을 실행한 뒤(또는 **V-shape IPM** 예제를 열고 **Run sweep**) **Results → Drive simulation**을 엽니다.
   저장된 설정으로 첫 시뮬레이션이 자동으로 한 번 실행됩니다.
2. 왼쪽 **Drive and load**에서 다음처럼 설정합니다.

   | 설정 | 값 | 뜻 |
   |---|---|---|
   | Supply | *Ideal current sources* | 상전류가 지령을 정확히 따라갑니다. 기계 쪽 거동을 가장 빨리 볼 수 있습니다 |
   | Current | 100 A pk | 상전류 최대값 |
   | Advance angle | 115° | 전류가 회전자 d축보다 앞선 각도. 90°가 q축입니다. **MTPA**를 누르면 이 전류에서 토크가 최대인 각도를 넣어 줍니다 |
   | Speed | *From the load* | 속도가 토크·부하·관성으로 정해집니다. *Constant*는 속도를 고정합니다 |
   | Inertia | 0.02 kg·m² | 회전자와 부하의 관성 |
   | Load: per speed | 0.3 N·m·s | 부하 토크 = 일정값 + 이 값 × 속도(rad/s) + 다음 값 × 속도² |
   | Stop time / Time step | 400 ms / 100 µs | 아래 줄에 스텝 수가 표시됩니다 |

3. **Run simulation**을 누릅니다. 수 밀리초면 끝납니다.

![이상 전류원 기동: 속도, 토크와 부하, 상전류, 고조파](docs/img/sim-run-up.png)

화면 읽는 법:

- **타일**: 마지막 전기 주기에서의 최종 속도, 토크, 상전류 rms, 효율입니다.
  그 아래 태그에 토크 리플, 출력, 동손, 선간 전압이 나옵니다.
- **Speed**와 **Torque**: 여기서는 전류가 일정하므로 모터 토크(주황)도 일정합니다. 부하(파랑)는 속도와 함께
  커지다가 둘이 만나는데, 그 지점이 정상 속도입니다.
- **Waveforms**: 마지막 전기 주기 세 개를 보여 주며 열립니다. 끌어서 이동, 스크롤로 확대, 더블클릭으로 원래대로.
  **Phase currents**(a상 지령 포함), **d / q**, **Line voltage**를 바꿔 볼 수 있습니다.
- **Harmonics**: 마지막 주기의 상전류 또는 선간 전압 스펙트럼(기본파 대비 %)과 THD입니다.
- **Export CSV**는 모든 곡선과 스펙트럼을 그 실행 폴더에 저장합니다.

#### 히스테리시스 밴드 전류 제어 인버터

**Supply**를 *Inverter, hysteresis band*로 바꾸고 **Band width** 5 A, **Speed** *Constant* 1500 rpm,
그리고 짧은 시간 간격(stop 40 ms, step 2 µs)을 넣습니다. 이제 인버터의 각 레그는 상전류가 지령 주위의
밴드를 벗어날 때마다 +Vdc/2와 -Vdc/2 사이를 스위칭합니다.

![히스테리시스 밴드 인버터: 밴드 안의 전류](docs/img/sim-hysteresis.png)

전류가 지령 주위에서 지그재그로 움직이고, 토크에도 같은 리플이 실립니다(여기서는 4.7 N·m).
아래 두 카드를 **Line voltage**로 바꾸면 인버터가 모터에 거는 전압을 볼 수 있습니다.
±Vdc 펄스, 기본파 155 V rms, 그리고 밴드가 스스로 정하는 9.3 kHz의 스위칭 주파수입니다.

![히스테리시스 인버터의 선간 전압과 스펙트럼](docs/img/sim-hysteresis-voltage.png)

밴드를 좁히면 리플이 줄고 스위칭이 늘며, 넓히면 그 반대입니다. 2 A와 10 A로 바꿔 보세요.
**DC link voltage**의 0은 "Drive limits 페이지의 전압을 쓴다"는 뜻입니다.

#### 속도 제어기가 있는 PWM 인버터

**Supply**를 *Inverter, PWM + PI current*, **Speed**를 *From the load*로 두고
**PI controller sets the current**를 체크한 뒤 **Speed reference**에 2000 rpm을 넣습니다.
이제 **Current limit**(120 A)는 제어기가 요구할 수 있는 최대 전류입니다.
부하 스텝을 보려면 **Load: constant** 15 N·m, **Constant load from** 0.3 s를 넣습니다. Stop 500 ms, step 5 µs.

![PI 속도 제어 PWM 인버터: 기동, 오버슈트, 부하 스텝](docs/img/simulation.png)

모터가 전류 한계에서 가속하고, 목표 속도를 조금 넘었다가 안정되며, 0.3초에 추가 부하가 걸리면 속도가 내려갔다가
제어기가 토크를 올려 회복합니다. **d / q** 보기에서는 제어기의 전류 지령(점선)과 이를 따라가는 d, q 전류를 볼 수 있습니다.

![d-q 전류와 전류 지령](docs/img/sim-speed-control-dq.png)

튜닝: **Kp**를 키우면 반응이 빨라지고, **Ki**를 키우면 남은 오차가 빨리 없어지지만 오버슈트가 커집니다.
**Current loop bandwidth**는 PI 전류 제어기를 정합니다(Kp = 대역폭 × L, Ki = 대역폭 × R).
캐리어 주파수보다 몇 배 낮게 두세요.

#### 알아 둘 점

- **시간 간격.** 이상 전류원은 100 µs면 충분합니다. 스위칭 인버터는 스위칭 주기보다 훨씬 짧은 2~5 µs가 필요합니다.
  간격이 길면 PWM 인버터는 평균 모델로 계산되고(리플 없음) 안내가 표시됩니다. 히스테리시스 인버터는 한 스텝 안에
  전류가 밴드를 벗어날 수 있으면 경고합니다. 이상 전류원으로 먼저 맞춘 뒤 인버터로 바꾸세요.
- **고조파**는 최종 속도에서 전기 주기 하나 이상이 필요합니다. 부족하면 카드에 안내가 나옵니다.
- **모델 범위.** 맵은 회전자 위치에 대해 평균한 값이라 슬롯 리플과 코깅은 이 파형에 없습니다
  (**Waveforms**, **No-load** 탭 참고). 효율은 동손만 반영합니다.
- 스윕 범위를 넘는 전류는 일정한 인덕턴스로 연장해 계산하고 안내를 표시합니다. 포화까지 반영하려면 전류 범위를 넓혀 스윕하세요.
- 설정은 프로젝트 파일에 저장되며, 창 없이도 같은 계산을 할 수 있습니다:
  `magcraft-cli simulate <결과 폴더> supply=pwm ref=2000 ...` (**명령줄** 참고).

### 구동 조건

DC 링크 전압, 전류 제한, 최고 속도, 상저항(0으로 두면 권선에서 자동 추정)을 입력합니다.
재해석 없이 마지막 스윕 결과로 토크-속도 곡선이 바로 갱신됩니다.

![Drive 화면](docs/img/drive.png)

### 세 가지 스타일

**Clean**(밝은 테마), **Ocean**(밝은 작업 영역 + 어두운 사이드바), **Graphite**(짙은 회색)를
오른쪽 위에서 바꿀 수 있습니다.

| Ocean | Graphite |
|---|---|
| ![Ocean 스타일](docs/img/ocean-maps.png) | ![Graphite 스타일](docs/img/graphite-field.png) |

### 명령줄

같은 솔버를 창 없이 쓸 수 있습니다. 스크립트, 서버, 밤샘 스윕에 알맞습니다.

```sh
magcraft-cli example ipm motor.magcraft.json      # 예제 프로젝트 생성
magcraft-cli check   motor.magcraft.json          # 형상 검사
magcraft-cli run     motor.magcraft.json --threads 8
magcraft-cli point   motor.magcraft.json -60 80   # 운전점 하나만 해석
magcraft-cli drive   motor_results/20261209_101500 # 끝난 실행의 토크-속도
magcraft-cli simulate motor_results/20261209_101500 supply=pwm ref=2000 J=0.02 k=0.2 ipk=120 advance=115 stop=0.4 step=5e-6
                                                 # 시간 영역 구동 시뮬레이션: PWM 인버터, PI 속도 제어
```

---

## 파일 구조

- **프로젝트**는 사람이 읽을 수 있는 JSON 파일 하나(`*.magcraft.json`)입니다. 형상, 재료, 스윕, 구동 조건이 모두 들어 있습니다.
- **실행 결과**는 프로젝트 옆 폴더(`<프로젝트>_results/<YYYYMMDD_HHMMSS>/`)에
  `results.json`, `summary.csv`, `waveforms.csv`, `lut.m`, `log.txt`로 저장됩니다. CSV는 Excel, MATLAB, Python에서 바로 열립니다.
  `lut.m`은 룩업 테이블을 담은 MATLAB / Octave 스크립트입니다.

## 해석 방법

공개된 교과서 이론만으로 작성했고, 상용 소프트웨어의 데이터·파일 형식·코드는 전혀 쓰지 않았습니다.

- 자기 벡터 포텐셜 A<sub>z</sub> 기반 2차원 정자장, 1차 삼각형 요소,
  등가 자화로 표현한 영구자석, `curl(ν curl A) = J + curl(ν B_r)`
- 비선형 철심은 자기 에너지에 대한 Newton–Raphson 해법(정확한 대칭 야코비안, line search),
  단조 PCHIP B-H 보간
- 희소 Cholesky 분해([faer](https://github.com/sarah-quinones/faer-rs))
- 주기/반주기 섹터 경계, 공극 회전자-고정자 슬라이딩 경계
- 토크는 공극 띠에 대한 Arkkio 방법, 쇄교자속은 코일변의 A 평균으로 계산
- 메셔는 반경 방향 크기 함수와 스무딩을 쓴 구속 들로네 삼각분할([spade](https://github.com/Stoeoef/spade))
- 무부하: 전기각 한 주기 동안 전류 0으로 해석. 역기전력은 쇄교자속의 푸리에 급수로 미분하고,
  코깅 토크와 공극 반경 방향 자속밀도를 함께 계산
- 철손: Bertotti 분리식 `p = kh f B² + kc (f B)² + ke (f B)^1.5` (W/kg)을 철심 요소마다 두 자속밀도 성분의
  모든 고조파에 적용한 뒤 임의의 속도로 환산
- 감자: 자화 방향 자계를 0.9 Hcj(T)의 knee와 비교
- 겉보기 인덕턴스 `Ld = (λd − λpm) / id`, `Lq = λq / iq`
- 구동 해석: MTPA, 전압 타원 약계자 포락선, 동손 + 철손 기준 효율
  (자석 와전류손, AC 동손, 기계손은 포함하지 않음)

설계 검토와 교육용 도구입니다. 중요한 결과는 측정값이나 다른 소프트웨어와 비교해 확인하세요.

## 폴더 구성

```
crates/magcraft-core   형상, 메셔, FEM 솔버, 스윕, 결과 (GUI 없음)
crates/magcraft-cli    명령줄 프로그램
crates/magcraft-app    데스크톱 앱 (egui)
examples/              예제 프로젝트
packaging/             아이콘, macOS Info.plist
```

## 라이선스

GPL-3.0-or-later. [LICENSE](LICENSE)를 보세요.
앱에 [Inter](https://rsms.me/inter/) 글꼴이 포함되어 있습니다(SIL Open Font License, `assets/fonts/OFL-Inter.txt`).
