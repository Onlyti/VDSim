# VDSim

[English](https://github.com/Onlyti/VDSim/blob/main/README.md) · **한국어**

### `pip install` 한 줄로 쓰는 차량 동역학 플랜트 — Pacejka 타이어, 자전거 모델부터 하드포인트 서스펜션까지 다섯 단계 모델, 그리고 지금 쓰는 제어기가 이미 말하는 명령 인터페이스.

[![PyPI](https://img.shields.io/pypi/v/vdsim.svg)](https://pypi.org/project/vdsim/)
[![build](https://github.com/Onlyti/VDSim/actions/workflows/build.yml/badge.svg)](https://github.com/Onlyti/VDSim/actions/workflows/build.yml)
[![license](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](https://github.com/Onlyti/VDSim/blob/main/LICENSE)
![status](https://img.shields.io/badge/status-pre--release-orange.svg)

![앞 더블위시본·뒤 5링크를 단 VDSim L5 차량이 왼쪽 둔덕을 넘고 차선을 바꾼 뒤 정지함. 카메라는 앞 왼쪽 바퀴 뒤에 있고, 모든 암·타이로드·스프링은 솔버가 매 틱 내는 조인트 위치대로 움직임. 빨강·초록·파랑 화살표는 타이어 좌표계의 타이어 힘 Fx, Fy, Fz](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/assets/readme/hero_l5_suspension.webp)

<sub>실제 L5 실행에서 렌더한 그림입니다. 암·타이로드·코일오버는 VDSim이 매 스텝 돌려주는 하드포인트 위치에 그렸고, 빨강·초록·파랑 화살표는 각 접지점에서 계산한 종·횡·수직 타이어 힘(타이어 좌표계의 Fx, Fy, Fz)입니다. 손으로 넣은 키프레임은 없습니다. 스크립트: [`make_hero_l5.py`](https://github.com/Onlyti/VDSim/blob/main/docs/assets/readme/make_hero_l5.py).</sub>

## 그림 세 장으로 보는 VDSim

**1 · 문자열 하나로 바꾸는 다섯 단계 모델.** 같은 입력으로 자전거 모델, 7자유도 차량, 14자유도
승차감 모델을 돌립니다. 평면 응답은 서로 맞고, 한 단계 올라갈 때마다 아래 단계에 없던 것
(롤, 피치, 승차감, L4의 하드포인트 기구학, L5의 자유 3D 차체)이 더해집니다. 속도는 거의 그대로입니다.

![L1, L2, L3에서 같은 차선 변경: 요레이트와 슬립은 일치하고 롤은 L2부터 나타나며 모두 실시간보다 60배 넘게 빠름](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/assets/readme/fidelity_ladder.png)

**2 · 제어기 수준에 맞춰 연결.** 명령은 바퀴별 토크(토크 벡터링, ESC)부터 페달,
가속도·속도 목표, 속도 + 곡률까지 있습니다. VDSim이 각 명령을 액추에이터까지 내려 주므로 ACC,
Pure Pursuit 추종기, MPC가 같은 차를 그대로 몰 수 있습니다.

![Lc1부터 Lc8까지 제어 사다리, 네 가지 명령 수준의 속도 곡선과 40 m 곡률 명령](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/assets/readme/control_ladder.png)

**3 · 추측 대신 스윕.** 노면 마찰이 다른 차 여덟 대가 같은 운전자로 같은 차선 변경을 합니다.
mu 0.7 이상은 콘 사이에 머물고, 그 아래는 미끄러져 나갑니다. 14자유도 실행 여덟 번이 CPU 코어
하나에서 1초 안에 끝나고, 같은 입력은 같은 바이트를 내므로 스윕이 재현 가능한 실험이 됩니다.
마찰 × 속도 전체 격자(72회, 약 7초)는
[여기](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/assets/readme/sweep_mu_speed.png)에 있습니다.

![mu 0.3부터 1.0까지 차 여덟 대가 같은 pure-pursuit 운전자로 18 m/s 이중 차선 변경을 함. 마찰이 높은 차는 콘 안에 머물고 낮은 차는 미끄러져 나감](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/assets/readme/sweep_bev.gif)

<sub>모든 그림은 실제 VDSim 0.8.3 실행 결과입니다(generic sedan, 1·2는 개루프 입력, 3은 스로틀·브레이크
없이 pure-pursuit 운전자). 스크립트:
[make_readme_figs.py](https://github.com/Onlyti/VDSim/blob/main/docs/assets/readme/make_readme_figs.py),
[make_sweep_bev.py](https://github.com/Onlyti/VDSim/blob/main/docs/assets/readme/make_sweep_bev.py).</sub>

---

## 3D로 보기

휠을 설치하고 내장 브라우저 3D 뷰어를 엽니다(Three.js 동봉, 추가 패키지 없음).

```bash
pip install vdsim
python -m vdsim_livemonitor serve --open        # opens live 3D view at http://127.0.0.1:8790
```

그다음 Python에서 14자유도 차량을 돌립니다. `monitor=True`면 그 탭으로 바로 스트리밍되고, 빼면 SSH·CI에서 약 60배 속도로 헤드리스 실행됩니다.

```python
from vdsim_plant import VDSimPlant

plant = VDSimPlant(level="L3", monitor=True, monitor_pace=1.0)
state = plant.reset([0, 0, 0, 15.0, 0, 0])      # X, Y, yaw, vx, vy, yaw rate

for _ in range(400):                            # 20 s at the default 50 ms step
    steer, fx = my_controller(state)            # <-- your MPC / RL policy / PID
    state = plant.step([steer, fx])             # u = [road-wheel angle rad, total Fx N]

plant.close()
print(state["vx"], state["roll"], state["wheel"][0]["Fz"])
```

한 줄짜리 헤드리스 확인이나 직접 운전하는 화면이 필요하면:

- **헤드리스 빠른 플롯:** `pip install "vdsim[plot]" && vdsim-quickstart` (`run.csv`와 `run.png`를 씀. `.vdtrace`는 `vdsim-render3d`로 3D 재생).
- **대화형 웹 GUI(소스 체크아웃):** `python gui/server.py` — 실시간 3D 힘 벡터, 키보드·스티어링 휠 운전, 하드포인트 편집기.

더 보기: [Experiment API](https://github.com/Onlyti/VDSim/blob/main/docs/EXPERIMENT_API.md) (센서, 도로, 지표) ·
[RL 가이드](https://github.com/Onlyti/VDSim/blob/main/docs/RL_GUIDE.md) · [모든 실행 방식](https://github.com/Onlyti/VDSim/blob/main/docs/RUNNING.md)

---

## VDSim을 쓰는 이유

| | |
|---|---|
| **몇 초 만에 첫 결과** | `pip install vdsim` → 바로 실시간 3D 뷰나 Python 루프. Linux·Windows용 빌드된 휠, Python 3.8–3.12. 라이선스 서버도 컴파일러도 필요 없습니다. |
| **API 하나, 충실도 다섯 단계** | 문자열 하나(`level="L1"` ... `"L5"`)만 바꿔 자전거 모델에서 14자유도 승차감·하드포인트 서스펜션으로 옮겨 갑니다. 바퀴별 토크부터 속도 + 곡률까지의 명령(`CmdL1` ... `CmdL7`)이 같은 세션에 들어가므로 제어기 코드는 바뀌지 않습니다. |
| **표준 타이어 모델에서 나오는 그립 손실** | Pacejka Magic Formula(MF96 / MF2002 `.tir` 파일), LuGre 마찰, 벨트 이완 과도 응답. 타이어 힘 계층은 독립 구현(Chrono Pac02, 같은 `.tir` 파일)과 약 0.8 % 안에서 맞습니다. 제어기가 너무 많이 요구하면 차가 미끄러집니다. |
| **빠르고 결정적** | CPU 코어 하나에서 14자유도 약 60배 실시간(헤드리스). 같은 시드는 같은 바이트를 내므로 1 000회 파라미터 스윕과 RL 학습을 재현할 수 있습니다. |

### 위치

| | 기구학 자전거 모델 | **VDSim** | 상용 차량 동역학 패키지 |
|---|---|---|---|
| 설치 | 30줄 복사 | `pip install vdsim` | 라이선스 + 설치 프로그램 |
| 비용 | 무료 | 무료, Apache-2.0 | 유료 |
| 타이어 포화 / 드리프트 | 없음 | 있음 (Pacejka / LuGre) | 있음 |
| 하중 이동, 롤, 피치 | 없음 | 있음 (L2–L5) | 있음 |
| 서스펜션 하드포인트 | 없음 | 있음 (L4–L5) | 있음 |
| Python 루프 / RL 환경 안에서 실행 | 됨 | 됨 | 제한적 |
| 실차 대비 검증 | — | **아직 없음** ([현황](#검증-현황)) | 있음 |

---

## 충실도 단계 고르기

| 단계 | 모델 | 자유도 | 쓰임 |
|---|---|---|---|
| **L1** | 단일 트랙 자전거 | 5 | 경로 추종, MPC 시제품 |
| **L2** | 7자유도, 바퀴별 Pacejka | 7 | 드리프트, μ-split, 트랙션 / ABS / ESC 로직 |
| **L3** | 14자유도 승차감 | 14 | 하중 이동, 롤·피치, 거친 노면 |
| **L4** | L3 + 서스펜션 하드포인트 | 14 + 기구학 | 캠버 / 토 / 롤 스티어 설계 검토 |
| **L5** | 자유 3D 차체 | 차체 6자유도 + 바퀴 | 점프, 공중 비행, 큰 차체 운동 |

다섯 단계 모두 같은 입력을 받고 같은 상태를 돌려주므로, 코드를 건드리지 않고
L2에서 학습하고 L3에서 시험할 수 있습니다.

---

## 할 수 있는 일

| | |
|---|---|
| ![웹 GUI](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/evidence/review/gui-captures/07-run-sim-t8.png) | ![하드포인트 편집기](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/evidence/review/gui-captures/03-build-l4-hardpoint.png) |
| **실시간으로 운전.** 3D 뷰, 바퀴별 힘과 슬립, 키보드·스티어링 휠 입력을 갖춘 웹 GUI(소스에서 `python gui/server.py`). | **서스펜션 설계.** 하드포인트를 옮기면 캠버·토 곡선이 갱신되고, 그 기하로 차를 돌려 볼 수 있습니다. |
| ![병렬 RL 환경 16개](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/assets/rl/vec_grid_end.png) | ![그립 손실 재생](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/assets/demo_grip_loss_preview.png) |
| **RL 학습.** 벡터화 환경(`VDSimVecEnv`), 프로세스당 16대, 스핀아웃·이탈 시 자동 리셋. [RL 가이드](https://github.com/Onlyti/VDSim/blob/main/docs/RL_GUIDE.md) | **어떤 실행이든 재생.** 모든 실행을 `.vdtrace` 파일 하나로 저장해 나중에 GIF / MP4 / 3D로 렌더합니다. 다시 시뮬레이션할 필요가 없습니다. [트레이스·렌더](https://github.com/Onlyti/VDSim/blob/main/docs/TRACE_AND_RENDER.md) |

그 밖에 충돌 격리·재개를 갖춘 YAML 파라미터 스윕
([캠페인](https://github.com/Onlyti/VDSim/blob/main/docs/design/BATCH_RUNNER.md)), SIL / HIL용 실시간 UDP 런타임,
FMI 2.0 내보내기, CARLA 브리지(VDSim이 섀시를 움직이고 CARLA가 렌더)가 들어 있습니다.

```mermaid
flowchart LR
  C["Your controller<br/>MPC · RL · PID"] -- "u = steer, Fx" --> V["VDSim plant<br/>L1 to L5"]
  V -- "state, wheel forces, sensors" --> C
  V -- "monitor=True" --> M["Live 3D browser<br/>Three.js"]
  V -- ".vdtrace" --> R["Offline render<br/>GIF · MP4 · 3D"]
  V -- "UDP / FMI 2.0" --> H["SIL · HIL · Simulink"]
  V -- "pose" --> K["CARLA<br/>camera · LiDAR"]
```

---

## 검증 현황

VDSim은 **발행 전 연구용 소프트웨어**입니다. 무엇을 확인했고 무엇을 확인하지 않았는지는
모든 주장마다 직접 돌릴 수 있는 시험과 함께 **[docs/VALIDATION.md](https://github.com/Onlyti/VDSim/blob/main/docs/VALIDATION.md)**에 있습니다.

- **확인함:** 해석해, ISO 기동(스텝 조향, 램프 조향, 이중 차선 변경), 단계 사이 일관성,
  Chrono Pac02 대비 타이어 힘.
- **아직 안 함:** 상용 패키지와의 차량 전체 비교, 실차 측정값과의 비교.

---

## 소스에서 설치

C++17 컴파일러, CMake >= 3.16 (검증 프리셋은 >= 3.21), Python >= 3.10.

```bash
cmake -B build -DVDSIM_BUILD_PYTHON=ON
cmake --build build --config Release
cd build && ctest -C Release
```

자세한 내용, Windows 참고 사항, 고정된 검증 프리셋: [docs/RUNNING.md](https://github.com/Onlyti/VDSim/blob/main/docs/RUNNING.md).

## 문서

전체 문서와 이론: **https://onlyti.github.io/VDSim/**

| 주제 | 위치 |
|---|---|
| 실행 방식 (API, 배치, 실시간 UDP, FMI) | [RUNNING.md](https://github.com/Onlyti/VDSim/blob/main/docs/RUNNING.md) |
| 차량, 부품 카탈로그, 타이어·공력 옵션 | [CATALOG_AND_PHYSICS.md](https://github.com/Onlyti/VDSim/blob/main/docs/CATALOG_AND_PHYSICS.md) |
| 트레이스 형식, 렌더러, 3D 재생 | [TRACE_AND_RENDER.md](https://github.com/Onlyti/VDSim/blob/main/docs/TRACE_AND_RENDER.md) |
| 파라미터 스윕 | [BATCH_RUNNER.md](https://github.com/Onlyti/VDSim/blob/main/docs/design/BATCH_RUNNER.md) |
| 검증 범위 | [VALIDATION.md](https://github.com/Onlyti/VDSim/blob/main/docs/VALIDATION.md) |
| 로드맵 | [ROADMAP.md](https://github.com/Onlyti/VDSim/blob/main/docs/ROADMAP.md) |

규약: SI 단위 · 차체 좌표계 ISO 8855 (X 앞, Y 왼쪽, Z 위) · 월드 ENU ·
바퀴 FL 0, FR 1, RL 2, RR 3.

## 개발

VDSim은 사람의 지시 아래 AI 코딩 도구(Claude, Antigravity, Codex 포함)로 개발합니다.
물리 모델, API, 변경 사항은 자동 C++/Python 시험, 해석해 대조, 솔버 간 비교로 거릅니다
([docs/VALIDATION.md](https://github.com/Onlyti/VDSim/blob/main/docs/VALIDATION.md)).

## 라이선스

Apache-2.0. FMI 2.0 헤더는 BSD-2-Clause(Modelica Association)입니다. 서드파티
의존성(Eigen, yaml-cpp, spdlog, GoogleTest)은 각자의 라이선스를 따릅니다.
