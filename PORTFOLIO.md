# SICNav Portfolio
## 보행자 회피 시스템의 계산 비용 분석과 지연 대응

**Focus:** profiling an existing AI–control pipeline, reducing transport overhead, and handling delayed trajectory predictions.

공개 SICNav를 활용한 팀 프로젝트에서 시뮬레이션 실행, 예측·최적화 구조 분석, 계산 비용을 줄이는 실험을 진행했습니다. 이 문서는 프로젝트의 분석·실험 및 연동 작업을 정리한 포트폴리오입니다.

[실행 안내](README.md) · [현재 런타임](experiments/mac_offload/README.md) · [주행 검증](experiments/mac_offload/validation/results/2026-11-22-h4-deadline/README.md) · [전송 지연 비교](experiments/mac_offload/validation/results/2026-11-24-immediate-delivery/README.md)

## 1. 문제와 목표

보행자의 미래 궤적을 예측하고 로봇의 회피 명령을 계산하는 시스템은 모델 추론, 최적화 풀이, 통신과 명령 발행을 거칩니다. 어느 한 단계가 늦어져도 관측에서 제어까지의 응답이 지연됩니다.

목표는 이 흐름을 코드와 로그로 이해하고, 계산 비용과 지연을 줄이는 방법을 검증하는 것이었습니다. 속도와 함께 solver 결과의 수용 여부, 대체행동, 주행 결과를 확인했습니다.

## 2. 시스템 구성

```mermaid
flowchart TD
    A["Ubuntu simulation: robot and pedestrian states"] --> B["State transport and timestamp checks"]
    B --> C["Mac: JMID inference on MPS"]
    C --> D{"Prediction ready within soft wait budget?"}
    D -->|Yes| E["JMID-informed controller path"]
    D -->|No| F["Observation-based ORCA MPC path"]
    E --> G["CPU MPC, candidate selection and recovery"]
    F --> G
    G --> H["Command validation and immediate publication"]
    H --> I["Ubuntu simulation"]
    I --> A
```

- **Ubuntu:** ROS 2 Jazzy, Gazebo Harmonic, 공항·TurtleBot4·보행자 시뮬레이션, 관측 전송과 명령 수신.
- **Mac:** PyTorch MPS 기반 JMID 예측, CPU의 acados 기반 ORCA/KKT MPC.
- **연결:** TCP와 SSH 역방향 터널. 명령의 세션·순서·유효기간·속도 검사와 watchdog.
- **평가 구분:** 아래 GT는 시뮬레이터가 제공한 보행자 상태입니다. LiDAR 인식 정확도나 실물 로봇 성능을 평가한 결과가 아닙니다.

제어 요청의 목표 간격은 시뮬레이션 시간 0.25초입니다. 실제 시계 시간의 고정 4Hz를 뜻하지 않습니다. JMID가 준비돼도 별도 proximity 검사나 후보 선택에 의해 다른 경로가 선택될 수 있습니다.

## 3. 담당 경험과 원본의 구분

이 포트폴리오에서 설명하는 작업 영역은 다음과 같습니다.

- JMID 예측 배열이 MPC 파라미터로 전달되는 경로와 ORCA KKT·SQP·QP 구조 분석.
- Mac–Ubuntu 연동에서 관측 전송·계산·명령 발행 구간의 지연 분석.
- 늦은 예측의 처리, 대체 제어 전환, 실행 로그와 결과의 검토 및 문서화.

SICNav·JMID·ORCA와 기반 solver의 원 알고리즘 및 pretrained 가중치는 기존 공개 프로젝트의 기여입니다. 본 프로젝트는 새로운 예측 모델을 학습한 경험보다 기존 시스템의 분석·연동·실험에 초점을 뒀습니다. 코드 탐색·수정·실험에는 AI 도구를 활용했습니다. 코드의 존재나 커밋 수를 전부 독자 구현한 범위로 해석하지 않습니다.

## 4. 결과 A — 명령 전송과 발행 대기 개선

**문제:** 모델 계산이 끝나도 상태 전송, 결과 전송, 발행 타이밍의 대기가 누적됐습니다.

**변경:** odometry와 새 상태·계산 결과에 맞춰 처리 경로를 깨우고, Ubuntu에서 검증한 명령을 수신 즉시 발행하도록 구성했습니다. 별도의 50ms watchdog과 만료·연결 끊김 검사는 유지했습니다.

| 지표 | 변경 전 | 변경 후 |
|---|---:|---:|
| 관측 callback → 첫 유효 후보 평균 | 221.7ms | 164.8ms |
| 같은 지연의 P95 | 290.6ms | 228.6ms |
| 같은 지연의 최대 | 387.8ms | 365.4ms |
| 명령 수신 → 첫 발행 평균 | 26.46ms | 0.22ms |
| 새 명령 빈도, 시뮬레이션 시간 기준 | 3.41Hz | 3.85Hz |
| 응답 / 수용된 새 명령 | 210 / 203 | 217 / 217 |

**평가 조건:** 보행자 3명, 각 60초의 순차 GT shadow 실행. 로봇은 정지 상태였으며 `/cmd_vel`로 주행시키지 않았습니다. JMID/MPC 모델, H4, SQP4/QP5와 최소 요청 간격은 유지했습니다. 관측·난수·시작 조건·부하는 일치시키지 않았습니다.

관측→명령 평균 지연은 약 **25.7% 감소**했습니다. 다만 최대 지연은 여전히 250ms를 넘습니다. 이 결과는 전송 경로의 진단이며 주행 안전성이나 동일 입력에서의 인과적 개선율을 입증하지 않습니다.

**근거:** [조건과 결과](experiments/mac_offload/validation/results/2026-11-24-immediate-delivery/README.md) · [집계 JSON](experiments/mac_offload/validation/results/2026-11-24-immediate-delivery/summary.json) · [구현 변경 commit](https://github.com/h5JOON2/sicnav-rmf-airport-ubuntu/commit/dc4480b9439119cb7497b6fd940121cfe0ae86ae)

## 5. 결과 B — 지연된 JMID 예측에 대한 대체 경로

**문제:** 초기 추론이나 실행 중 지연이 발생하면 예측을 기다리는 시간이 전체 응답을 늦춥니다.

**변경:**

1. 백그라운드 JMID 추론은 한 번에 하나만 실행합니다.
2. 150ms 소프트 대기 예산을 넘으면 해당 요청은 현재 관측 기반 ORCA MPC 경로로 처리합니다.
3. 이전 추론이 계속 실행 중이면 새 추론을 쌓지 않습니다.
4. 늦은 예측은 폐기하고 새 요청의 예측이 제때 준비되면 JMID 경로로 복귀합니다.

| 90초 GT 주행의 요청 307건 | 기록값 |
|---|---:|
| 요청 왕복시간 중앙값 | 119.8ms |
| P95 | 160.4ms |
| 최대 | 201.7ms |
| 250ms 초과 | 0 / 307 |
| 대기 예산 초과 / 이전 추론 실행 중 | 4 / 3 |
| 제때 준비된 JMID 결과 | 300 |
| 제어기 오류 / 명령 거부 | 0 / 0 |

**평가 조건:** Gazebo GT 보행자 3명, 주행 모드, 실제 시계 90초, MPC/ORCA KKT horizon 4 × 0.25초, SQP4/QP5, JMID MPS와 CPU solver, `-O3 -ffast-math`. 목표 15cm 이내 첫 진입은 시뮬레이션 경과 6.5초였으며, 정착 도착 조건은 부과하지 않았습니다.

예산 초과·진행 중 상태 7건에서 대체 경로로 전환하고 이후 JMID 경로로 복귀한 기록이 있습니다. 해당 경로에는 후보 선택과 회복 제어가 포함될 수 있으며, 307건 모두가 정상 수렴한 MPC 해라는 뜻은 아닙니다. 연결 전환 중 센서 단절 정지 메시지 4건도 기록됐습니다.

150ms는 GPU 작업 취소나 전체 지연의 상한이 아닙니다. 이번 실행에서 250ms 초과가 없었다는 관측이며, 모든 환경에서의 지연 상한·정확한 4Hz 출력·무충돌을 보장하지 않습니다.

**근거:** [검증 보고서](experiments/mac_offload/validation/results/2026-11-22-h4-deadline/README.md) · [307건 TSV](experiments/mac_offload/validation/results/2026-11-22-h4-deadline/deadline_timings.tsv) · [전환 및 시간 집계](experiments/mac_offload/validation/results/2026-11-22-h4-deadline/deadline_summary.json)

## 6. 실패 분석과 학습

- **최적화:** solver 종료 상태, 제약 잔차, 후보 수용, 실제 선택 행동은 서로 다른 정보입니다. 빠른 실패를 정상 풀이의 가속으로 세지 않았습니다.
- **실험 설계:** 서로 다른 horizon·사람 수·빌드 옵션·시뮬레이터의 결과를 하나의 개선율로 합치지 않았습니다.
- **계측:** 평균만으로 예산 충족을 판단하지 않고 P95·최대·초과 횟수도 확인했습니다.

이 경험을 통해 공개 코드의 데이터 흐름을 파악하고, 병목을 구간별로 측정하며, 변경 효과와 평가 한계를 함께 기록하는 방법을 익혔습니다.

## 7. 실행과 후속 과제

실행 환경과 명령은 [루트 README](README.md#사전-준비), [Mac 런타임 설명](experiments/mac_offload/README.md)에 있습니다. 외부 SICNav/Acados 환경, 체크포인트, 프로젝트 패치와 빌드가 필요하며 clone만으로 재현되는 패키지는 아닙니다.

```bash
python3 -m unittest discover -s experiments/mac_offload/tests -v
python3 -m unittest discover -s experiments/mac_offload/controller/tests -v
```

위 명령은 테스트 실행 방법입니다. 과거 검증 기록의 테스트 수는 당시 버전 기준이며 이번 문서 업데이트에서 런타임 테스트를 재실행한 것은 아닙니다.

후속 과제는 동일 관측·예측의 입력 재생 비교, 더 다양한 시나리오의 반복 평가, 장기 실행 안정성 점검입니다. 실물 로봇 검증, LiDAR 주행 평가, 논문 성능의 완전 재현은 완료 성과에 포함하지 않습니다.

## 기반 프로젝트

[SICNav](https://github.com/sepsamavi/safe-interactive-crowdnav) · [Open-RMF](https://github.com/open-rmf/rmf_demos) · [acados](https://github.com/acados/acados)

기반 소스·모델·자산의 라이선스와 기여는 각 원본 및 저장소 NOTICE를 따릅니다. 본 문서는 2026년 12월 7일 기준으로 기존 코드와 실험 기록을 정리했습니다.
