# E2E_Refinement_Practice

nuPlan 시뮬레이션으로 자율주행 planner 를 평가하는 실습 저장소.

ML planner 의 출력을 **Open-loop 와 Closed-loop 양쪽으로 채점**하고, 그 궤적을 **MPC 로
후처리**한 효과까지 비교한다. 실습 모델은 **PLUTO** 와 **Diffusion Planner** 두 가지이며
`model_adapter` 를 교체하여 바꾼다.

## 준비

실습 환경 자체(conda 환경 `e2e_refinement`, 패키지, acados)는 **실습 0 이 만든다.**
여기서는 그 노트북을 열기 위한 최소한만 갖춘다.

### 1. miniconda — 이미 `conda` 가 있으면 건너뛴다

실습 환경을 담을 conda 를 설치한다. 설치 후 셸을 다시 열어야 `conda` 명령이 잡힌다.

```bash
curl -fsSL -o /tmp/miniconda.sh \
    https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh
bash /tmp/miniconda.sh -b -p "$HOME/miniconda3" && rm -f /tmp/miniconda.sh
"$HOME/miniconda3/bin/conda" init bash && exec bash
```

### 2. conda 환경 생성과 한글 폰트

실습을 진행할 가상환경을 생성하고, 시각화를 위해 필요한 한글폰트를 설치한다.

```bash
sudo apt install fonts-nanum  # 그래프 라벨이 한글이라, 없으면 빈 네모로 나온다
conda create -n e2e_refinement python=3.9.25 pip==24.0
conda activate e2e_refinement
conda install jupyterlab ipykernel   # 노트북 실행기 + 커널
python -m ipykernel install --user --name e2e_refinement --display-name "E2E Refinement"
```

커널 등록 후 노트북에서 **Kernel > Change Kernel > E2E Refinement** 를 선택한다.

---

## 실습 구성

**[practice/practice0_environment_setting.ipynb](practice/practice0_environment_setting.ipynb) 부터 순서대로** 진행한다.
실행 절차와 설명은 모두 노트북에 기술되어 있으며, 본 문서는 전체 구성만을 제시한다.

| 실습 | 노트북 | 다루는 것 |
|---|---|---|
| 0 | [practice0_environment_setting.ipynb](practice/practice0_environment_setting.ipynb) | conda 환경 생성 · 패키지 · acados · MPC 솔버 빌드 · 데이터 확인 · 스모크 런 2회 |
| 1 | [practice1_nuplan_framework.ipynb](practice/practice1_nuplan_framework.ipynb) | nuPlan 프레임워크 — 시나리오가 어디서 오고, ego 가 어떻게 움직이고, 무엇을 교체할 수 있는가 |
| 2 | [practice2_ml_planner_evaluation.ipynb](practice/practice2_ml_planner_evaluation.ipynb) | ML planner(PLUTO) 장착 · 개루프와 폐루프 평가 · 영상과 지표 |
| 3 | [practice3_ml_planner_refinement.ipynb](practice/practice3_ml_planner_refinement.ipynb) | MPC refinement — Low-Pass Filter · MPC 코드 제작(빈칸 실습) · 후처리 전후 비교 |

실습 1 은 규칙 기반 planner 만을 사용하므로 GPU 와 acados 가 필요하지 않다.
실습 2 는 모델 추론에 GPU 를 쓰지만 acados 는 필요하지 않다. MPC 는 실습 3 에서 도입된다.

---

## 실습 3 — MPC 코드 제작(빈칸) 실습 시 주의사항

실습 3 의 §5·§6 은 [`Trajectory_refinement/refinementMPC/refinement_mpc_solver.py`](Trajectory_refinement/refinementMPC/refinement_mpc_solver.py)
**원본을 직접 수정**하는 빈칸 실습이다. 이 파일에는 빈칸 8곳이 `# TODO` 로 비어 있고,
정답은 같은 디렉토리의
[`refinement_mpc_solver_answer.py`](Trajectory_refinement/refinementMPC/refinement_mpc_solver_answer.py)
에 그대로 들어 있다. 백업 파일은 어디에서도 import 하지 않으므로 실행에 영향을 주지 않는다.

```bash
cd Trajectory_refinement/refinementMPC

diff -u refinement_mpc_solver.py refinement_mpc_solver_answer.py   # 막혔을 때 정답 확인
cp refinement_mpc_solver_answer.py refinement_mpc_solver.py        # 정답으로 되돌리기
```

되돌린 뒤에는 반드시 `bash script/build_mpc.sh` 로 재빌드한다 (아래 ① 참고).

원본을 고치는 방식이라 아래 세 가지를 반드시 지켜야 한다.

### ① 코드를 고쳐도 실제 solve 에는 반영되지 않는다 — `b_acados_generation`

`refinement_mpc_params.yaml` 의 `b_acados_generation` 이 `false` 이므로,
`RefinementMPC.__init__` 은 `CreateModel()` / `SetupOCP()` 를 **호출은 하지만 그 결과를 버리고**
이미 빌드된 `.so` 를 로드만 한다 (`build=False, generate=False`).

| | 수정이 반영되나 |
|---|---|
| §5·§6 의 관찰 셀 (`mpc.model.f_expl_expr`, `mpc.ocp.constraints.lbx` 등) | **반영된다** — 화면 값이 바뀐다 |
| §7 의 `Solve()`, §8 의 폐루프 주행 | **반영되지 않는다** — 옛 `.so` 로 계산된다 |

**"코드는 고쳤고 화면 숫자도 바뀌었는데 궤적만 그대로"** 인 상태가 여기서 나온다.
반영하려면 매번 재빌드해야 한다. 전체 재컴파일에 **약 2 초**밖에 걸리지 않으므로,
빈칸 하나를 채울 때마다 돌리면 된다.

```bash
bash script/build_mpc.sh        # 코드 생성 + 컴파일. 그 후 노트북 커널 재시작
```

`yaml` 을 직접 `true` 로 바꿔서는 안 된다. 시뮬레이션의 병렬 워커들이 `__setstate__` →
`__init__` 경로로 같은 디렉토리에 동시에 코드 생성을 시도한다.
`script/build_mpc.sh` 는 추적 중인 `yaml` 을 `false` 로 둔 채 임시 사본만 `true` 로 바꿔 빌드한다.

### ② 빌드 산출물은 git 으로 복구되지 않는다 — 실습 전 백업

`c_generated_code/` 와 `acados_ocp.json` 은 절대경로가 박혀 있어 `.gitignore` 에 등록되어 있다.
**빌드가 실패하면** `script/build_mpc.sh` 가 기존 `.so` 를 보존하지만, **틀린 식이 컴파일에는
성공한 경우**(부호 오류 등)에는 정상 `.so` 가 그대로 덮어써진다. 실습 시작 전에 한 번 백업한다.

```bash
cp -r Trajectory_refinement/refinementMPC/c_generated_code /tmp/c_generated_code.golden
# 되돌릴 때
rm -rf Trajectory_refinement/refinementMPC/c_generated_code
cp -r /tmp/c_generated_code.golden Trajectory_refinement/refinementMPC/c_generated_code
```

코드 자체를 되돌리는 것은 위의 `refinement_mpc_solver_answer.py` 복사로 한다.
`.so` 백업은 그와 별개로, **빌드가 깨졌을 때 즉시 주행 가능한 상태로 되돌리는** 수단이다.

### ③ 노트북 커널은 수정된 `.py` 를 자동으로 다시 읽지 않는다

`refinement_mpc_solver.py` 를 고쳐도 이미 `import` 한 커널에는 반영되지 않는다.
`script/build_mpc.sh` 는 별도 프로세스라 무관하지만, 노트북에서 `RefinementMPC()` 를
다시 만들 때는 **커널을 재시작**해야 한다.

> 실습 3 §5 에 현재 `.so` 가 소스보다 오래되었는지 검사하는 셀이 있다. ①·③ 을 놓쳤을 때
> 여기서 경고가 뜬다.

### 빈칸 위치

| # | 절 | 대상 | 배우는 것 |
|---|---|---|---|
| 1-① | §5 | `CreateModel` 의 `f_expl` | 운동학 자전거 모델. `ax`·`delta` 를 상태에 둔 이유 |
| 1-② | §5 | comfort 보조식 (`ay`, `yawrate`, `yaw_accel`) | nuPlan 채점 지표를 상태의 함수로 유도하기 |
| 1-③ | §5 | `SetupCostExpressions` 의 커널 | 포화 비용 `(tanh(a·e²+b)+1)/2` 와 이차 비용의 차이 |
| 1-④ | §5 | stage / terminal cost 조립 | 가중치 배분, `Qe_*` 가 0 인 것의 의미 |
| 2-⑤ | §6 | `SetupConstraints` 의 상자 제약 | hard box 제약, `idxsbx`/`idxsbu` 로 일부만 soft 화 |
| 2-⑥ | §6 | `CreateAgentCollisionConstraints` | 왜 거리제곱이 아니라 `sqrt` 인가, 왜 `+eps²` 인가 |
| 2-⑦ | §6 | 차선 경계 제약 | 경계가 "선"이 아니라 상한값 4 개로 들어오는 이유 |
| 2-⑧ | §6 | `SetupNonlinearConstraints` 의 `lh`/`uh` 조립 | 단측 제약, 그리고 전부 soft 로 두는 이유 |

빈칸본은 **채우지 않은 상태에서도 빌드와 주행이 된다.** 대신 궤적이 눈에 띄게 나빠지므로,
채우기 전후를 §7·§8 에서 비교할 수 있다.

`SetupSolverOptions` 는 빈칸이 아니다. 원본 주석에 `qp_solver_iter_max` 30→50→100 튜닝 근거가
수치와 함께 남아 있으므로, 값을 바꿔 가며 (수렴 status · 반복 횟수 · solve 시간 · 궤적 품질) 을
비교하는 실험으로 다룬다.

---

## 디렉토리 구조

```
config/                 실습에 필요한 Hydra기반 Config 모음
  planner/              refinement_planner.yaml + model_adapter/{pluto,diffusion}
  scenario_filter/      practice_scenarios / practice_single_scenario /
                        practice_random_scenarios / test14_hard
data/                   db(로그 3개) / maps / model(체크포인트) / exp(산출물)
nuplan/                 벤더링된 nuPlan devkit — 시뮬레이션 구성 요소의 설정이 여기 있다
src/                    실습 코드
  planners/refinement_planner.py    실습 2·3 의 경로계획 용 Planner
  planners/evaluator/               nuPlan 공식 지표 채점기
  planners/utils/mpc_interface.py   MPC 솔버 호출부
  feature_builders/                 모델 입력 생성 + 렌더러
Trajectory_refinement/  MPC 솔버 (acados 는 실습 0 에서 여기에 설치된다)
diffusion_planner/      Diffusion Planner 모델
practice/               실습 노트북
script/                 환경 구성 · 빌드 · 실행 스크립트
tool/                   일회용 실험 스크립트 (실습에는 사용하지 않는다)
```

데이터는 저장소에 포함되지 않는다. `data/` 하위의 배치와 확인 절차는 실습 0 에서 다룬다.
