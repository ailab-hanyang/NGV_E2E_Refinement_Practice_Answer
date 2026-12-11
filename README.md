<table>
  <tr>
    <td align="center" width="50%"><img src="practice/assets/ailab_logo.png" alt="AI:LAB Automotive Intelligence" height="90"></td>
    <td align="center" width="50%"><img src="practice/assets/ngv_logo.png" alt="Hyundai NGV" height="140"></td>
  </tr>
</table>

# NGV E2E Refinement Practice — 정답

학습 기반(ML) 자율주행 planner 가 만든 궤적을 **평가하고, 다듬어 보는** 실습의 정답 저장소입니다.
실습 저장소와 코드가 같고, 여기에 빈칸의 정답과 해설이 더해져 있습니다. 정답 파일이 어디에
있는지는 아래 [정답은 어디에 있나요](#정답은-어디에-있나요) 에 정리해 두었습니다.

ML planner 는 사람이 운전한 주행 로그를 흉내 내도록 학습됩니다. 그래서 계획한 궤적을 로그와
비교하는 방식(**Open-loop** 평가)으로는 점수가 잘 나오더라도, 그 궤적대로 실제로 달려 보면
(**Closed-loop** 평가) 다른 차와 부딪히거나 차선을 벗어나는 일이 생깁니다. 이 실습에서는 nuPlan
시뮬레이터 위에서 이 차이를 직접 확인하고, ML 궤적을 필터와 MPC 로 후처리하면 문제가 얼마나
줄어드는지 비교해 봅니다.

실습에 쓰는 모델은 **PLUTO** 와 **Diffusion Planner** 두 가지입니다. 설정에서 `model_adapter` 만
바꾸면 모델을 교체할 수 있습니다.

## 무엇을 배우나요

1. ML planner 를 검증하는 nuPlan 프레임워크를 이해하고, Open-loop 와 Closed-loop 평가를 직접 해
   봅니다. — 실습 1·2
2. Closed-loop 주행에서 ML 궤적에 후처리가 왜 필요한지 확인하고, 필터와 MPC 로 직접 구현해
   봅니다. — 실습 3
3. 주행 로그로 만든 자율주행 학습 데이터의 라벨에 숨은 과속 · 승차감 · 신호 인과성 문제를 찾고,
   cleaning MPC 로 고친 데이터를 만들어 봅니다. — 실습 4

## 실습 흐름

실습은 0 번부터 순서대로 진행합니다. 자세한 설명과 실행 방법은 모두 노트북 안에 있으니, 이
문서는 전체 흐름을 잡는 지도로 쓰면 됩니다.

| 실습 | 노트북 | 무엇을 하나요 |
|---|---|---|
| 0 | [환경 구성](practice/practice0_environment_setting.ipynb) | conda 환경 · 패키지 · acados · MPC 솔버를 설치하고, 데이터 배치와 짧은 시험 주행 2 회로 환경을 확인합니다 |
| 1 | [nuPlan 프레임워크](practice/practice1_nuplan_framework.ipynb) | 시나리오가 어디서 오고, 자차가 어떻게 움직이며, 무엇을 바꿔 끼울 수 있는지 살펴봅니다 |
| 2 | [ML planner 평가](practice/practice2_ml_planner_evaluation.ipynb) | PLUTO 와 Diffusion Planner 를 붙여 Open-loop · Closed-loop 로 평가하고, 영상과 지표로 결과를 읽습니다 |
| 3 | [ML 궤적 후처리](practice/practice3_ml_planner_refinement.ipynb) | 평활화 필터와 MPC 로 ML 궤적을 다듬습니다. MPC 코드는 빈칸을 직접 채워 완성하고, 후처리 전후를 비교합니다 |
| 4 | [데이터 클리닝](practice/practice4_data_cleaning.ipynb) | 로그 기반 자율주행 데이터의 라벨에 숨은 문제(과속 · 승차감 · 신호 인과성)를 찾고, SpeedMPC 와 SmoothingMPC 의 전처리 · 최적화 · 후처리를 코드로 따라가며 고친 뒤 원본과 분포를 비교합니다 |

실습마다 필요한 환경이 조금씩 다릅니다. 실습 1 은 규칙 기반 planner 만 쓰므로 GPU 와 acados
없이도 돌아갑니다. 실습 2 부터는 모델 추론에 GPU 를 쓰고, acados 는 MPC 가 처음 등장하는 실습 3
에서야 필요합니다. 실습 4 는 같은 acados 로 cleaning MPC 를 따로 빌드합니다
(`bash script/build_cleaning_mpc.sh`, 노트북 §0 이 없으면 알아서 실행합니다).

## 정답은 어디에 있나요

실습 1·2 는 노트북 셀 안에 빈칸이 있고, 실습 3 은 MPC 소스 코드 자체에 빈칸이 있습니다. 그래서
정답이 놓인 곳도 조금 다릅니다.

| 실습 | 빈칸 위치 | 정답 | 해설 |
|---|---|---|---|
| 0 | 빈칸 없음 | [`practice0_ans.ipynb`](practice/practice0_ans.ipynb) | — |
| 1 | 노트북 코드 셀 | [`practice1_ans.ipynb`](practice/practice1_ans.ipynb) | [`BLANKS.md`](practice/BLANKS.md) |
| 2 | 노트북 코드 셀 | [`practice2_ml_planner_evaluation_ans.ipynb`](practice/practice2_ml_planner_evaluation_ans.ipynb) | [`BLANKS.md`](practice/BLANKS.md) |
| 3 | [`refinement_mpc_solver.py`](src/lib/trajectory_refinement/refinementMPC/refinement_mpc_solver.py) | [`refinement_mpc_solver_answer.py`](src/lib/trajectory_refinement/refinementMPC/refinement_mpc_solver_answer.py) | [`practice3_ml_planner_refinement_ans.ipynb`](practice/practice3_ml_planner_refinement_ans.ipynb) §5·§6 |

실습 3 은 소스 파일을 직접 고치는 방식이라 주의할 점이 있습니다. 아래
[실습 3 빈칸을 채울 때 주의할 점](#실습-3-빈칸을-채울-때-주의할-점) 을 먼저 읽어 주세요.

## 시작하기 전에

실습 환경(conda 환경 `e2e_refinement`, 파이썬 패키지, acados)은 **실습 0 노트북이 직접
만듭니다.** 여기서는 그 노트북을 열 수 있을 만큼만 준비하면 됩니다.

### 1. 기본 패키지

git 과 curl 이 없다면 먼저 설치합니다.

```bash
sudo apt update
sudo apt install git curl
```

### 2. miniconda — 이미 `conda` 가 있다면 건너뛰세요

실습 환경을 담을 conda 를 설치합니다. 마지막 줄이 셸을 다시 열어 주므로, 이후부터 `conda` 명령을
쓸 수 있습니다.

```bash
curl -fsSL -o /tmp/miniconda.sh \
    https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh
bash /tmp/miniconda.sh -b -p "$HOME/miniconda3" && rm -f /tmp/miniconda.sh
"$HOME/miniconda3/bin/conda" init bash && exec bash
```

### 3. 가상환경과 한글 폰트

실습용 가상환경을 만들고 Jupyter 커널로 등록합니다. 그래프 라벨이 한글이라, 한글 폰트가 없으면
글자가 빈 네모(□)로 나오니 폰트도 함께 설치합니다.

```bash
sudo apt install fonts-nanum
conda create -n e2e_refinement python=3.9.25 pip==24.0
conda activate e2e_refinement
conda install jupyterlab ipykernel
python -m ipykernel install --user --name e2e_refinement --display-name "E2E Refinement"
```

노트북을 연 뒤 **Kernel > Change Kernel > E2E Refinement** 를 선택하면 이 환경에서 실행됩니다.

### 4. 주행 로그와 모델 가중치 받기

시뮬레이션에 쓰는 주행 로그, 지도, 모델 체크포인트는 용량이 커서 저장소에 넣지 않았습니다.
아래 Google Drive 에서 `data.zip` 을 받아 저장소 루트에 압축을 풉니다.

- 링크: [Google Drive](https://drive.google.com/drive/folders/1hs00MrH0mUzjIZvrRQfZwG0VNuaWofE9?usp=sharing)
- 압축을 풀면 `data/db`, `data/maps`, `data/model`, `data/exp` 네 폴더가 생깁니다.
- 저장소의 `data/` 폴더(빈 폴더만 있습니다)는 지우고, 받은 `data/` 폴더로 바꿉니다.
- 제자리에 잘 놓였는지는 실습 0 의 "7. 데이터 배치 확인" 단계에서 확인합니다.

여기까지 마쳤다면 [실습 0](practice/practice0_environment_setting.ipynb) 노트북을 열고 시작하세요.

## 실습 3 빈칸을 채울 때 주의할 점

실습 3 의 §5·§6 에서는
[`refinement_mpc_solver.py`](src/lib/trajectory_refinement/refinementMPC/refinement_mpc_solver.py) 의
**원본 파일을 직접 고쳐서** MPC 를 완성합니다. 이 파일에는 `# TODO` 로 비워 둔 빈칸이 8 곳 있고,
정답은 같은 폴더의
[`refinement_mpc_solver_answer.py`](src/lib/trajectory_refinement/refinementMPC/refinement_mpc_solver_answer.py)
에 그대로 들어 있습니다. 정답 파일은 어디에서도 import 하지 않으므로 실행에는 영향을 주지 않습니다.

막혔을 때는 정답과 비교해 보고, 처음부터 다시 하고 싶으면 정답으로 되돌리면 됩니다.

```bash
cd src/lib/trajectory_refinement/refinementMPC

diff -u refinement_mpc_solver.py refinement_mpc_solver_answer.py   # 막혔을 때 정답과 비교
cp refinement_mpc_solver_answer.py refinement_mpc_solver.py        # 정답으로 되돌리기
```

되돌린 뒤에는 꼭 `bash script/build_mpc.sh` 로 다시 빌드하세요. 이유는 바로 아래 ① 에 있습니다.

원본을 직접 고치는 방식이라, 다음 세 가지를 알고 시작하면 헤매는 시간을 크게 줄일 수 있습니다.

### ① 코드를 고쳐도 실제 계산은 다시 빌드해야 바뀝니다

`refinement_mpc_params.yaml` 의 `b_acados_generation` 은 `false` 로 되어 있습니다. 그래서
`RefinementMPC.__init__` 은 `CreateModel()` 과 `SetupOCP()` 를 **호출은 하지만 그 결과를 쓰지
않고**, 이미 빌드해 둔 `.so` 를 불러와 씁니다(`build=False, generate=False`). 그 결과 고친 내용이
반영되는 곳과 그렇지 않은 곳이 갈립니다.

| 어디서 보나요 | 고친 내용이 반영되나요 |
|---|---|
| §5·§6 의 관찰 셀 (`mpc.model.f_expl_expr`, `mpc.ocp.constraints.lbx` 등) | **반영됩니다** — 화면의 값이 바뀝니다 |
| §7 의 `Solve()`, §8 의 Closed-loop 주행 | **반영되지 않습니다** — 예전 `.so` 로 계산합니다 |

"코드도 고쳤고 화면 숫자도 바뀌었는데 궤적만 그대로"인 상황이 바로 여기서 생깁니다. 다시 빌드하는
데는 **2 초 정도**밖에 걸리지 않으니, 빈칸 하나를 채울 때마다 빌드해도 괜찮습니다.

```bash
bash script/build_mpc.sh        # 코드 생성 + 컴파일. 끝나면 노트북 커널을 재시작합니다
```

yaml 의 `b_acados_generation` 을 직접 `true` 로 바꾸면 안 됩니다. 시뮬레이션의 병렬 워커들이
`__setstate__` → `__init__` 경로로 같은 폴더에 동시에 코드를 생성하려고 하기 때문입니다.
`script/build_mpc.sh` 는 저장소의 yaml 은 `false` 로 둔 채, 임시 사본만 `true` 로 바꿔 빌드합니다.

### ② 빌드 결과물은 git 으로 되돌릴 수 없습니다 — 시작 전에 백업하세요

`c_generated_code/` 와 `acados_ocp.json` 에는 절대 경로가 들어 있어서 `.gitignore` 로 제외해
두었습니다. 빌드가 **실패하면** `script/build_mpc.sh` 가 기존 `.so` 를 지켜 주지만, 부호 오류처럼
**틀린 식이 컴파일에는 성공하면** 정상 `.so` 가 그대로 덮어써집니다. 그래서 실습을 시작하기 전에
한 번 백업해 두는 것이 좋습니다.

```bash
cp -r src/lib/trajectory_refinement/refinementMPC/c_generated_code /tmp/c_generated_code.golden
# 되돌릴 때
rm -rf src/lib/trajectory_refinement/refinementMPC/c_generated_code
cp -r /tmp/c_generated_code.golden src/lib/trajectory_refinement/refinementMPC/c_generated_code
```

코드를 되돌리는 것은 위의 `refinement_mpc_solver_answer.py` 복사로 하고, `.so` 백업은 그와 별개로
**빌드가 깨졌을 때 곧바로 주행 가능한 상태로 돌아가는** 용도입니다.

### ③ 노트북은 고친 `.py` 를 자동으로 다시 읽지 않습니다

이미 `import` 한 커널은 `refinement_mpc_solver.py` 를 고쳐도 예전 내용을 그대로 씁니다.
`script/build_mpc.sh` 는 별도 프로세스라 상관없지만, 노트북에서 `RefinementMPC()` 를 다시 만들
때는 **커널을 재시작**해야 고친 내용이 들어갑니다.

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

빈칸을 채우지 않은 상태에서도 **빌드와 주행은 됩니다.** 대신 궤적이 눈에 띄게 나빠지므로, 채우기
전과 후를 §7·§8 에서 비교해 볼 수 있습니다.

`SetupSolverOptions` 는 빈칸이 아닙니다. 원본 주석에 `qp_solver_iter_max` 를 30 → 50 → 100 으로
조정한 근거가 수치와 함께 남아 있으니, 값을 바꿔 가며 수렴 status · 반복 횟수 · solve 시간 · 궤적
품질을 비교하는 실험으로 다뤄 보세요.

## 저장소 구성

처음에는 `practice/` 의 노트북만 따라가면 됩니다. 나머지 폴더는 노트북에서 필요할 때마다
안내합니다.

```
practice/               실습 노트북 · 정답 노트북 · BLANKS.md · 노트북용 helper
config/                 Hydra 설정 — planner, model_adapter(pluto / diffusion), 시나리오 필터
src/                    실습용 planner · 모델 · 평가 코드
  planners/refinement_planner.py    실습 2·3 의 planner (ML 추론 → 후처리 → 채점)
  planners/evaluator/               nuPlan 공식 지표 채점기
  planners/utils/mpc_interface.py   MPC 솔버를 부르는 부분
  models/                           PLUTO · Diffusion Planner 모델
  feature_builders/                 모델 입력 생성과 화면 렌더링
  lib/trajectory_refinement/        실습 3 의 refinement MPC 솔버와 그 정답 파일 (acados 도 실습 0 에서 이 아래에 설치됩니다)
  lib/trajectory_cleaning/          실습 4 의 데이터 cleaning — 학습 데이터 라벨을 고친다 (acados 는 위의 것을 함께 씁니다)
    label_cleaning.py               라벨 검사 · 신호 인과성 · cleaning MPC 연결
    cleaningMPC/                    cleaning MPC (SpeedMPC · SmoothingMPC)
  lib/nuplan/                       nuPlan devkit (저장소에 함께 들어 있습니다)
script/                 환경 구성 · 빌드 · 실행 스크립트
data/                   주행 로그 · 지도 · 모델 · 실행 결과 (Google Drive 에서 받습니다)
```
