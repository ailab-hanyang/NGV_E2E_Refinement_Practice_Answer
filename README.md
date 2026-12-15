# NGV E2E Refinement Practice — 정답

![AI:LAB Automotive Intelligence | Hyundai NGV](practice/assets/logo_banner.png)

학습 기반(ML) 자율주행 planner 가 만든 궤적을 **평가하고 다듬어 보는** 실습의 정답 저장소입니다. 코드는 실습 저장소와 같고, 빈칸의 정답과 해설이 더해져 있습니다.

## 교육 개요

ML planner 는 사람의 주행 로그를 흉내 내도록 학습됩니다. 그래서 **Open-loop** 평가에서는 점수가 좋아도,
그 궤적대로 직접 달리는 **Closed-loop** 평가에서는 충돌하거나 차선을 벗어나곤 합니다.

이 실습에서는 그 차이를 nuPlan 시뮬레이터에서 확인하고, 궤적 후처리와 학습 데이터 클리닝으로 문제를 고쳐 봅니다.

![실습 0 부터 4 까지의 흐름](practice/assets/readme_course_map.png)

모델은 **PLUTO** 와 **Diffusion Planner** 를 씁니다. 실습은 0 번부터 순서대로 진행하며, 자세한 설명은 각 노트북에 있습니다.

## 디렉토리 구조

```
NGV_E2E_Refinement_Practice_Answer/
├── config/                         실습에 쓰는 Hydra 설정
│   ├── planner/                    refinement_planner.yaml + model_adapter/{pluto,diffusion}
│   └── scenario_filter/            실습 시나리오 목록 (practice_scenarios 등)
├── data/                           data.zip 을 풀어 채운다
│   ├── db/                         주행 로그 5개
│   ├── maps/                       nuPlan 지도
│   ├── model/                      모델 체크포인트
│   └── exp/                        시뮬레이션 실행 결과
├── practice/                       실습 노트북과 정답본(*_ans), 빈칸 해설(BLANKS.md)
│   ├── assets/                     노트북 그림
│   └── practice_utils/             실습별 헬퍼
├── script/                         환경 구성 · 빌드 · 실행 스크립트
├── src/                            실습 코드
│   ├── planners/
│   │   ├── refinement_planner.py   실습 2·3 에서 쓰는 planner (모델 추론 → 후처리 → 궤적)
│   │   ├── model_adapters/         PLUTO · Diffusion Planner 를 planner 에 연결하는 어댑터
│   │   ├── evaluator/              nuPlan 공식 지표 채점기
│   │   └── utils/                  MPC 솔버 호출부 (mpc_interface.py)
│   ├── feature_builders/           모델 입력 생성 + 렌더러
│   ├── models/
│   │   ├── pluto/                  PLUTO 모델
│   │   └── diffusion_planner/      Diffusion Planner 모델
│   └── lib/
│       ├── nuplan/                 nuPlan devkit — 시뮬레이션 구성 요소의 설정이 여기 있다
│       ├── trajectory_refinement/  궤적 후처리 MPC 솔버 (acados 는 실습 0 에서 여기에 설치된다)
│       └── trajectory_cleaning/    학습 데이터 클리닝 MPC (실습 4)
└── run_simulation.py               nuPlan 시뮬레이션 실행 진입점
```

## 환경 구성

아래 준비 1~3 은 직접 실행하고, 나머지 설치와 확인은 [실습 0](practice/practice0_environment_setting.ipynb) 노트북이 합니다.

### 준비 1. conda 설치

시스템 패키지와 conda(Miniforge)를 설치합니다. conda 가 이미 있으면 두 번째 블록은 건너뜁니다.

```bash
sudo apt update
sudo apt install -y git curl unzip build-essential cmake pkg-config libblas-dev liblapack-dev
```

```bash
curl -fsSL -o /tmp/miniforge.sh \
    https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-x86_64.sh
bash /tmp/miniforge.sh -b -p "$HOME/miniforge3" && rm -f /tmp/miniforge.sh
"$HOME/miniforge3/bin/conda" init bash && exec bash
```

### 준비 2. 실습 환경 만들기

저장소를 받고, 실습용 conda 환경을 만들어 Jupyter 커널로 등록합니다. 한글 폰트는 그래프의 한글 라벨에 필요합니다.

```bash
git clone https://github.com/ailab-hanyang/NGV_E2E_Refinement_Practice_Answer.git
cd NGV_E2E_Refinement_Practice_Answer
chmod +x script/*

sudo apt install -y fonts-nanum
conda create -y -n e2e_refinement -c conda-forge --override-channels python=3.10.20 pip==24.0
conda activate e2e_refinement
conda install -y -c conda-forge --override-channels jupyterlab ipykernel
python -m ipykernel install --user --name e2e_refinement --display-name "E2E Refinement"
```

노트북에서는 커널을 **E2E Refinement** 로 고릅니다.

### 준비 3. 주행 로그와 모델 받기

[Google Drive](https://drive.google.com/file/d/1J-VvtUWl7XxP8E7ivUnwGhGKpFPnuuwC/view?usp=drive_link)에서
`data.zip`(약 1.6 GB)을 받아 저장소 폴더에 두고 압축을 풉니다.

```bash
unzip -o data.zip
```

## 실습별 교육 내용

### 실습 0 · [환경 구성](practice/practice0_environment_setting.ipynb)

파이썬 패키지와 acados, MPC 솔버를 설치하고, 짧은 시험 주행으로 환경을 확인합니다. 설치에 10분쯤 걸립니다.

실행 결과: [`practice0_ans.ipynb`](practice/practice0_ans.ipynb)

### 실습 1 · [nuPlan 프레임워크](practice/practice1_nuplan_framework.ipynb)

nuPlan 에서 시나리오가 만들어지고 자차가 움직이는 과정을 살펴보고, 추종 오차와 Open-loop 점수 함수를 빈칸으로
구현합니다. GPU 없이 진행할 수 있습니다.

정답: [`practice1_ans.ipynb`](practice/practice1_ans.ipynb), 빈칸 해설은 [`BLANKS.md`](practice/BLANKS.md)

### 실습 2 · [ML planner 평가](practice/practice2_ml_planner_evaluation.ipynb)

PLUTO 와 Diffusion Planner 를 Open-loop 와 Closed-loop 로 평가하고, Closed-loop 지표를 빈칸으로 구현해 모델이
어디서 실패하는지 확인합니다. GPU 를 씁니다.

정답: [`practice2_ml_planner_evaluation_ans.ipynb`](practice/practice2_ml_planner_evaluation_ans.ipynb),
빈칸 해설은 [`BLANKS.md`](practice/BLANKS.md)

### 실습 3 · [ML 궤적 후처리](practice/practice3_ml_planner_refinement.ipynb)

Closed-loop 주행에서 드러난 문제를 평활화 필터와 MPC 로 다듬고 전후를 비교합니다. MPC 는
[`refinement_mpc_solver.py`](src/lib/trajectory_refinement/refinementMPC/refinement_mpc_solver.py) 의 빈칸을 채워 완성하고,
`bash script/build_mpc.sh` 로 다시 빌드합니다. GPU 와 acados 를 씁니다.

정답: [`refinement_mpc_solver_answer.py`](src/lib/trajectory_refinement/refinementMPC/refinement_mpc_solver_answer.py),
해설은 [`practice3_ml_planner_refinement_ans.ipynb`](practice/practice3_ml_planner_refinement_ans.ipynb) §5·§6,
빈칸을 채울 때 주의할 점은 [`BLANKS.md`](practice/BLANKS.md#실습-3-빈칸을-채울-때-주의할-점)

### 실습 4 · [데이터 클리닝](practice/practice4_data_cleaning.ipynb)

학습 데이터 라벨의 과속, 승차감, 신호 인과성 문제를 찾아 SpeedMPC 와 SmoothingMPC 로 고치고, 고친 데이터와
원본의 분포를 비교합니다.

실행 결과: [`practice4_data_cleaning_ans.ipynb`](practice/practice4_data_cleaning_ans.ipynb)
