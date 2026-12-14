# NGV E2E Refinement Practice — 정답

![AI:LAB Automotive Intelligence | Hyundai NGV](practice/assets/logo_banner.png)

학습 기반(ML) 자율주행 planner 가 만든 궤적을 **평가하고, 다듬어 보는** 실습의 정답 저장소입니다.
실습 저장소와 코드가 같고, 여기에 빈칸의 정답과 해설이 더해져 있습니다.

## 교육 개요

ML planner 는 사람이 운전한 주행 로그를 흉내 내도록 학습됩니다. 그래서 계획한 궤적을 로그와
비교하는 **Open-loop** 평가에서는 점수가 잘 나와도, 그 궤적대로 실제로 달려 보는 **Closed-loop**
평가에서는 다른 차와 부딪히거나 차선을 벗어나곤 합니다.

이 실습은 그 차이를 nuPlan 시뮬레이터에서 직접 확인하는 데서 시작합니다. 그다음 찾은 문제를 두 곳에서
고칩니다. 하나는 모델이 내놓은 궤적을 필터와 MPC 로 다듬는 것이고, 다른 하나는 모델이 배우는 학습
데이터의 라벨을 MPC 로 고치는 것입니다.

![실습 0 부터 4 까지의 흐름](practice/assets/readme_course_map.png)

실습에 쓰는 모델은 **PLUTO** 와 **Diffusion Planner** 두 가지이고, 설정에서 `model_adapter` 만 바꾸면
서로 교체할 수 있습니다. 실습은 0 번부터 순서대로 진행합니다. 자세한 설명과 실행 방법은 모두 노트북
안에 있으니, 이 문서는 전체 흐름을 잡는 지도로 쓰면 됩니다.

## 환경 구성

환경 구성은 두 단계로 나뉩니다. 아래 **준비 1~3** 은 이 문서를 보며 직접 하고, 나머지 설치와 확인은
[실습 0](practice/practice0_environment_setting.ipynb) 노트북이 대신 해 줍니다.

### 준비 1. conda 설치

실습 환경을 담을 conda 를 Miniforge 로 설치합니다. 먼저 필요한 시스템 패키지를 설치합니다. git, curl,
unzip 은 저장소와 데이터를 받는 데 쓰고, 나머지는 실습 0 에서 MPC 솔버(acados)를 소스로 빌드하는 데
씁니다. 실습의 설치 스크립트는 sudo 를 쓰지 않으므로, sudo 가 필요한 설치는 여기서 미리 해 둡니다.

```bash
sudo apt update
sudo apt install -y git curl unzip build-essential cmake pkg-config libblas-dev liblapack-dev
```

이미 `conda` 가 있다면 아래는 건너뛰세요. 마지막 줄이 셸을 다시 열어 주므로, 이후부터 `conda` 명령을
쓸 수 있습니다.

```bash
curl -fsSL -o /tmp/miniforge.sh \
    https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-x86_64.sh
bash /tmp/miniforge.sh -b -p "$HOME/miniforge3" && rm -f /tmp/miniforge.sh
"$HOME/miniforge3/bin/conda" init bash && exec bash
```

### 준비 2. 실습 환경 만들기

먼저 저장소를 받고, `script/` 폴더의 설치 스크립트에 실행 권한을 줍니다.

```bash
git clone https://github.com/ailab-hanyang/NGV_E2E_Refinement_Practice_Answer.git
cd NGV_E2E_Refinement_Practice_Answer
chmod +x script/*
```

이어서 실습용 가상환경을 만들고 Jupyter 커널로 등록합니다. 실습에 쓰는 파이썬 패키지(`requirements.txt`)는
실습 0 노트북이 설치하므로 여기서는 넣지 않습니다. 그래프 라벨이 한글이라 한글 폰트도 함께 설치합니다.
폰트가 없으면 글자가 빈 네모(□)로 나옵니다.

저장소 폴더에서 아래를 그대로 붙여 넣습니다.

```bash
sudo apt install -y fonts-nanum
conda create -y -n e2e_refinement -c conda-forge --override-channels python=3.10.20 pip==24.0
conda activate e2e_refinement
conda install -y -c conda-forge --override-channels jupyterlab ipykernel
python -m ipykernel install --user --name e2e_refinement --display-name "E2E Refinement"
```

노트북을 연 뒤 **Kernel > Change Kernel > E2E Refinement** 를 고르면 이 환경에서 실행됩니다.

### 준비 3. 주행 로그와 모델 받기

시뮬레이션에 쓰는 주행 로그, 지도, 모델 체크포인트는 용량이 커서 저장소에 넣지 않았습니다.
[Google Drive](https://drive.google.com/file/d/1J-VvtUWl7XxP8E7ivUnwGhGKpFPnuuwC/view?usp=drive_link)
에서 `data.zip`(약 1.6 GB)을 받아 저장소 루트에 두고 압축을 풉니다. 저장소의 빈 `data/` 폴더 안에
`db`, `maps`, `model` 이 채워집니다.

```bash
unzip -o data.zip
```

### 그다음은 실습 0 노트북이

[실습 0](practice/practice0_environment_setting.ipynb) 노트북을 열고 위에서부터 실행하면 파이썬 패키지와
acados, MPC 솔버가 설치됩니다. 패키지 설치는 torch 를 받느라 10분쯤 걸립니다. 데이터가
제자리에 있는지, 시뮬레이션이 제대로 도는지도 짧은 시험 주행으로 함께 확인합니다. 여기까지 통과하면
실습 1 부터 시작할 수 있습니다.

## 실습별 교육 내용

### 실습 0 · [환경 구성](practice/practice0_environment_setting.ipynb)

실습에 필요한 패키지, acados, MPC 솔버를 설치하고 데이터 배치를 확인합니다. 마지막에 짧은 시험 주행을
두 번 해서 시뮬레이션과 채점이 제대로 되는지 점수로 확인합니다.

실행 결과: [`practice0_ans.ipynb`](practice/practice0_ans.ipynb)

### 실습 1 · [nuPlan 프레임워크](practice/practice1_nuplan_framework.ipynb)

ML planner 를 검증하는 nuPlan 프레임워크를 들여다봅니다. 시나리오가 주행 로그에서 어떻게 만들어지고,
자차가 시뮬레이션 안에서 어떻게 움직이며, 무엇을 바꿔 끼울 수 있는지 살펴봅니다. 추종 오차를 나누는
함수와 Open-loop 점수를 계산하는 함수는 빈칸으로 직접 채웁니다. 규칙 기반 planner 만 쓰므로 GPU 와
acados 없이도 진행할 수 있습니다.

정답: [`practice1_ans.ipynb`](practice/practice1_ans.ipynb), 빈칸 해설은 [`BLANKS.md`](practice/BLANKS.md)

### 실습 2 · [ML planner 평가](practice/practice2_ml_planner_evaluation.ipynb)

PLUTO 와 Diffusion Planner 의 구조를 살펴보고, 두 모델을 Open-loop 와 Closed-loop 로 평가합니다.
진행률, 제한속도, 주행 가능 영역, TTC 같은 Closed-loop 지표는 빈칸으로 직접 구현하고, 주행 영상과
지표로 모델이 어디서 실패하는지 읽어 냅니다. 모델 추론에 GPU 를 씁니다.

정답: [`practice2_ml_planner_evaluation_ans.ipynb`](practice/practice2_ml_planner_evaluation_ans.ipynb),
빈칸 해설은 [`BLANKS.md`](practice/BLANKS.md)

### 실습 3 · [ML 궤적 후처리](practice/practice3_ml_planner_refinement.ipynb)

Closed-loop 주행에서 ML 궤적에 후처리가 왜 필요한지 확인하고, 평활화 필터와 MPC 로 궤적을 다듬어
전후를 비교합니다. MPC 는 소스 파일
[`refinement_mpc_solver.py`](src/lib/trajectory_refinement/refinementMPC/refinement_mpc_solver.py) 의
빈칸을 직접 채워 완성합니다. 채운 뒤에는 `bash script/build_mpc.sh` 로 다시 빌드하고 커널을 재시작해야
결과에 반영되며, 자세한 방법은 노트북 §5 에 있습니다. GPU 와 acados 를 씁니다.

정답: [`refinement_mpc_solver_answer.py`](src/lib/trajectory_refinement/refinementMPC/refinement_mpc_solver_answer.py),
해설은 [`practice3_ml_planner_refinement_ans.ipynb`](practice/practice3_ml_planner_refinement_ans.ipynb) §5·§6,
빈칸을 채울 때 주의할 점은 [`BLANKS.md`](practice/BLANKS.md#실습-3-빈칸을-채울-때-주의할-점)

### 실습 4 · [데이터 클리닝](practice/practice4_data_cleaning.ipynb)

주행 로그로 만든 학습 데이터의 라벨에 숨은 과속, 승차감, 신호 인과성 문제를 찾습니다. 문제 라벨은
버리지 않고 SpeedMPC 와 SmoothingMPC 로 고치며, 전처리 · 최적화 · 후처리를 코드로 따라간 뒤 고친
데이터와 원본의 분포를 비교합니다. cleaning MPC 는 acados 로 빌드하며, 노트북 §0 이 없으면 알아서
빌드합니다.

실행 결과: [`practice4_data_cleaning_ans.ipynb`](practice/practice4_data_cleaning_ans.ipynb)
