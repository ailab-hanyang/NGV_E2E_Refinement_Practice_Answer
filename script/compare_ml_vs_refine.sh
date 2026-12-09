#!/usr/bin/env bash
# 실습 3 §8 — 같은 시나리오를 ML / Smoothed / Refined 주행으로 각각 돌린 뒤 최종 점수를 견준다.
#
# 사용법: bash script/compare_ml_vs_refine.sh [ADAPTER] [FILTER] [NUM_WORKER]
#
# 세 번 돌리는 이유: 한 스텝에 실행되는 궤적은 하나뿐이라, "이 후처리로 계속 주행하면
# 최종 점수가 오르는가" 는 실제로 그렇게 주행해 봐야 알 수 있다.
#
# 이 스크립트는 **실행기**다. 지표별 분해 · 시나리오별 비교 · 영상 확인은
# practice/practice3_ml_planner_refinement.ipynb §8 에서 한다.
set -uo pipefail

# 아래에서 각 런의 출력 디렉토리를 찾으려면 NUPLAN_EXP_ROOT 가 이 셸에 있어야 한다.
source "$(dirname "$0")/nuplan_env.sh"

ADAPTER=${1:-pluto}
FILTER=${2:-practice_scenarios}
NUM_WORKER=${3:-8}

# 세 런이 같은 스탬프를 공유해야 짝을 찾을 수 있다.
export EXP_STAMP=$(date +%m%d_%H%M%S)
export SMOOTHING=${SMOOTHING:-zerophase}
export SMOOTHING_CUTOFF_HZ=${SMOOTHING_CUTOFF_HZ:-1.0}

RUNNER="$(dirname "$0")/run_refinement_planner.sh"

echo "############ [1/3] driving_policy=ml ############"
bash "$RUNNER" "$ADAPTER" ml "$FILTER" "$NUM_WORKER"

echo "############ [2/3] driving_policy=smooth ############"
bash "$RUNNER" "$ADAPTER" smooth "$FILTER" "$NUM_WORKER"

echo "############ [3/3] driving_policy=refine ############"
bash "$RUNNER" "$ADAPTER" refine "$FILTER" "$NUM_WORKER"

RUN_ROOT="${NUPLAN_EXP_ROOT:-$(pwd)/data/exp}"
BASE="${RUN_ROOT}/exp/simulation/closed_loop_nonreactive_agents/refinement_planner/${FILTER}"

echo ""
echo "############ 최종 점수 ############"
python - "$BASE" "$EXP_STAMP" "$ADAPTER" <<'PY'
"""각 런의 집계 parquet 에서 final_score 만 뽑아 나란히 찍는다.

지표별 분해와 시나리오별 비교는 실습 3 노트북의 compare_runs / compare_scenarios 가
담당한다. 여기서 같은 로직을 되풀이하지 않는다 — 구현이 둘이면 언젠가 갈라진다.
"""
import sys
from pathlib import Path

import pandas as pd

base, stamp, adapter = Path(sys.argv[1]), sys.argv[2], sys.argv[3]

for policy in ("ml", "smooth", "refine"):
    run_dir = base / f"{stamp}_{adapter}_{policy}"
    files = sorted(run_dir.rglob("aggregator_metric/*.parquet"),
                   key=lambda p: p.stat().st_ctime)
    if not files:
        print(f"  {policy:<7} 집계 parquet 없음 ({run_dir})")
        continue
    score = pd.read_parquet(files[-1]).query("scenario == 'final_score'")["score"]
    print(f"  {policy:<7} {float(score.iloc[0]):.4f}" if len(score)
          else f"  {policy:<7} final_score 행이 없습니다")

print()
print("자세한 비교(지표별 · 시나리오별 · 영상):")
print("  practice/practice3_ml_planner_refinement.ipynb  §8")
print(f"  런 디렉토리: {base}/{stamp}_{adapter}_{{ml,smooth,refine}}")
PY
