#!/usr/bin/env bash
# ML 추론 + 후처리(저역통과 필터 / MPC) 실습 런. 실습 3 의 셸 진입점이다.
#
# 사용법: bash script/run_refinement_planner.sh [ADAPTER] [DRIVING_POLICY] [FILTER] [NUM_WORKER] [VIDEO_SAVE_DIR]
#   ADAPTER        pluto | diffusion               (기본 pluto)
#   DRIVING_POLICY ml | smooth | refine            (기본 ml)
#   FILTER         config/scenario_filter/ 의 이름 (기본 practice_scenarios)
#   NUM_WORKER     0 이면 sequential, 1 이상이면 ray_distributed 워커 수 (기본 8)
#
# 환경변수로 주는 것 (위치 인자를 늘리면 VIDEO_SAVE_DIR 자리가 밀리므로):
#   SMOOTHING            none | zerophase | causal | savgol   (기본 none)
#   SMOOTHING_CUTOFF_HZ  차단주파수 [Hz]                       (기본 1.0)
#   USE_REFINEMENT       true | false — MPC 궤적을 만들지 여부 (기본 true)
#
# 예:
#   bash script/run_refinement_planner.sh pluto ml                    # ML 주행
#   SMOOTHING=zerophase bash script/run_refinement_planner.sh pluto smooth
#   bash script/run_refinement_planner.sh pluto refine                # MPC 주행
#
# 스텝당 ~4 초(MPC + 채점 + 렌더). 디버깅할 때만 NUM_WORKER=0 으로 둔다.
set -uo pipefail
source "$(dirname "$0")/nuplan_env.sh"

ADAPTER=${1:-pluto}
DRIVING_POLICY=${2:-ml}
FILTER=${3:-practice_scenarios}
NUM_WORKER=${4:-8}
VIDEO_SAVE_DIR=${5:-videos/${ADAPTER}_${DRIVING_POLICY}}

SMOOTHING=${SMOOTHING:-none}
SMOOTHING_CUTOFF_HZ=${SMOOTHING_CUTOFF_HZ:-1.0}
USE_REFINEMENT=${USE_REFINEMENT:-true}

case "$DRIVING_POLICY" in
    ml|smooth|refine) ;;
    *) echo "❌ DRIVING_POLICY 는 ml | smooth | refine 중 하나여야 합니다: $DRIVING_POLICY"; exit 1 ;;
esac

# smooth 로 주행하려면 평활 궤적이 있어야 한다. planner 생성자도 같은 검사를 하지만,
# 40분짜리 런이 시작한 뒤가 아니라 여기서 걸리는 편이 낫다.
if [ "$DRIVING_POLICY" = "smooth" ] && [ "$SMOOTHING" = "none" ]; then
    SMOOTHING=zerophase
    echo "ℹ DRIVING_POLICY=smooth 이므로 SMOOTHING 을 zerophase 로 둡니다."
fi

# 런마다 출력 디렉토리 분리. 같은 uid 면 Hydra 가 디렉토리를 재사용해 CSV 가 누적된다.
STAMP=${EXP_STAMP:-$(date +%m%d_%H%M%S)}

CHALLENGE="closed_loop_nonreactive_agents"

if [ "$NUM_WORKER" -le 0 ]; then
    WORKER_ARGS=(worker=sequential)
else
    # ⚠ ray 워커는 각자 RefinementMPC 를 새로 초기화한다.
    #   refinement_mpc_params.yaml 의 b_acados_generation 이 반드시 false 여야 한다.
    WORKER_ARGS=(
        worker=ray_distributed
        worker.threads_per_node="$NUM_WORKER"
        distributed_mode='SINGLE_NODE'
        number_of_gpus_allocated_per_simulation=0.15
        enable_simulation_progress_bar=true
    )
fi

python run_simulation.py \
    +simulation=$CHALLENGE \
    planner=refinement_planner \
    planner/model_adapter=$ADAPTER \
    scenario_builder=nuplan \
    scenario_filter=$FILTER \
    "${WORKER_ARGS[@]}" \
    verbose=true \
    experiment_uid="refinement_planner/${FILTER}/${STAMP}_${ADAPTER}_${DRIVING_POLICY}" \
    planner.refinement_planner.driving_policy="$DRIVING_POLICY" \
    planner.refinement_planner.smoothing="$SMOOTHING" \
    planner.refinement_planner.smoothing_cutoff_hz="$SMOOTHING_CUTOFF_HZ" \
    planner.refinement_planner.use_refinement="$USE_REFINEMENT" \
    planner.refinement_planner.render=true \
    +planner.refinement_planner.save_dir="$VIDEO_SAVE_DIR"
