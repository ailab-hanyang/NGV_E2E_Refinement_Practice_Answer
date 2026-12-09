#!/usr/bin/env bash
# 4일차 데이터 클리닝 MPC(SpeedMPC · SmoothingMPC) 코드 생성 + 빌드. 실습 4 전에 한 번 실행한다.
#
# build_mpc.sh 와 같은 방식이다. 저장소의 yaml 은 b_acados_generation: false 로 둔 채
# 임시 사본만 true 로 바꿔 빌드한다. 노트북은 만들어진 .so 를 로드만 한다.
set -uo pipefail

source "$(dirname "$0")/nuplan_env.sh"

if [ -z "${ACADOS_SOURCE_DIR:-}" ]; then
    echo "❌ acados 를 찾지 못했습니다. ACADOS_ROOT 를 확인하거나 다음을 실행하세요:"
    echo "     bash script/install_acados.sh"
    exit 1
fi

MPC_DIR="${PWD}/src/lib/Trajectory_refinement/cleaningMPC"
SO_DIR="${MPC_DIR}/c_generated_code"

echo "=================================================="
echo "| cleaning MPC build"
echo "| workspace : ${PWD}"
echo "| ACADOS    : ${ACADOS_SOURCE_DIR}"
echo "| python    : $(which python)  ($(python -V 2>&1))"
echo "=================================================="

TMP_DIR="$(mktemp -d /tmp/cleaning_mpc_build_XXXXXX)"
python - "$MPC_DIR" "$TMP_DIR" <<'PY'
import re, sys
src, dst = sys.argv[1], sys.argv[2]
for name in ("longitudinal_mpc_params.yaml", "smoothing_mpc_params.yaml"):
    text = open(f"{src}/{name}").read()
    new, n = re.subn(r'(?m)^(b_acados_generation:)\s*\S+', r'\1 true', text)
    assert n == 1, f"{name}: b_acados_generation 치환 실패 (n={n})"
    open(f"{dst}/{name}", "w").write(new)
print(f"[yaml] 임시 설정 생성: {dst}  (b_acados_generation: true)")
PY
[ $? -eq 0 ] || { echo "임시 yaml 생성 실패"; rm -rf "$TMP_DIR"; exit 1; }

echo ""
echo "--- 코드 생성 + 컴파일 ---"
python - "$TMP_DIR" <<'PY'
import sys, time
from Trajectory_refinement.cleaningMPC.speed_mpc import SpeedMPC
from Trajectory_refinement.cleaningMPC.smoothing_mpc import SmoothingMPC
t0 = time.time()
SpeedMPC(yaml_path=f"{sys.argv[1]}/longitudinal_mpc_params.yaml")       # __init__ 안에서 codegen + build
SmoothingMPC(yaml_path=f"{sys.argv[1]}/smoothing_mpc_params.yaml")
print(f"[build] {time.time() - t0:.1f} s")
PY
RC=$?
rm -rf "$TMP_DIR"
if [ $RC -ne 0 ]; then
    echo ""
    echo "❌ 빌드 실패 (rc=$RC)."
    exit $RC
fi

echo ""
for NAME in cleaning_speed cleaning_smoothing; do
    SO="${SO_DIR}/libacados_ocp_solver_${NAME}.so"
    if [ -f "$SO" ]; then
        echo "[after ] $(stat -c '%y  %s bytes' "$SO")"
    else
        echo "❌ .so 가 생성되지 않았습니다: $SO"
        exit 1
    fi
done
echo ""
echo "✅ 빌드 완료. 노트북 커널을 재시작한 뒤 실습 4 를 진행하세요."
