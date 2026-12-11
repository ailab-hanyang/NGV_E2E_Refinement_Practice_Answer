"""practice4 노트북용 헬퍼 — 데이터 클리닝.

반복적인 것만 모아 둔다. 라벨을 검사하고 고치는 코드는 src/lib/trajectory_cleaning/label_cleaning.py,
cleaning MPC 는 src/lib/trajectory_cleaning/cleaningMPC/ 에 있고, 노트북이 그것을 직접 부른다.

⚠ 파일 이름은 저장소 안에서 유일해야 한다. 노트북이
  `REPO_ROOT.glob("practice/**/_practice4_helper.py")` 로 찾기 때문이다.

부트스트랩·시나리오 함수는 `_practice3_helper.py` 에서, 지도 배경은 `_practice1_helper.py` 에서
그대로 복사했다. 교차 import 하면 다른 실습을 손볼 때 이 실습이 깨진다.
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Mapping, Optional, Sequence

# ---------------------------------------------------------------------------
# 부트스트랩 — devkit 을 import 하기 전에 반드시 먼저 부른다 (practice3 와 같다)
# ---------------------------------------------------------------------------


def find_repo_root() -> Path:
    """run_simulation.py 가 있는 상위 디렉토리를 저장소 루트로 본다."""
    for d in [Path.cwd(), *Path.cwd().parents, *Path(__file__).resolve().parents]:
        if (d / "run_simulation.py").exists():
            return d
    raise RuntimeError("저장소 루트를 찾지 못했습니다.")


def bootstrap(verbose: bool = True) -> Path:
    """script/nuplan_env.sh 와 같은 환경변수를 이 파이썬 프로세스에 넣는다.

    setdefault 를 쓰면 안 된다. 셸에 다른 nuPlan 데이터셋 경로가 이미 export 되어
    있으면 그쪽이 이겨서, 노트북이 저장소의 data/ 가 아닌 곳을 본다.
    """
    repo = find_repo_root()
    os.environ["NUPLAN_DATA_ROOT"] = str(repo / "data")
    os.environ["NUPLAN_MAPS_ROOT"] = str(repo / "data/maps")
    os.environ["NUPLAN_EXP_ROOT"] = str(repo / "data")
    os.environ["PRACTICE_MODEL_ROOT"] = str(repo / "data/model")
    os.environ["HYDRA_FULL_ERROR"] = "1"

    # src/lib 의 nuplan, trajectory_refinement 는 최상위 패키지로 import 한다.
    # nuplan_env.sh 와 같은 순서: src/lib, 저장소 루트.
    for path in (repo, repo / "src/lib"):
        if str(path) in sys.path:
            sys.path.remove(str(path))
        sys.path.insert(0, str(path))

    # §0에서 설치한 acados를 커널 재시작 뒤 바로 찾게 한다.
    acados = repo / "src/lib/trajectory_refinement/acados"
    if (acados / "lib/libacados.so").exists():
        os.environ["ACADOS_ROOT"] = str(acados)
        os.environ["ACADOS_SOURCE_DIR"] = str(acados)
        lib = str(acados / "lib")
        old_ld = os.environ.get("LD_LIBRARY_PATH", "")
        os.environ["LD_LIBRARY_PATH"] = lib + (f":{old_ld}" if old_ld else "")
        template = str(acados / "interfaces/acados_template")
        if template not in sys.path:
            sys.path.insert(0, template)

        # Linux의 dlopen 은 프로세스 시작 뒤에 바꾼 LD_LIBRARY_PATH 를 항상 따라주지 않는다.
        # acados 가 쓰는 의존 라이브러리를 절대 경로로 먼저 올려 두면, 이후 AcadosOcpSolver 로드가 안정적이다.
        # practice3 와 달리 RTLD_LOCAL 로 올린다: libqpOASES_e 가 자체 dgemm_/sgemm_ 을 내보내서, 전역으로
        # 올리면 이 실습에서 같이 쓰는 torch(PLUTO 피처)의 BLAS 호출을 가로채 segfault 가 난다(aarch64 에서 확인).
        import ctypes

        for so_name in ("libblasfeo.so", "libblasfeo.so.0", "libblasfeo.so.0.1.4.2",
                        "libhpipm.so", "libqpOASES_e.so", "libacados.so"):
            so_path = acados / "lib" / so_name
            if so_path.exists():
                ctypes.CDLL(str(so_path))

    if verbose:
        print("REPO_ROOT        :", repo)
        print("NUPLAN_DATA_ROOT :", os.environ["NUPLAN_DATA_ROOT"])
    return repo


def run(cmd: str, cwd=None) -> int:
    """bash 로 실행하고 출력을 실시간으로 흘려보낸다."""
    print(f"$ {cmd}\n" + "-" * 78, flush=True)
    proc = subprocess.Popen(
        ["bash", "-lc", cmd], cwd=str(cwd or find_repo_root()),
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
    )
    for line in proc.stdout:  # type: ignore[union-attr]
        sys.stdout.write(line)
        sys.stdout.flush()
    rc = proc.wait()
    print("-" * 78 + f"\n{'✅' if rc == 0 else '❌'} exit={rc}", flush=True)
    return rc


# ---------------------------------------------------------------------------
# 그림 — 축 라벨에 한글을 쓴다 (practice3 와 같다)
# ---------------------------------------------------------------------------

#: 흔한 한글 폰트. 앞에서부터 찾아 처음 걸리는 것을 쓴다.
#: `Noto Sans CJK KR` 은 일부러 빼 두었다 — matplotlib 은 .ttc 컬렉션의 첫 face 만
#: 등록하므로 NotoSansCJK-Regular.ttc 는 리눅스에서 늘 `Noto Sans CJK JP` 라는 이름으로
#: 잡힌다. 같은 pan-CJK 글리프 세트라 그 이름으로 써도 한글은 그대로 나온다.
_KOREAN_FONTS = ("NanumGothic", "NanumBarunGothic", "Malgun Gothic", "Noto Sans CJK JP",
                 "Noto Sans KR", "AppleGothic", "UnDotum", "Baekmuk Gulim", "D2Coding")

#: 위 폰트들의 파일 이름 조각. 캐시에 없는 폰트를 직접 등록할 때 쓴다.
_KOREAN_FONT_FILES = ("nanum", "notosanscjk", "notoserifcjk", "malgun", "notosanskr",
                      "gulim", "batang", "d2coding")


def setup_korean_font(verbose: bool = True) -> Optional[str]:
    """matplotlib 에 한글 폰트를 물린다. 없으면 조용히 넘어간다.

    설정하지 않으면 축 라벨의 한글이 네모(□)로 나온다. 그림 자체는 정상이므로
    치명적이지는 않지만, 실습 중에 "그림이 깨졌다" 는 질문이 반복해서 나온다.

    ⚠ `fontManager.ttflist` 는 `~/.cache/matplotlib/fontlist-*.json` 캐시를 그대로 읽은
      것이다. 캐시를 만든 뒤에 폰트를 설치했다면 목록에 영영 나타나지 않아, 폰트가
      깔려 있는데도 tofu 가 난다. 그래서 디스크를 먼저 훑어 등록한 다음 고른다.

    :return: 사용하기로 한 폰트 이름. 못 찾았으면 None.
    """
    import matplotlib
    from matplotlib import font_manager

    # WSL 의 윈도우 폰트는 findSystemFonts() 가 훑지 않는 위치라 따로 붙인다.
    known = {f.fname for f in font_manager.fontManager.ttflist}
    for path in (*font_manager.findSystemFonts(), "/mnt/c/Windows/Fonts/malgun.ttf"):
        name = Path(path).name.lower().replace(" ", "").replace("-", "")
        if path in known or not any(k in name for k in _KOREAN_FONT_FILES):
            continue
        try:
            font_manager.fontManager.addfont(path)
        except Exception:  # 깨진 폰트 파일 하나 때문에 실습이 멈추면 안 된다.
            pass

    available = {f.name for f in font_manager.fontManager.ttflist}
    picked = next((f for f in _KOREAN_FONTS if f in available), None)

    if picked:
        matplotlib.rcParams["font.family"] = picked
        # 한글 폰트는 유니코드 마이너스(−)를 대개 갖고 있지 않다. ASCII 하이픈을 쓴다.
        matplotlib.rcParams["axes.unicode_minus"] = False
        if verbose:
            print("matplotlib 한글 폰트:", picked)
    elif verbose:
        print("matplotlib 한글 폰트를 찾지 못했습니다 — 그림의 한글이 □ 로 나옵니다.")
        print("  설치 예: sudo apt install fonts-nanum  (설치 후 커널 재시작)")
    return picked


# ---------------------------------------------------------------------------
# 시나리오 (practice3 와 같다)
# ---------------------------------------------------------------------------


def load_scenario_mapping(repo: Path):
    """devkit 의 nuplan_scenario_mapping.yaml 을 그대로 읽어 ScenarioMapping 을 만든다.

    이것이 없으면 devkit 은 로그를 자르지도 솎아내지도 않아 20 s @ 0.05 s(400 스텝)가
    나오고, 있으면 15 s @ 0.1 s(150 스텝) — 공식 챌린지와 같은 조건이 된다.
    """
    from omegaconf import OmegaConf

    from nuplan.planning.scenario_builder.nuplan_db.nuplan_scenario_utils import ScenarioMapping

    cfg = OmegaConf.load(
        repo / "src/lib/nuplan/planning/script/config/common/scenario_builder"
        "/scenario_mapping/nuplan_scenario_mapping.yaml"
    )
    return ScenarioMapping(
        scenario_map=OmegaConf.to_container(cfg.scenario_map),
        subsample_ratio_override=cfg.subsample_ratio_override,
    )


def make_builder(repo: Path, data_root: Optional[str] = None, scenario_mapping=None):
    """NuPlanScenarioBuilder 를 만든다. data_root 기본값은 data/db/test."""
    from nuplan.planning.scenario_builder.nuplan_db.nuplan_scenario_builder import (
        NuPlanScenarioBuilder,
    )

    return NuPlanScenarioBuilder(
        data_root=data_root or str(repo / "data/db/test"),
        map_root=str(repo / "data/maps"),
        sensor_root=str(repo / "data/sensor_blobs"),
        db_files=None,
        map_version="nuplan-maps-v1.0",
        scenario_mapping=scenario_mapping if scenario_mapping is not None
        else load_scenario_mapping(repo),
    )


def make_filter(**overrides):
    """ScenarioFilter 를 만든다. 지정하지 않은 필드는 '끄기'(None) 가 기본이다."""
    from nuplan.planning.scenario_builder.scenario_filter import ScenarioFilter

    base = dict(
        scenario_types=None, scenario_tokens=None, log_names=None, map_names=None,
        num_scenarios_per_type=None, limit_total_scenarios=None,
        timestamp_threshold_s=None, ego_displacement_minimum_m=None,
        expand_scenarios=False, remove_invalid_goals=True, shuffle=False,
        ego_start_speed_threshold=None, ego_stop_speed_threshold=None,
        speed_noise_tolerance=None,
    )
    base.update(overrides)
    return ScenarioFilter(**base)


def scenario_table(scenarios: list):
    """시나리오 목록을 한눈에 보는 표."""
    import pandas as pd

    return pd.DataFrame([
        {"idx": i, "token": s.token, "scenario_type": s.scenario_type,
         "log_name": s.log_name[:28], "iterations": s.get_number_of_iterations(),
         "dt": s.database_interval}
        for i, s in enumerate(scenarios)
    ])


def plot_map_background(ax, map_api, center, radius: float = 80.0) -> None:
    """주변 차선을 회색으로 깔아 배경을 만든다."""
    from nuplan.common.actor_state.state_representation import Point2D
    from nuplan.common.maps.maps_datatypes import SemanticMapLayer

    layers = [SemanticMapLayer.LANE, SemanticMapLayer.LANE_CONNECTOR]
    objs = map_api.get_proximal_map_objects(Point2D(*center), radius, layers)
    for layer in layers:
        for obj in objs.get(layer, []):
            try:
                x, y = obj.polygon.exterior.xy
                ax.fill(x, y, color="0.90", zorder=0)
                ax.plot(x, y, color="0.75", lw=0.5, zorder=1)
            except Exception:
                pass


# ---------------------------------------------------------------------------
# cleaning MPC 준비 상태
# ---------------------------------------------------------------------------

#: build_cleaning_mpc.sh 가 만드는 공유 라이브러리. 둘 다 있어야 §4 이후를 돌릴 수 있다.
CLEANING_SO_REL = tuple(
    f"src/lib/trajectory_cleaning/cleaningMPC/c_generated_code/libacados_ocp_solver_{name}.so"
    for name in ("cleaning_speed", "cleaning_smoothing")
)


def cleaning_mpc_status(verbose: bool = True) -> bool:
    """cleaning MPC 를 쓸 수 있는 상태인지 확인한다. 예외 없이 안내만 한다."""
    repo = find_repo_root()
    try:
        import acados_template  # noqa: F401
        has_template = True
    except Exception:
        has_template = False
    sos = [repo / rel for rel in CLEANING_SO_REL]
    ok = has_template and all(p.exists() for p in sos)
    if verbose:
        print("acados_template :", "OK" if has_template else "없음")
        for p in sos:
            print(f"{p.name:44s}:", "OK" if p.exists() else "없음")
        if not ok:
            print("\n  아래를 먼저 실행하십시오:")
            if not has_template:
                print("    bash script/install_acados.sh")
            print("    bash script/build_cleaning_mpc.sh")
    return ok


def smoke_test() -> bool:
    """cleaning MPC 를 합성 라벨 두 개로 돌려 본다. 항목마다 PASS/FAIL 한 줄을 찍는다."""
    import numpy as np

    from trajectory_cleaning.cleaningMPC.mpc_utils import run_mpc_cleaning_pipeline
    from trajectory_cleaning.cleaningMPC.smoothing_mpc import SmoothingMPC
    from trajectory_cleaning.cleaningMPC.speed_mpc import SpeedMPC

    speed_mpc, smoothing_mpc = SpeedMPC(), SmoothingMPC()

    def straight(v):
        return np.column_stack([np.cumsum(v) * 0.1, np.zeros(80), np.zeros(80), v])

    checks = []
    # 1) 과속: 15 m/s 로 달리는 라벨, 제한 13.41 m/s(30 mph) → 끝에는 제한 아래여야 한다
    r = run_mpc_cleaning_pipeline(np.array([0, 0, 0, 15.0, 0, 0]), straight(np.full(80, 15.0)),
                                  np.full(80, 13.41), speed_mpc, smoothing_mpc)
    checks.append(("과속 라벨이 제한속도 아래로 내려온다", r.success and r.v_profile_new[-1] < 13.41))
    # 2) 정지선: 10 m/s 로 접근하고 로그는 그대로 통과 → 30 m 앞 정지선 앞에서 멈춰야 한다
    r = run_mpc_cleaning_pipeline(np.array([0, 0, 0, 10.0, 0, 0]), straight(np.full(80, 10.0)),
                                  np.full(80, np.inf), speed_mpc, smoothing_mpc, s_stop=30.0)
    x_max = r.mpc_solved_absolute_traj[:, 0].max()
    checks.append((f"정지선(30 m) 앞에서 멈춘다 (도착 {x_max:.1f} m)",
                   r.success and x_max < 30.0 and r.v_profile_new[-1] < 0.1))
    for name, ok in checks:
        print(f"  {'PASS' if ok else 'FAIL'}  {name}")
    return all(ok for _, ok in checks)


# ---------------------------------------------------------------------------
# 샘플 · 캐시
# ---------------------------------------------------------------------------


def load_samples(builder, spacing_s: float = 2.0, limit: Optional[int] = None) -> list:
    """로그들에서 spacing_s 간격으로 겹치지 않는 시나리오(= 학습 샘플)를 고른다.

    PLUTO 피처는 시나리오 첫 프레임에서 만들어지므로 샘플 하나 = 시나리오 하나다.
    nuPlan 의 timestamp_threshold_s 는 시나리오 종류별로만 솎아서, 같은 시각에 태그가 여럿이면
    같은 장면이 여러 번 나온다. 그래서 (로그, 시각) 으로 한 번 더 솎는다.

    :param limit: 고를 최대 개수. 넘으면 시간순으로 고르게 뽑는다.
    """
    import numpy as np

    from nuplan.planning.utils.multithreading.worker_sequential import Sequential

    scenarios = builder.get_scenarios(make_filter(timestamp_threshold_s=spacing_s), Sequential())
    scenarios.sort(key=lambda s: (s.log_name, s.start_time.time_us))
    picked, last = [], {}
    for s in scenarios:
        t = s.start_time.time_us * 1e-6
        if t - last.get(s.log_name, -np.inf) >= spacing_s:
            picked.append(s)
            last[s.log_name] = t
    if limit is not None and len(picked) > limit:
        idx = np.linspace(0, len(picked) - 1, limit).round().astype(int)
        picked = [picked[i] for i in idx]
    return picked


def save_feature(cache_root: Path, scenario, feature) -> Path:
    """nuPlan 캐시와 같은 배치(<log>/<type>/<token>/feature.gz)로 PLUTO 피처를 저장한다."""
    from nuplan.planning.training.preprocessing.utils.feature_cache import FeatureCachePickle

    path = Path(cache_root) / scenario.log_name / scenario.scenario_type / scenario.token / "feature"
    path.parent.mkdir(parents=True, exist_ok=True)
    FeatureCachePickle().store_computed_feature_to_folder(path, feature)
    return path.with_suffix(".gz")


# ---------------------------------------------------------------------------
# 표 · 그림
# ---------------------------------------------------------------------------

#: 검사 항목 이름과 단위. 순서는 논문 Table 2 와 같다.
CRITERIA = {
    "speed": ("제한속도", "m/s"),
    "lon_accel": ("종가속도", "m/s²"),
    "lon_jerk": ("종저크", "m/s³"),
    "lat_accel": ("횡가속도", "m/s²"),
    "jerk": ("저크 크기", "m/s³"),
    "yaw_rate": ("요레이트", "rad/s"),
    "yaw_accel": ("요가속도", "rad/s²"),
}

#: 원본은 회색(맥락), cleaning 결과는 파랑(초점). MPC 중간 단계는 주황.
RAW, CLEAN, STAGE = "#8c8c8c", "#257de0", "#f47230"
BOUND = "#444444"


def violation_table(records: Sequence[dict], key: str = "before"):
    """항목별 위반 라벨 비율 [%]. key 는 "before"(원본) 또는 "after"(cleaning 뒤)."""
    import pandas as pd

    reports = [r[key] or r["before"] for r in records]
    n = len(reports)
    rows = {name: 100.0 * sum(rep["violations"][k] for rep in reports) / n for k, (name, _) in CRITERIA.items()}
    rows["승차감(어느 하나)"] = 100.0 * sum(
        any(rep["violations"][k] for k in CRITERIA if k != "speed") for rep in reports) / n
    rows["전체(어느 하나)"] = 100.0 * sum(any(rep["violations"].values()) for rep in reports) / n
    return pd.Series(rows, name=f"{key} [%] (n={n})").round(1)


def plot_label(scenario, labels: Mapping[str, list], red: Optional[dict] = None,
               margin: float = 15.0, ax=None, title: str = ""):
    """지도 위에 라벨(후륜축 경로)을 겹쳐 그린다. red 를 주면 빨간불 lane connector 를 칠한다."""
    import matplotlib.pyplot as plt
    import numpy as np

    if ax is None:
        _, ax = plt.subplots(figsize=(6.5, 6.5))
    paths = {name: np.array([[s.rear_axle.x, s.rear_axle.y] for s in states]) for name, states in labels.items()}
    allp = np.concatenate(list(paths.values()))
    cx, cy = allp[:, 0].mean(), allp[:, 1].mean()
    half = max(np.ptp(allp[:, 0]), np.ptp(allp[:, 1])) / 2 + margin
    plot_map_background(ax, scenario.map_api, (cx, cy), half * 1.5)
    if red is not None:
        x, y = red["polygon"].exterior.xy
        ax.fill(x, y, color="#ec4647", alpha=0.35, zorder=2, label="빨간불 lane connector")
    colours = [RAW, CLEAN, STAGE]
    for i, (name, p) in enumerate(paths.items()):
        ax.plot(p[:, 0], p[:, 1], lw=2, color=colours[i % 3], label=name, zorder=3)
        ax.plot(p[-1, 0], p[-1, 1], "o", ms=8, color=colours[i % 3], zorder=4)
    anchor = scenario.initial_ego_state
    ax.plot(*anchor.car_footprint.geometry.exterior.xy, color="black", lw=1.5, zorder=4)
    ax.set_xlim(cx - half, cx + half)
    ax.set_ylim(cy - half, cy + half)
    ax.set_aspect("equal")
    ax.set_title(title or f"{scenario.scenario_type} · {scenario.token}")
    ax.legend(fontsize=8, loc="best")
    ax.grid(alpha=0.2)
    return ax


def plot_speed(reports: Mapping[str, dict], ax=None, title: str = "속도와 제한속도"):
    """시간에 따른 속도. 제한속도는 점선이다 — 라벨마다 지나는 위치가 달라 제한속도도 다르면 라벨 색으로 따로 긋는다."""
    import matplotlib.pyplot as plt
    import numpy as np

    if ax is None:
        _, ax = plt.subplots(figsize=(7, 3.5))
    colours = [RAW, CLEAN, STAGE]
    for i, (name, rep) in enumerate(reports.items()):
        ax.plot(rep["t"], rep["speed"], lw=2, color=colours[i % 3], label=name)
    first = next(iter(reports.values()))
    if all(np.array_equal(rep["limit"], first["limit"], equal_nan=True) for rep in reports.values()):
        ax.step(first["t"], first["limit"], where="post", ls="--", color=BOUND, lw=1.2, label="제한속도")
    else:
        for i, (name, rep) in enumerate(reports.items()):
            ax.step(rep["t"], rep["limit"], where="post", ls="--", color=colours[i % 3], lw=1.2,
                    label=f"제한속도 ({name} 위치)")
    last = list(reports.values())[-1]
    if last.get("recovery_s"):
        ax.axvspan(0, last["recovery_s"], color="0.85", zorder=0, label="회복 구간")
    ax.set_xlabel("t [s]")
    ax.set_ylabel("속도 [m/s]")
    ax.set_title(title)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    return ax


def plot_comfort(reports: Mapping[str, dict], keys: Sequence[str] = ("lon_accel", "lon_jerk", "lat_accel", "yaw_rate"),
                 title: str = ""):
    """승차감 항목 시계열을 항목마다 한 칸씩. 논문 기준을 점선으로 긋는다."""
    import matplotlib.pyplot as plt

    from trajectory_cleaning.label_cleaning import SPEC

    fig, axes = plt.subplots(1, len(keys), figsize=(4.2 * len(keys), 3.3))
    colours = [RAW, CLEAN, STAGE]
    for ax, k in zip(axes, keys):
        for i, (name, rep) in enumerate(reports.items()):
            ax.plot(rep["t"], rep[k], lw=1.8, color=colours[i % 3], label=name)
        for b in SPEC[k]:
            ax.axhline(b, ls="--", color=BOUND, lw=1)
        name, unit = CRITERIA[k]
        ax.set_title(f"{name} [{unit}]")
        ax.set_xlabel("t [s]")
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=8)
    if title:
        fig.suptitle(title)
    fig.tight_layout()
    return fig, axes


def plot_stages(out: dict, title: str = ""):
    """cleaning MPC 의 세 단계를 한 그림에: Stage 1 속도, 재샘플링(거리-시간), Stage 2 경로(ego 좌표)."""
    import matplotlib.pyplot as plt
    import numpy as np

    r = out["result"]
    t = np.arange(1, len(r.v_profile_new) + 1) * 0.1
    fig, axes = plt.subplots(1, 3, figsize=(16, 4))

    ax = axes[0]
    ax.plot(t, r.mpc_input_reference_trajectory_original[:, 3], color=RAW, lw=2, label="원본 속도")
    ax.step(t, out["before"]["limit"][1:], where="post", ls="--", color=BOUND, lw=1.2, label="제한속도")
    ax.plot(t, r.v_ref_clamped, color=STAGE, lw=1.5, ls=":", label="v_ref (clamp 된 추종 목표)")
    ax.plot(t, r.v_profile_new, color=CLEAN, lw=2, label="Stage 1 속도")
    ax.set_title("① Stage 1 — 속도 QP")
    ax.set_xlabel("t [s]"); ax.set_ylabel("[m/s]")

    ax = axes[1]
    # s_original 은 첫 미래 점에서 0 이다. 현재 위치(ego 원점)에서 잰 거리로 맞춘다(정지선과 같은 기준).
    d0 = float(np.hypot(*r.mpc_input_reference_trajectory_original[0, :2]))
    ax.plot(t, r.s_original + d0, color=RAW, lw=2, label="원본")
    ax.plot(t, np.cumsum(r.v_profile_new) * 0.1, color=CLEAN, lw=2, label="Stage 1")
    if out.get("s_stop") is not None:
        ax.axhline(out["s_stop"], color="#ec4647", lw=1.2, ls="--", label="정지선")
    ax.set_title("② 재샘플링 — 같은 경로, 새 시간표")
    ax.set_xlabel("t [s]"); ax.set_ylabel("진행 거리 [m]")

    ax = axes[2]
    ax.plot(*r.mpc_input_reference_trajectory_original[:, :2].T, color=RAW, lw=2, label="원본")
    ax.plot(*r.mpc_input_reference_trajectory[:, :2].T, color=STAGE, lw=1.5, ls=":", label="재샘플링")
    ax.plot(*r.mpc_solved_relative_traj[:, :2].T, color=CLEAN, lw=2, label="Stage 2")
    ax.set_title("③ Stage 2 — 경로 (ego 좌표)")
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    ax.axis("equal")

    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    if title:
        fig.suptitle(title)
    fig.tight_layout()
    return fig, axes


def plot_distributions(records: Sequence[dict], title: str = "라벨 분포 — 원본 대 cleaning"):
    """모든 샘플의 상태(샘플당 81 개)를 모아 항목별 히스토그램을 그린다. 세로축은 로그 눈금.

    속도는 "속도 - 제한속도" 로 그린다(제한속도가 있는 상태만). 점선 바깥이 위반이다.
    제목의 % 는 위반 라벨(샘플) 비율이다.
    """
    import matplotlib.pyplot as plt
    import numpy as np

    from trajectory_cleaning.label_cleaning import SPEC

    def pooled(key, which):
        reps = [(r[which] or r["before"]) for r in records]
        if key == "speed":
            vals = [rep["speed"] - rep["limit"] for rep in reps]
        else:
            vals = [rep[key] for rep in reps]
        v = np.concatenate(vals)
        return v[np.isfinite(v)]

    fig, axes = plt.subplots(2, 4, figsize=(18, 7.5))
    for ax, key in zip(axes.flat, CRITERIA):
        before, after = pooled(key, "before"), pooled(key, "after")
        lo_b, hi_b = (-np.inf, 0.0) if key == "speed" else SPEC[key]
        span = max(np.abs(np.percentile(np.concatenate([before, after]), [0.1, 99.9])).max(),
                   1.3 * max(abs(b) for b in (lo_b, hi_b) if np.isfinite(b)))
        bins = np.linspace(-span, span, 61)
        ax.hist(np.clip(before, -span, span), bins=bins, color=RAW, alpha=0.55, label="원본")
        ax.hist(np.clip(after, -span, span), bins=bins, histtype="step", lw=2, color=CLEAN, label="cleaning")
        for b in (lo_b, hi_b):
            if np.isfinite(b):
                ax.axvline(b, ls="--", color=BOUND, lw=1)
        ax.set_yscale("log")
        name, unit = CRITERIA[key]
        rate_b = 100.0 * np.mean([r["before"]["violations"][key] for r in records])
        rate_a = 100.0 * np.mean([(r["after"] or r["before"])["violations"][key] for r in records])
        xlabel = f"속도 - 제한속도 [{unit}]" if key == "speed" else f"[{unit}]"
        ax.set_title(f"{name}: 위반 라벨 {rate_b:.1f}% → {rate_a:.1f}%", fontsize=10)
        ax.set_xlabel(xlabel)
        ax.grid(alpha=0.25)
    axes.flat[0].legend(fontsize=9)
    axes.flat[-1].axis("off")
    fig.suptitle(title)
    fig.tight_layout()
    return fig, axes


def plot_violation_rates(before, after, title: str = "위반 라벨 비율"):
    """violation_table 두 개(원본·cleaning)를 가로 막대로 나란히 그린다."""
    import matplotlib.pyplot as plt
    import numpy as np

    names = list(before.index)
    y = np.arange(len(names))
    fig, ax = plt.subplots(figsize=(8, 0.45 * len(names) + 1.2))
    ax.barh(y - 0.2, before.values, height=0.38, color=RAW, label="원본")
    ax.barh(y + 0.2, after.values, height=0.38, color=CLEAN, label="cleaning")
    for yi, b, a in zip(y, before.values, after.values):
        ax.text(b + 0.3, yi - 0.2, f"{b:.1f}", va="center", fontsize=8, color="#333333")
        ax.text(a + 0.3, yi + 0.2, f"{a:.1f}", va="center", fontsize=8, color="#333333")
    ax.set_yticks(y)
    ax.set_yticklabels(names)
    ax.invert_yaxis()
    ax.set_xlabel("위반 라벨 [%]")
    ax.set_title(title)
    ax.grid(axis="x", alpha=0.3)
    ax.legend(fontsize=9)
    fig.tight_layout()
    return fig, ax
