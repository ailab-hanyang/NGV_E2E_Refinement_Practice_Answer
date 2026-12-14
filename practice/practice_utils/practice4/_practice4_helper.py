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

    # src/lib 의 nuplan, trajectory_cleaning 은 최상위 패키지로 import 한다.
    # nuplan_env.sh 와 같은 순서: src/lib, 저장소 루트.
    for path in (repo, repo / "src/lib"):
        if str(path) in sys.path:
            sys.path.remove(str(path))
        sys.path.insert(0, str(path))

    # §0에서 설치한 acados를 커널 재시작 뒤 바로 찾게 한다. acados 는 실습 3 의 refinement MPC 와 함께 쓴다.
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
        # 올리면 이 실습에서 같이 쓰는 torch(학습 샘플 생성)의 BLAS 호출을 가로채 segfault 가 난다(aarch64 에서 확인).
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


def _log_ticks(ax) -> None:
    """로그 눈금(10⁻⁴ 등)을 한글 폰트가 아니라 수식 폰트로 쓴다.

    기본 로그 눈금은 한글 폰트로 그려지는데, NanumGothic 같은 한글 폰트에는 마이너스(−, U+2212)가
    없어 "does not have a glyph for '\\u2212'" 경고가 나고 지수의 − 가 빠진다.
    `axes.unicode_minus` 는 로그 눈금에는 듣지 않는다. `set_yscale("log")` 뒤에 부른다.
    """
    from matplotlib.ticker import LogFormatterSciNotation

    class _MathFont(LogFormatterSciNotation):
        def __call__(self, x, pos=None):
            return super().__call__(x, pos).replace(r"\mathdefault", "")

    ax.yaxis.set_major_formatter(_MathFont())
    ax.yaxis.set_minor_formatter(_MathFont(labelOnlyBase=False))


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


def load_filter(name: str, **overrides):
    """config/scenario_filter/<name>.yaml 을 ScenarioFilter 로 읽는다. overrides 로 필드를 바꿀 수 있다."""
    from omegaconf import OmegaConf

    cfg = OmegaConf.to_container(OmegaConf.load(find_repo_root() / f"config/scenario_filter/{name}.yaml"))
    for key in ("_target_", "_convert_"):
        cfg.pop(key, None)
    cfg.update(overrides)
    return make_filter(**cfg)


def load_samples(builder, scenario_filter, seed: int = 0) -> list:
    """scenario_filter 로 시나리오(= 학습 샘플)를 고른다.

    학습 샘플은 시나리오 첫 프레임에서 만들어지므로 샘플 하나 = 시나리오 하나다.
    nuPlan 의 timestamp_threshold_s 는 시나리오 종류별로만 솎아서, 같은 시각에 태그가 여럿이면
    같은 장면이 여러 번 나온다. 그래서 (로그, 시각) 으로 한 번 더 솎는다.
    limit_total_scenarios 는 그 뒤에 적용한다. shuffle 이면 seed 를 고정해 무작위로, 아니면 시간순으로
    고르게 뽑는다(nuPlan 은 seed 없이 unknown 타입부터 버린다).
    """
    import dataclasses
    import math
    import random

    import numpy as np

    from nuplan.planning.utils.multithreading.worker_sequential import Sequential

    limit, spacing = scenario_filter.limit_total_scenarios, scenario_filter.timestamp_threshold_s or 0.0
    scenarios = builder.get_scenarios(
        dataclasses.replace(scenario_filter, limit_total_scenarios=None, shuffle=False), Sequential())
    scenarios.sort(key=lambda s: (s.log_name, s.start_time.time_us, s.token))
    picked, last, seen = [], {}, set()
    for s in scenarios:
        t = s.start_time.time_us * 1e-6
        if s.token in seen or t - last.get(s.log_name, -np.inf) < spacing:
            continue
        picked.append(s)
        seen.add(s.token)
        last[s.log_name] = t
    if limit is not None:
        k = limit if isinstance(limit, int) else math.ceil(limit * len(picked))
        if k < len(picked):
            if scenario_filter.shuffle:
                keep = set(random.Random(seed).sample(range(len(picked)), k))
            else:
                keep = set(np.linspace(0, len(picked) - 1, k).round().astype(int))
            picked = [s for i, s in enumerate(picked) if i in keep]
    return picked


def save_feature(cache_root: Path, scenario, feature) -> Path:
    """nuPlan 캐시와 같은 배치(<log>/<type>/<token>/feature.gz)로 학습 샘플(피처)을 저장한다."""
    from nuplan.planning.training.preprocessing.utils.feature_cache import FeatureCachePickle

    path = Path(cache_root) / scenario.log_name / scenario.scenario_type / scenario.token / "feature"
    path.parent.mkdir(parents=True, exist_ok=True)
    FeatureCachePickle().store_computed_feature_to_folder(path, feature)
    return path.with_suffix(".gz")


# ---------------------------------------------------------------------------
# 표 · 그림
# ---------------------------------------------------------------------------

#: 검사 항목 이름과 단위. 순서는 label_cleaning.SPEC 과 같다.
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
    rows["신호 인과성"] = 100.0 * sum(red_light(r, key) for r in records) / n
    rows["전체(어느 하나)"] = 100.0 * sum(has_problem(r, key) for r in records) / n
    return pd.Series(rows, name=f"{key} [%] (n={n})").round(1)


def red_light(record: dict, key: str = "before") -> bool:
    """신호 인과성 문제가 있나. after 는 고친 라벨로 다시 만든 학습 마스크(clean_mask)로 본다 — 같은 규칙이다."""
    if key == "after" and "clean_mask" in record:
        return not record["clean_mask"].all()
    return record["red"] is not None and record["red"]["enters"]


def has_problem(record: dict, key: str = "before") -> bool:
    """판정 기준 위반이나 신호 인과성 문제가 하나라도 있나."""
    return any((record[key] or record["before"])["violations"].values()) or red_light(record, key)


def mark_seconds(ax, path, colour, step: int = 10, dt: float = 0.1, merge: float = 1.0):
    """0.1 s 간격 경로에 1 s 마다 점과 시각을 찍는다. 거의 같은 자리(merge m 안)에 머문 시각은 "0–2 s" 처럼 묶는다."""
    import numpy as np

    groups = []
    for k in range(0, len(path), step):
        if groups and np.hypot(*(path[k] - path[groups[-1][0]])) < merge:
            groups[-1].append(k)
        else:
            groups.append([k])
    overall = path[-1] - path[0]
    for j, g in enumerate(groups):
        k = g[0]
        x, y = path[k]
        ax.plot(x, y, "o", ms=6, mfc="white", mec=colour, mew=1.6, zorder=5)
        text = f"{k * dt:.0f} s" if len(g) == 1 else f"{k * dt:.0f}–{g[-1] * dt:.0f} s"

        # 글자는 경로에 수직으로, 이웃한 점과 번갈아 반대쪽에 둔다(경로 · 이웃 글자와 겹치지 않게)
        d = path[min(k + 1, len(path) - 1)] - path[max(k - 1, 0)]
        if np.hypot(*d) < 1e-6:
            d = overall if np.hypot(*overall) > 1e-6 else np.array([1.0, 0.0])
        ox, oy = 9 * np.array([-d[1], d[0]]) / np.hypot(*d) * (1 if j % 2 == 0 else -1)
        ha = "left" if ox > 3 else "right" if ox < -3 else "center"
        va = "bottom" if oy > 3 else "top" if oy < -3 else "center"
        ax.annotate(text, (x, y), xytext=(ox, oy), textcoords="offset points", ha=ha, va=va,
                    fontsize=8, color="0.15", zorder=6,
                    bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.85))


def plot_label(scenario, labels: Mapping[str, list], red: Optional[dict] = None,
               margin: float = 15.0, ax=None, title: str = "", time_marks: bool = False):
    """지도 위에 라벨(후륜축 경로)을 겹쳐 그린다. red 를 주면 빨간불 lane connector 를 칠한다.

    time_marks=True 이면 라벨마다 1 s 마다의 위치와 시각을 찍는다(라벨은 현재 상태부터 0.1 s 간격).
    """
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
        if time_marks:
            mark_seconds(ax, p, colours[i % 3])
    anchor = scenario.initial_ego_state
    ax.plot(*anchor.car_footprint.geometry.exterior.xy, color="black", lw=1.5, zorder=4)
    ax.set_xlim(cx - half, cx + half)
    ax.set_ylim(cy - half, cy + half)
    ax.set_aspect("equal")
    ax.set_title(title or f"{scenario.scenario_type} · {scenario.token}")
    ax.legend(fontsize=8, loc="best")
    ax.grid(alpha=0.2)
    return ax


def light_status_series(scenario, connector_id, horizon: float = 8.0, dt: float = 0.1):
    """lane connector 하나의 신호 상태를 현재부터 horizon 까지 dt 간격으로 읽는다.

    :return: t [N+1], status [N+1] — "RED" · "YELLOW" · "GREEN" · "UNKNOWN", 그 시각 기록이 없으면 None
    """
    import numpy as np

    n = int(round(horizon / dt))
    frames = [list(scenario.get_traffic_light_status_at_iteration(0))]
    frames += [s.traffic_lights for s in scenario.get_future_traffic_light_status_history(0, horizon, n)]
    status = [next((tl.status.name for tl in f if str(tl.lane_connector_id) == str(connector_id)), None)
              for f in frames]
    return np.arange(len(status)) * dt, status


def shade_red(ax, t, status, dt: float = 0.1, colour: str = "#fbd3dc"):
    """status 가 RED 인 시간 구간을 연한 분홍 배경으로 칠한다(그 시각부터 다음 기록까지 같은 상태로 본다)."""
    import numpy as np

    red = np.array([s == "RED" for s in status], dtype=int)
    edges = np.flatnonzero(np.diff(np.r_[0, red, 0]))
    for k, (a, b) in enumerate(zip(edges[::2], edges[1::2])):
        ax.axvspan(t[a], min(t[b - 1] + dt, t[-1]), color=colour, zorder=0, lw=0,
                   label="빨간불인 시간" if k == 0 else None)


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
    """승차감 항목 시계열을 항목마다 한 칸씩. 판정 기준을 점선으로 긋는다."""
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
    """cleaning MPC 의 세 단계를 한 그림에: SpeedMPC 속도, 재샘플링(거리-시간), SmoothingMPC 경로(ego 좌표)."""
    import matplotlib.pyplot as plt
    import numpy as np

    r = out["result"]
    t = np.arange(1, len(r.v_profile_new) + 1) * 0.1
    fig, axes = plt.subplots(1, 3, figsize=(16, 4))

    ax = axes[0]
    ax.plot(t, r.mpc_input_reference_trajectory_original[:, 3], color=RAW, lw=2, label="원본 속도")
    ax.step(t, out["before"]["limit"][1:], where="post", ls="--", color=BOUND, lw=1.2, label="제한속도")
    ax.plot(t, r.v_ref_clamped, color=STAGE, lw=1.5, ls=":", label="v_ref (clamp 된 추종 목표)")
    ax.plot(t, r.v_profile_new, color=CLEAN, lw=2, label="SpeedMPC 속도")
    ax.set_title("① SpeedMPC — 속도 QP")
    ax.set_xlabel("t [s]"); ax.set_ylabel("[m/s]")

    ax = axes[1]
    # s_original 은 첫 미래 점에서 0 이다. 현재 위치(ego 원점)에서 잰 거리로 맞춘다(정지선과 같은 기준).
    d0 = float(np.hypot(*r.mpc_input_reference_trajectory_original[0, :2]))
    ax.plot(t, r.s_original + d0, color=RAW, lw=2, label="원본")
    ax.plot(t, np.cumsum(r.v_profile_new) * 0.1, color=CLEAN, lw=2, label="SpeedMPC")
    if out.get("s_stop") is not None:
        ax.axhline(out["s_stop"], color="#ec4647", lw=1.2, ls="--", label="정지선")
    ax.set_title("② 재샘플링 — 같은 경로, 새 시간표")
    ax.set_xlabel("t [s]"); ax.set_ylabel("진행 거리 [m]")

    ax = axes[2]
    ax.plot(*r.mpc_input_reference_trajectory_original[:, :2].T, color=RAW, lw=2, label="원본")
    ax.plot(*r.mpc_input_reference_trajectory[:, :2].T, color=STAGE, lw=1.5, ls=":", label="재샘플링")
    ax.plot(*r.mpc_solved_relative_traj[:, :2].T, color=CLEAN, lw=2, label="SmoothingMPC")
    ax.set_title("③ SmoothingMPC — 경로 (ego 좌표)")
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
        _log_ticks(ax)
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


# ---------------------------------------------------------------------------
# MPC 최적화 중간 결과 (§4.3 SpeedMPC, §4.4 SmoothingMPC)
# ---------------------------------------------------------------------------

#: acados get_residuals() 의 순서: [stationarity, equality, inequality, complementarity]
RESIDUALS = ("최적성", "동역학", "제약 위반", "상보성")


def set_qp_iter_max(solver, n: int) -> None:
    """QP solver(HPIPM) 의 반복 횟수 상한을 바꾼다.

    acados 파이썬 options_set() 은 이 옵션을 받지 않지만, C 쪽 ocp_nlp_solver_opts_set() 은
    "qp_" 로 시작하는 옵션을 QP solver 로 넘긴다. 그래서 C 함수를 직접 부른다.
    """
    from ctypes import byref, c_int

    lib = solver._AcadosOcpSolver__acados_lib
    lib.ocp_nlp_solver_opts_set(solver.nlp_config, solver.nlp_opts, b"qp_iter_max", byref(c_int(int(n))))


def speed_iterates(speed_mpc, prep: dict, steps: Sequence[int]) -> list:
    """SpeedMPC QP 를 내부점 반복 n 번에서 끊어 푼 해들. n = 0 은 초기 추정값(warm start)이다.

    SpeedMPC.solve() 의 첫 풀이(위치 보정 전)와 같은 문제다: set_bounds → set_warm_start →
    set_reference → solve_qp. 매번 solver.reset() 으로 앞 풀이의 흔적을 지우고, 끝나면 반복 상한을 되돌린다.
    cost · 잔차는 acados 가 그 해에서 계산한 값이다.

    :return: [{"iter", "status", "cost", "residuals"(최적성·동역학·제약 위반·상보성), "s", "v", "a", "jerk", "v_upper"}]
    """
    import numpy as np

    sp = speed_mpc
    a0 = sp.clamp_initial_acceleration(prep["v0"], prep["a0"])
    v_upper, _, _ = sp.stage_bounds(prep["v0"], a0, prep["effective_limit"])
    s_cap = 1e10 if prep["s_stop"] is None else float(prep["s_stop"])
    X0, U0 = sp.warm_start(prep["v0"], a0, prep["v_ref_clamped"], v_upper, v_upper)
    out = []
    try:
        for n in [0, *steps]:
            sp.solver.reset()
            sp.set_bounds(prep["v0"], a0, v_upper, s_cap)
            sp.set_warm_start(X0, U0)
            sp.set_reference(prep["v_ref_clamped"])
            status = None
            if n > 0:
                set_qp_iter_max(sp.solver, n)
                status, _ = sp.solve_qp()
            X = np.array([sp.solver.get(i, "x") for i in range(sp.T + 1)])
            U = np.array([sp.solver.get(i, "u")[0] for i in range(sp.T)])
            out.append({"iter": n, "status": status, "cost": float(sp.solver.get_cost()),
                        "residuals": np.array(sp.solver.get_residuals(recompute=True)),
                        "s": X[1:, 0], "v": X[1:, 1], "a": X[1:, 2], "jerk": U, "v_upper": v_upper})
    finally:
        set_qp_iter_max(sp.solver, sp.qp_solver_iter_max)
    return out


def path_iterates(smoothing_mpc, x0, x_ref, speed_limits, steps: Sequence[int]) -> list:
    """SmoothingMPC SQP 를 n 번 반복에서 끊어 푼 해들. n = 0 은 초기 추정값(warm start)이다.

    SmoothingMPC.solve() 와 같은 전처리 뒤 solve_sqp() 를 부른다. 매번 solver.reset() 으로 앞 풀이의
    흔적을 지우고, 끝나면 반복 상한을 되돌린다.

    :return: [{"iter", "status", "cost", "residuals", "x" [T,6], "u" [T,2]}] — x 는 ego 기준 좌표
    """
    import numpy as np

    sm = smoothing_mpc
    states, controls = sm.warm_start_guess(x_ref)
    max_iter = sm.ocp.solver_options.nlp_solver_max_iter
    out = []
    try:
        for n in [0, *steps]:
            sm.solver.reset()
            sm.set_initial_state(x0)
            sm.set_stage_constraints(x_ref)
            sm.set_parameters(x0, x_ref, speed_limits)
            sm.set_warm_start(x0, states, controls)
            status = None
            if n > 0:
                sm.solver.options_set("max_iter", int(n))
                status, _ = sm.solve_sqp()
            u, x = sm.extract()
            out.append({"iter": n, "status": status, "cost": float(sm.solver.get_cost()),
                        "residuals": np.array(sm.solver.get_residuals(recompute=True)), "x": x, "u": u})
    finally:
        sm.solver.options_set("max_iter", max_iter)
    return out


def iterate_table(iters: Sequence[dict]):
    """반복마다 cost 와 acados 잔차를 표로."""
    import pandas as pd

    rows = [{"반복": it["iter"], "cost": it["cost"],
             **{name: it["residuals"][k] for k, name in enumerate(RESIDUALS)}} for it in iters]
    return pd.DataFrame(rows).set_index("반복")


def plot_convergence(iters: Sequence[dict], title: str = ""):
    """반복마다 cost(왼쪽)와 잔차(오른쪽, 로그 눈금). 눈금이 달라 두 칸으로 나눈다."""
    import matplotlib.pyplot as plt
    import numpy as np

    n = [it["iter"] for it in iters]
    fig, axes = plt.subplots(1, 2, figsize=(13, 3.6))
    axes[0].plot(n, [it["cost"] for it in iters], "o-", color=CLEAN, lw=2, ms=5)
    axes[0].set_title("cost")
    for k, colour in ((1, STAGE), (0, CLEAN), (3, "#8f5bd6")):
        r = np.maximum([it["residuals"][k] for it in iters], 1e-12)   # 0 은 로그 눈금에 못 그려 1e-12 로 둔다
        axes[1].semilogy(n, r, "o-", color=colour, lw=2, ms=5, label=f"{RESIDUALS[k]} 잔차")
    _log_ticks(axes[1])
    axes[1].set_title("잔차 — 0 에 가까울수록 해의 조건을 만족한다")
    axes[1].legend(fontsize=8)
    from matplotlib.ticker import MaxNLocator

    for ax in axes:
        ax.set_xlabel("반복 횟수")
        ax.xaxis.set_major_locator(MaxNLocator(integer=True))
        ax.grid(alpha=0.3)
    if title:
        fig.suptitle(title)
    fig.tight_layout()
    return fig, axes


def plot_speed_reference(prep: dict, limit_time, title: str = ""):
    """SpeedMPC 전처리 두 칸 — 왼쪽: 속도 상한 만들기, 오른쪽: 추종 목표 만들기."""
    import matplotlib.pyplot as plt
    import numpy as np

    v_label = prep["reference"][:, 3]
    t = np.arange(1, len(v_label) + 1) * 0.1
    show = lambda y: np.where(np.asarray(y) < 1e3, y, np.nan)   # 제한속도 없음(inf · 1e10)은 그리지 않는다
    fig, axes = plt.subplots(1, 2, figsize=(14, 4.2), sharey=True)
    ax = axes[0]
    ax.step(t, show(limit_time), where="post", color=RAW, lw=2, label="제한속도 (원본 라벨이 그 시각에 있던 위치)")
    ax.plot(t, show(prep["limit_position"]), color=STAGE, lw=1.5, ls=":", label="③-1 그 시각에 있을 위치의 제한속도 - 여유")
    ax.plot(t, show(prep["limit_swept"]), color=STAGE, lw=1.5, label="③-2 backward sweep")
    ax.plot(t, show(prep["effective_limit"]), color=BOUND, lw=1.5, ls="--", label="③-3 forward pass 로 다시 읽은 최종 상한")
    ax.set_title("속도 상한 만들기")
    ax = axes[1]
    ax.plot(t, v_label, color=RAW, lw=2, label="원본 라벨 속도")
    ax.plot(t, show(prep["effective_limit"]), color=BOUND, lw=1.2, ls="--", label="최종 상한")
    ax.plot(t, prep["v_min_forward"], color=STAGE, lw=1.5, label="제동 하한 (forward pass)")
    ax.plot(t, prep["v_ref_clamped"], color=CLEAN, lw=2, label="추종 목표 v_ref")
    ax.set_title("추종 목표 만들기")
    for ax in axes:
        ax.set_xlabel("t [s]")
        ax.set_ylabel("속도 [m/s]")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    if title:
        fig.suptitle(title)
    fig.tight_layout()
    return fig, axes


def plot_speed_setup(v_ref, v_upper, v_f_braking, X, title: str = "solver 에 넣는 값"):
    """단계별 속도 상한 · 최대 제동 속도 · 초기 추정값을 한 칸에."""
    import matplotlib.pyplot as plt
    import numpy as np

    t = np.arange(1, len(v_ref) + 1) * 0.1
    fig, ax = plt.subplots(figsize=(8, 4))
    ax.plot(t, v_ref, color=CLEAN, lw=1.5, label="추종 목표 v_ref (cost)")
    ax.step(t, np.where(v_upper < 1e3, v_upper, np.nan), where="post", color=BOUND, lw=1.2, ls="--",
            label="속도 상한 v_upper (hard 제약)")
    ax.plot(t, v_f_braking, color=STAGE, lw=1.2, ls=":", label="최대 제동으로 내려갈 수 있는 속도")
    ax.plot(t, X[1:, 1], color=RAW, lw=2, label="초기 추정값 (warm start)")
    ax.set_xlabel("t [s]")
    ax.set_ylabel("속도 [m/s]")
    ax.set_title(title)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    return fig, ax


def plot_speed_step(original, previous, current, title: str, names=("원본", "이전 단계", "이번 단계"),
                    extra: Optional[dict] = None):
    """속도를 바꾸는 한 단계 — 원본 · 이전 단계 · 이번 단계를 겹치고, 아래 칸에 이번 단계가 바꾼 양을 그린다.

    이번 단계가 바꾼 단계는 위 칸에 옅게 칠한다. 이전 단계가 원본과 같으면 이전 단계 선은 생략한다.
    제한속도 없음(inf · 1e10)은 그리지 않는다. extra = {이름: 배열} 은 참고선(점선)으로 더한다.
    """
    import matplotlib.pyplot as plt
    import numpy as np

    show = lambda y: np.where(np.asarray(y, dtype=float) < 1e3, y, np.nan)
    orig, prev, cur = show(original), show(previous), show(current)
    t = np.arange(1, len(cur) + 1) * 0.1
    both_none = np.isnan(prev) & np.isnan(cur)
    diff = np.where(both_none, 0.0, cur - prev)                     # 한쪽만 '제한 없음'이면 nan = 바뀜
    changed = ~(np.abs(diff) < 1e-9)
    same_as_orig = np.array_equal(np.isnan(orig), np.isnan(prev)) and np.allclose(orig[~np.isnan(orig)],
                                                                                 prev[~np.isnan(prev)])

    fig, (ax, ax_d) = plt.subplots(2, 1, figsize=(10, 4.8), sharex=True, gridspec_kw={"height_ratios": [3, 1.2]})
    edges = np.flatnonzero(np.diff(np.r_[0, changed.astype(int), 0]))   # 바뀐 단계를 이어진 구간으로 묶는다
    for k, (i, j) in enumerate(zip(edges[::2], edges[1::2])):
        ax.axvspan(t[i] - 0.05, t[j - 1] + 0.05, color=CLEAN, alpha=0.08, lw=0, label="바뀐 단계" if k == 0 else None)
    ax.plot(t, orig, color=RAW, lw=2.5, label=f"{names[0]} (= {names[1]})" if same_as_orig else names[0])
    if not same_as_orig:
        ax.plot(t, prev, color=STAGE, lw=1.8, ls="--", label=names[1])
    ax.plot(t, cur, color=CLEAN, lw=2, label=names[2])
    for (name, y), ls in zip((extra or {}).items(), ("--", ":", "-.")):
        ax.plot(t, show(y), color=BOUND, lw=1, ls=ls, label=name)
    ax.set_ylabel("속도 [m/s]")
    ax.legend(fontsize=8, loc="best")
    n = int(changed.sum())
    big = np.nanmax(np.abs(diff)) if n else 0.0
    ax.set_title(f"{title}\n바뀐 단계 {n} / {len(cur)}" + (f" · 가장 크게 바뀐 양 {big:.2f} m/s" if n else ""), fontsize=11)

    ax_d.axhline(0, color=BOUND, lw=0.8)
    ax_d.fill_between(t, np.nan_to_num(diff), 0, step="mid", color=CLEAN, alpha=0.5, lw=0)
    if not n:
        ax_d.text(0.5, 0.5, "바뀐 단계 없음", transform=ax_d.transAxes, ha="center", va="center", color=BOUND)
    ax_d.set_ylabel("이번 - 이전\n[m/s]", fontsize=9)
    ax_d.set_xlabel("t [s]")
    for a in (ax, ax_d):
        a.grid(alpha=0.3)
    fig.tight_layout()
    return fig, (ax, ax_d)


def plot_speed_iterates(iters: Sequence[dict], v_ref, show: Optional[Sequence[int]] = None, cols: int = 4,
                        s_stop: Optional[float] = None):
    """반복마다 속도 프로파일 한 칸씩. 제목에 그 반복의 cost 와 동역학 잔차를 적는다.

    s_stop 을 주면 아래 줄에 진행 거리와 정지선을 함께 그린다.
    """
    import matplotlib.pyplot as plt
    import numpy as np

    sel = [it for it in iters if show is None or it["iter"] in show]
    rows = -(-len(sel) // cols)
    per = 2 if s_stop is not None else 1
    fig, axes = plt.subplots(rows * per, cols, figsize=(4.2 * cols, 3.0 * rows * per), sharex=True, squeeze=False)
    t = np.arange(1, len(v_ref) + 1) * 0.1
    vmax = max(np.nanmax(v_ref), max(np.max(it["v"]) for it in sel)) * 1.1 + 0.5
    for k, it in enumerate(sel):
        r, c = divmod(k, cols)
        ax = axes[r * per, c]
        ax.plot(t, v_ref, color=RAW, lw=1.5, label="추종 목표 v_ref")
        ax.step(t, np.where(it["v_upper"] < 1e3, it["v_upper"], np.nan), where="post", ls="--", color=BOUND,
                lw=1, label="속도 상한")
        ax.plot(t, it["v"], color=CLEAN, lw=2, label="이 반복의 해")
        name = "초기 추정값" if it["iter"] == 0 else f"반복 {it['iter']}"
        ax.set_title(f"{name} | cost {it['cost']:.1f} | 동역학 잔차 {it['residuals'][1]:.1e}", fontsize=9)
        ax.set_ylim(min(0, np.min(it["v"])) - 0.2, vmax)
        ax.grid(alpha=0.3)
        if c == 0:
            ax.set_ylabel("속도 [m/s]")
        if s_stop is not None:
            ax = axes[r * per + 1, c]
            ax.plot(t, it["s"], color=CLEAN, lw=2, label="진행 거리 s")
            ax.axhline(s_stop, color="#ec4647", lw=1.2, ls="--", label="정지선 s_stop")
            ax.grid(alpha=0.3)
            if c == 0:
                ax.set_ylabel("진행 거리 [m]")
    for ax in axes[-1]:
        ax.set_xlabel("t [s]")
    for k in range(len(sel), rows * cols):
        r, c = divmod(k, cols)
        for p in range(per):
            axes[r * per + p, c].axis("off")
    axes[0, 0].legend(fontsize=8)
    if s_stop is not None:
        axes[1, 0].legend(fontsize=8)
    fig.tight_layout()
    return fig, axes


def lateral_offset(points, path) -> "np.ndarray":
    """points [M, 2] 가 path [N, 2] 에서 옆으로 떨어진 거리 [m] (왼쪽 +). 가장 가까운 선분 기준."""
    import numpy as np

    a, b = path[:-1], path[1:]
    ab = b - a
    L2 = np.maximum((ab ** 2).sum(1), 1e-12)
    out = np.zeros(len(points))
    for i, p in enumerate(points):
        u = np.clip(((p - a) * ab).sum(1) / L2, 0.0, 1.0)
        q = a + u[:, None] * ab
        k = int(np.argmin(((p - q) ** 2).sum(1)))
        cross = ab[k, 0] * (p[1] - a[k, 1]) - ab[k, 1] * (p[0] - a[k, 0])
        out[i] = np.sign(cross) * np.sqrt(((p - q[k]) ** 2).sum())
    return out


def path_comfort(x, wheel_base: float) -> dict:
    """SmoothingMPC 상태 [x, y, yaw, v, ax, delta] 에서 요레이트 v·tanδ/L 와 횡가속도 v²·tanδ/L."""
    import numpy as np

    yaw_rate = x[:, 3] * np.tan(x[:, 5]) / wheel_base
    return {"yaw_rate": yaw_rate, "lat_accel": x[:, 3] * yaw_rate}


def plot_path_iterates(iters: Sequence[dict], x_ref, wheel_base: float, show: Optional[Sequence[int]] = None):
    """반복마다 한 열: 위는 횡가속도, 아래는 기준 경로에서 옆으로 떨어진 거리. 제목에 cost.

    기준 횡가속도는 재샘플링한 기준 궤적의 v · (heading 변화율) 이다.
    """
    import matplotlib.pyplot as plt
    import numpy as np

    from trajectory_cleaning.label_cleaning import SPEC

    sel = [it for it in iters if show is None or it["iter"] in show]
    t = np.arange(1, len(x_ref) + 1) * 0.1
    ay_ref = x_ref[:, 3] * np.gradient(np.unwrap(x_ref[:, 2]), 0.1)
    ref_xy = np.vstack([[0.0, 0.0], x_ref[:, :2]])
    fig, axes = plt.subplots(2, len(sel), figsize=(3.6 * len(sel), 6), sharex=True, sharey="row", squeeze=False)
    for c, it in enumerate(sel):
        ax = axes[0, c]
        ax.plot(t, ay_ref, color=RAW, lw=1.5, label="기준 궤적")
        ax.plot(t, path_comfort(it["x"], wheel_base)["lat_accel"], color=CLEAN, lw=2, label="이 반복의 해")
        for b in SPEC["lat_accel"]:
            ax.axhline(b, ls="--", color=BOUND, lw=1)
        name = "초기 추정값" if it["iter"] == 0 else f"반복 {it['iter']}"
        ax.set_title(f"{name} | cost {it['cost']:.1f}", fontsize=9)
        ax.grid(alpha=0.3)
        ax = axes[1, c]
        ax.plot(t, lateral_offset(it["x"][:, :2], ref_xy), color=CLEAN, lw=2)
        ax.axhline(0, color=RAW, lw=1)
        ax.set_xlabel("t [s]")
        ax.grid(alpha=0.3)
    axes[0, 0].set_ylabel("횡가속도 [m/s²]")
    axes[1, 0].set_ylabel("기준 경로에서 옆으로 [m]")
    axes[0, 0].legend(fontsize=8)
    fig.tight_layout()
    return fig, axes


def plot_resample(reference, resampled, current_state, title: str = "재샘플링 — 같은 경로, 새 시간표"):
    """왼쪽: 진행 거리-시간. 오른쪽: ego 기준 경로 위에 1 s 마다 찍은 점(간격이 곧 속도다)."""
    import matplotlib.pyplot as plt
    import numpy as np

    from trajectory_cleaning.cleaningMPC.mpc_utils import compute_arc_length, to_ego_frame

    t = np.arange(1, len(reference) + 1) * 0.1
    fig, axes = plt.subplots(1, 2, figsize=(14, 4.2))
    ax = axes[0]
    ax.plot(t, compute_arc_length(reference), color=RAW, lw=2, label="원본 라벨")
    ax.plot(t, compute_arc_length(resampled), color=CLEAN, lw=2, label="재샘플링")
    ax.set_xlabel("t [s]")
    ax.set_ylabel("첫 미래 점부터 간 거리 [m]")
    ax = axes[1]
    ref_e, res_e = to_ego_frame(reference, current_state), to_ego_frame(resampled, current_state)
    ax.plot(*ref_e[:, :2].T, color=RAW, lw=1, zorder=1)
    ax.plot(*ref_e[9::10, :2].T, "o", color=RAW, ms=9, label="원본 라벨 (1 s 마다)")
    ax.plot(*res_e[9::10, :2].T, "o", color=CLEAN, ms=5, label="재샘플링 (1 s 마다)")
    ax.set_xlabel("x [m] (ego 기준)")
    ax.set_ylabel("y [m]")
    ax.axis("equal")
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.suptitle(title)
    fig.tight_layout()
    return fig, axes


def plot_speed_solution(prep: dict, v, a, jerk, v_ref_used, speed_mpc, title: str = ""):
    """SpeedMPC 해 세 칸 — 속도(추종 목표·위치 보정한 목표·상한과 함께), 가속도, 저크. 점선이 hard 제약이다."""
    import matplotlib.pyplot as plt
    import numpy as np

    t = np.arange(1, len(v) + 1) * 0.1
    lim = np.where(prep["effective_limit"] < 1e3, prep["effective_limit"], np.nan)
    fig, axes = plt.subplots(1, 3, figsize=(16, 3.8))
    ax = axes[0]
    ax.plot(t, prep["v_ref_clamped"], color=RAW, lw=1.5, label="추종 목표 v_ref (전처리)")
    if not np.array_equal(v_ref_used, prep["v_ref_clamped"]):
        ax.plot(t, v_ref_used, color=STAGE, lw=1.5, label="위치 보정한 v_ref")
    ax.plot(t, lim, color=BOUND, lw=1.2, ls="--", label="최종 상한")
    ax.plot(t, v, color=CLEAN, lw=2, label="SpeedMPC 해")
    ax.set_title("속도 [m/s]")
    ax.legend(fontsize=8)
    axes[1].plot(t, a, color=CLEAN, lw=2)
    for b in (speed_mpc.min_acceleration, speed_mpc.max_acceleration):
        axes[1].axhline(b, ls="--", color=BOUND, lw=1)
    axes[1].set_title("가속도 [m/s²]")
    axes[2].step(t - 0.1, jerk, where="post", color=CLEAN, lw=2)
    for b in (-speed_mpc.max_jerk, speed_mpc.max_jerk):
        axes[2].axhline(b, ls="--", color=BOUND, lw=1)
    axes[2].set_title("저크 [m/s³]")
    for ax in axes:
        ax.set_xlabel("t [s]")
        ax.grid(alpha=0.3)
    if title:
        fig.suptitle(title)
    fig.tight_layout()
    return fig, axes


def plot_path_setup(x_ref, states, title: str = "SmoothingMPC 전처리"):
    """왼쪽: ego 기준 좌표의 기준 궤적(1 s 마다 점). 오른쪽: 초기 추정 조향각."""
    import matplotlib.pyplot as plt
    import numpy as np

    t = np.arange(1, len(x_ref) + 1) * 0.1
    fig, axes = plt.subplots(1, 2, figsize=(14, 4.2))
    ax = axes[0]
    ax.plot(*x_ref[:, :2].T, color=RAW, lw=2, label="기준 궤적 (SpeedMPC + 재샘플링)")
    ax.plot(*x_ref[9::10, :2].T, "o", color=RAW, ms=6)
    ax.plot(0, 0, "s", color="black", ms=8, label="현재 후륜축 (원점)")
    ax.set_xlabel("x [m] (현재 진행 방향)")
    ax.set_ylabel("y [m]")
    ax.axis("equal")
    ax.legend(fontsize=8)
    axes[1].plot(t, np.rad2deg(states[:, 5]), color=STAGE, lw=2)
    axes[1].set_xlabel("t [s]")
    axes[1].set_ylabel("조향각 [deg]")
    axes[1].set_title("초기 추정 조향각 δ = 요레이트 · L / v")
    for ax in axes:
        ax.grid(alpha=0.3)
    fig.suptitle(title)
    fig.tight_layout()
    return fig, axes
