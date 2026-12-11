"""실습 4 의 문제 토큰 필터(config/scenario_filter/practice4_problem_scenarios.yaml)를 만든다.

data/db/test 의 로그 전체를 practice4_random_scenarios 와 같은 간격으로 훑어, 라벨이 판정
기준을 넘거나(과속 · 승차감) 빨간불 lane connector 로 들어가는(신호 인과성) 시나리오의 토큰만 모은다.
데이터를 바꾸면 다시 실행한다. 저장소 루트에서 실습 환경으로:

    python script/make_practice4_problem_filter.py             # 문제 토큰 전부
    python script/make_practice4_problem_filter.py --max 200   # seed 를 고정해 200 개까지
"""
import argparse
import collections
import random
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
OUT = REPO / "config/scenario_filter/practice4_problem_scenarios.yaml"
sys.path.insert(0, str(REPO / "practice/practice_utils/practice4"))

import _practice4_helper as h  # noqa: E402


def find_problems(scenario) -> list:
    """라벨의 문제 목록. 위반한 판정 기준 항목 이름과, 신호 인과성이면 red_light(회전 방향)."""
    from trajectory_cleaning.label_cleaning import check_label, get_label, red_light_check

    history, anchor, future = get_label(scenario)
    report = check_label(scenario.map_api, history, anchor, future)
    found = [k for k, v in report["violations"].items() if v]
    red = red_light_check(scenario, anchor, future)
    if red is not None and red["enters"]:
        found.append(f"red_light({red['turn']})")
    return found


def write_filter(found: list, n_scanned: int) -> None:
    lines = [
        "# 실습 4 — 문제가 있는 라벨만 모은 시나리오. script/make_practice4_problem_filter.py 가 만든다.",
        f"# practice4_random_scenarios 와 같은 간격으로 훑은 샘플 {n_scanned} 개 중 {len(found)} 개.",
        "# 문제: speed = 과속 | lon_accel · lon_jerk · lat_accel · jerk · yaw_rate · yaw_accel = 승차감"
        " | red_light(회전 방향) = 신호 인과성",
        "_target_: nuplan.planning.scenario_builder.scenario_filter.ScenarioFilter",
        "_convert_: 'all'",
        "",
        "scenario_types: null",
        "scenario_tokens:",
        *[f'  - "{sc.token}"   # {", ".join(p)} | {sc.scenario_type}' for sc, p in found],
        "log_names:",
        *[f"  - {log}" for log in sorted({sc.log_name for sc, _ in found})],
        "map_names: null",
        "",
        "num_scenarios_per_type: null",
        "limit_total_scenarios: null",
        "timestamp_threshold_s: null   # 토큰을 이미 골랐으므로 다시 솎지 않는다",
        "ego_displacement_minimum_m: null",
        "ego_start_speed_threshold: null",
        "ego_stop_speed_threshold: null",
        "speed_noise_tolerance: null",
        "",
        "expand_scenarios: false",
        "remove_invalid_goals: true",
        "shuffle: false",
    ]
    OUT.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="실습 4 문제 토큰 필터 만들기")
    parser.add_argument("--max", type=int, default=None, help="토큰 수 상한. 넘으면 seed 로 무작위로 고른다")
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()

    h.bootstrap(verbose=False)
    builder = h.make_builder(REPO)
    samples = h.load_samples(builder, h.load_filter("practice4_random_scenarios", limit_total_scenarios=None))
    print(f"샘플 {len(samples)} 개를 검사합니다.")

    found, skipped, t0 = [], collections.Counter(), time.time()
    for i, sc in enumerate(samples):
        try:
            problems = find_problems(sc)
        except Exception as exc:  # 라벨이 8 s 보다 짧거나 지도 정보가 없는 시나리오는 건너뛴다
            skipped[type(exc).__name__] += 1
            continue
        if problems:
            found.append((sc, problems))
        if (i + 1) % 200 == 0:
            print(f"  {i + 1}/{len(samples)}  {time.time() - t0:.0f} s  문제 {len(found)}")

    if args.max is not None and len(found) > args.max:
        found = random.Random(args.seed).sample(found, args.max)
    found.sort(key=lambda x: (x[0].log_name, x[0].start_time.time_us))
    write_filter(found, len(samples))

    # 쓴 파일이 그대로 ScenarioFilter 로 읽히는지 확인한다
    assert list(h.load_filter(OUT.stem).scenario_tokens) == [sc.token for sc, _ in found]
    kinds = collections.Counter(k.split("(")[0] for _, p in found for k in p)
    print(f"문제 토큰 {len(found)} 개 → {OUT.relative_to(REPO)}  ({time.time() - t0:.0f} s)")
    print("  문제별 개수(겹침 포함):", dict(kinds))
    if skipped:
        print("  건너뛴 샘플:", dict(skipped))


if __name__ == "__main__":
    main()
