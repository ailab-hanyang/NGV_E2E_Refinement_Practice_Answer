# 빈칸 실습 목록

> **정답지.** 실습 1·2 각 빈칸의 위치 · 정답 코드 · 해설(배우는 것, 틀리면 나타나는 증상)을 모아 둔다.
>
> 실습 3 의 빈칸은 노트북이 아니라 MPC 소스(`refinement_mpc_solver.py`)에 있다. 정답은
> `src/lib/trajectory_refinement/refinementMPC/refinement_mpc_solver_answer.py`, 빈칸별 해설과 정답 코드는
> `practice3_ml_planner_refinement_ans.ipynb` §5·§6 에 있다.
>
> 실습 3 은 소스를 직접 고치는 방식이라 다시 빌드 · 백업 · 커널 재시작에 주의할 점이 있다. 맨 아래
> [실습 3 빈칸을 채울 때 주의할 점](#실습-3-빈칸을-채울-때-주의할-점) 에 모아 두었다.
>
> 손으로 관리하는 문서다. 빈칸을 바꾸면 빈칸본 · `_ans` 노트북 · 이 문서를 함께 고친다.

## 규약

| 항목 | 내용 |
|---|---|
| 빈칸 표시 | `...` — 유효한 파이썬이라 셀이 파싱되고, 산술에 쓰이면 `TypeError` 로 확실히 실패한다 |
| 주석 | `# [TODO N]` 아래에 실습 1 은 **목적 · 채울 것 · 수식**, 실습 2 는 **사용할 값 · 수식 · 힌트** |
| 첫 항 | 한 개는 예시로 채워 둔다 — "따라쓰기" 난이도를 유지한다 |
| 자기 채점 | 셀 끝의 `check_*()` 또는 검증 코드가 즉시 판정한다. 정답 코드는 출력하지 않는다 |
| 정답본 | `practice1_ans.ipynb` 는 `# [TODO N]` 이 `# [해설 N]` 으로, `practice2_ml_planner_evaluation_ans.ipynb` 는 `# [정답 N]` 으로 바뀌고 설명은 남는다 |
| 셀 번호 | 노트북의 0 부터 센 셀 번호(마크다운 포함). 빈칸본과 정답본의 번호가 다르면 빈칸본 기준이다 |


## 요약

| 노트북 | 셀 | 절 | 함수 | TODO | 빈칸 줄 | 채점 | 배우는 것 |
|---|---:|---|---|---:|---:|---|---|
| `practice1` | 23 | 빈칸 ① — 추종 오차의 분해 | `decompose_error` | 2 | 2 | `check_decompose_error` | 오차를 진행 방향 기준 종·횡으로 회전 분해 |
| `practice1` | 54 | 빈칸 ② — Open-loop 최종 점수 | `open_loop_score` | 6 | 10 | `check_open_loop_score` | 임계 정규화 · 가중평균 · miss_rate 게이트 곱 |
| `practice2` | 15 | 3.5 [빈칸] 모델 출력을 전역 좌표로 변환 | `local_to_global` | 2 | 2 | `check_local_to_global` | ego-local → global 회전·평행이동, heading 되감기 |
| `practice2` | 80 | 9.1 [빈칸] 진행률 | `progress_score` | 2 | 3 | `check_progress_score` | 하한 τ 로 0 나눗셈 방지, 1 에서 자르기, 경로 반대 방향으로 τ 넘게 이동하면 0 점 |
| `practice2` | 82 | 9.2 [빈칸] 제한속도 준수 | `speed_limit_score` | 2 | 2 | `check_speed_limit_score` | 초과 속도의 크기 × 시간으로 감점 |
| `practice2` | 88 | 10.2 [빈칸] 주행 가능 영역 판정 | `drivable_area_logic` | 3 | 3 | 셀 끝 검증 | 모서리 판정과 한 번 위반하면 끝까지 0 인 누적 판정 |
| `practice2` | 92 | 10.3 [빈칸] TTC 기본 공식 | `ttc_1d`, `ttc_gate` | 3 | 4 | 셀 끝 검증 | 고전 TTC 와 0.95 s 엄격 부등호 판정 |
| `practice2` | 94 | 10.4 [빈칸] nuPlan의 TTC 계산 | `nuplan_ttc_at_timestamp` | 2 | 2 | 셀 끝에서 nuPlan 원본 함수와 비교 | 상자를 0.1 s 씩 옮겨 첫 겹침 찾기 |
| `practice2` | 101 | 11.2 [빈칸] 누적 점수 계산 | `realtime_metric_score` | 2 | 2 | `check_closed_loop_score` | 곱셈 지표(gate) × 가중 지표 가중평균 |
| `practice2` | 109 | 11.5 [빈칸] 우리만의 기준: 계획 일관성 | `plan_consistency_error`, `plan_consistency_score` | 2 | 2 | 셀 끝 검증 | nuPlan 지표에 없는 기준을 직접 정의 |

**10묶음 / TODO 26개**

---


# practice1_nuplan_framework.ipynb


## `decompose_error()`

- **위치**: `practice/practice1_nuplan_framework.ipynb` · 코드 셀 **23** · §빈칸 ① — 추종 오차의 분해
- **채점**: `check_decompose_error()`
- **배우는 것**: 전역 좌표의 오차 `(dx, dy)` 를 reference 진행 방향 `h` 로 회전해 종·횡으로 나눈다. 전체 크기만 보면 어느 파라미터가 무엇을 바꾸는지 구분되지 않는다 — 횡방향만 떼어내야 `q_lateral` 의 효과가 보인다.
- **틀리면**: 회전 부호를 틀리면 `check_decompose_error()` 의 헤딩 90° 케이스(dx=2, dy=0, h=π/2 → lat −2)에서 걸린다. `e_tot` 를 `dx + dy` 처럼 쓰면 대각 케이스(dx=dy=1 → √2)에서 걸린다.

**①  횡방향 성분 e_lat  (양수면 reference 기준 왼쪽)**

> 오차의 '옆으로 벗어난' 성분만 떼어낸다. q_lateral 을 바꿨을 때 무엇이 변했는지 보려면 종방향과 섞이면 안 된다.

수식 — `e_lat = -dx*sin(h) + dy*cos(h)`

```python
e_lat = -dx * np.sin(h) + dy * np.cos(h)
```

**②  분해와 무관한 원래 거리 e_tot**

> 분해가 크기를 바꾸지 않았음을 확인할 기준값을 만든다. e_lon^2 + e_lat^2 == e_tot^2 이 성립해야 한다.

수식 — `e_tot = sqrt(dx^2 + dy^2)      (np.hypot 을 써도 된다)`

```python
e_tot = np.hypot(dx, dy)
```


## `open_loop_score()`

- **위치**: `practice/practice1_nuplan_framework.ipynb` · 코드 셀 **54** · §빈칸 ② — Open-loop 최종 점수
- **채점**: `check_open_loop_score()`
- **배우는 것**: nuPlan Open-loop 점수는 단위가 다른 네 지표(m, rad)를 각자의 임계로 나눠 [0,1] 점수로 바꾸고, 헤딩을 2 배로 가중평균한 뒤 miss_rate 게이트를 **곱한다**. 게이트가 0 이면 오차가 아무리 작아도 0 점이다.
- **틀리면**: `check_open_loop_score()` 가 경계를 본다 — 임계 초과는 음수가 아니라 0 으로 잘려야 하고(ADE 20 m 만 → 5/6), MR 0.3 은 통과 · 0.31 은 0, 헤딩 가중치가 2 인지(AHE 만 임계 → 4/6). 다음 셀은 실제 런의 원시 오차(`open_loop_inputs()`)에 적용해 nuPlan 이 계산한 점수와 맞는지 본다.

**①  FDE 점수 s_fde   (임계 8 m)**

> 네 지표를 같은 방식으로 [0,1] 점수로 환산한다. 단위가 달라도(거리 m, 헤딩 rad) 임계로 나누면 비교 가능해진다.

수식 — `s = max(0, 1 - 오차/임계)`

출처 — `아래 yaml 들이다: src/lib/nuplan/planning/script/config/common/simulation_metric/high_level/ planner_expert_*_error_within_bound_statistics.yaml`

```python
s_fde = max(0.0, 1.0 - fde / 8.0)
```

**②  AHE 점수 s_ahe   (임계 0.8 rad — 거리와 임계가 다르다)**

수식 — `s = max(0, 1 - 오차/임계)`

```python
s_ahe = max(0.0, 1.0 - ahe / 0.8)
```

**③  FHE 점수 s_fhe   (임계 0.8 rad)**

수식 — `s = max(0, 1 - 오차/임계)`

```python
s_fhe = max(0.0, 1.0 - fhe / 0.8)
```

**④  AHE, FHE 의 가중치**

> 지표마다 중요도가 다르다. 헤딩 오차는 거리 오차보다 2 배로 본다.

수식 — `ADE 1, FDE 1, AHE 2, FHE 2`

출처 — `아래 yaml 의 metric_weights 이다: src/lib/nuplan/planning/script/config/simulation/metric_aggregator/ open_loop_boxes_weighted_average.yaml`

```python
w_ade = 1.0
w_fde = 1.0
w_ahe = 2.0
w_fhe = 2.0
```

**⑤  분자(가중합)와 분모(가중치 합)를 직접 더한다**

> 네 점수를 하나로 합친다. 단순 평균이 아니라 가중평균이다.

수식 — `weighted = (w1*s1 + w2*s2 + w3*s3 + w4*s4) / (w1 + w2 + w3 + w4)`

```python
numerator = (
    w_ade * s_ade
    + w_fde * s_fde
    + w_ahe * s_ahe
    + w_fhe * s_fhe
)
denominator = (
    w_ade
    + w_fde
    + w_ahe
    + w_fhe
)
weighted = numerator / denominator
```

**⑥  miss_rate 게이트 gate  (1.0 또는 0.0)**

> 곱셈 항의 성격을 확인한다. 이 값이 0 이면 위 네 지표가 아무리 좋아도 최종 점수는 0 이다.

수식 — `gate = 1 if miss_rate <= 0.3 else 0`

```python
gate = 1.0 if miss_rate <= 0.3 else 0.0
```


# practice2_ml_planner_evaluation.ipynb

> 이 부분은 현재 빈칸본과 정답본(`practice2_ml_planner_evaluation_ans.ipynb`)의 같은 줄을 맞대어 만든 것입니다.
> 주석은 빈칸본의 힌트를 그대로 옮겼습니다.

## `local_to_global()`

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **15** · §3.5 [빈칸] 모델 출력을 전역 좌표로 변환
- **채점**: `check_local_to_global()`
- **배우는 것**: 모델은 궤적을 자차 기준 좌표로 냅니다. 지도에 그리려면 자차 heading 만큼 회전한 뒤 자차 위치를 더하고, heading 은 더한 뒤 (−π, π] 로 되감습니다.
- **틀리면**: y 의 부호가 틀리면 궤적이 지도 위에서 좌우로 뒤집힙니다. 되감기를 빼면 heading 오차가 2π 만큼 틀어지며, `check_local_to_global()` 의 "π + π/2 → −π/2" 케이스에서 걸립니다.

**① 전역 y 좌표를 계산합니다. 결과: (T,) 배열**

> 사용할 값: ego_y, local[:, 0], local[:, 1], c, s  (바로 위 x 예시와 같은 모양으로 씁니다)  
> 수식(3.5절): y_g = y_e + x_l*sin(theta) + y_l*cos(theta)  
> 부호가 틀리면 궤적이 지도 위에서 좌우로 뒤집힙니다.  

```python
y = ego_y + local[:, 0] * s + local[:, 1] * c
```

**② 전역 heading을 계산하고 (-pi, pi] 범위로 정규화합니다. 결과: (T,) 배열**

> 사용할 값: local[:, 2], ego_h  
> 수식(3.5절): h_g = arctan2(sin(theta_l + theta), cos(theta_l + theta))  
> 힌트: 먼저 a = local[:, 2] + ego_h를 구하고, np.arctan2(np.sin(a), np.cos(a))로 정규화합니다.  
> 정규화하지 않으면 이후 heading 오차가 2*pi만큼 틀어집니다.  

```python
h = np.arctan2(np.sin(local[:, 2] + ego_h), np.cos(local[:, 2] + ego_h))
```


## `progress_score()`

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **80** · §9.1 [빈칸] 진행률
- **채점**: `check_progress_score()`
- **배우는 것**: τ = 2 m 하한은 자차와 expert 가 둘 다 거의 정지했을 때 0 으로 나누지 않기 위한 값이고, 점수는 1 에서 자릅니다. 경로 반대 방향으로 τ 보다 더 가면 별도로 0 점입니다.
- **틀리면**: `check_progress_score()` 의 경계 케이스 — −1 m 는 0 점이 아니라 하한이 적용돼 0.02, 둘 다 정지면 1.0, expert 보다 더 가도 1.0 — 에서 걸립니다.

**① 경로 반대 방향으로 threshold보다 더 많이 이동했는지 판정합니다. 결과: bool 조건식**

> 사용할 값: ego_progress, threshold  
> 9.1절: p_ego < -τ 이면 0점입니다. 전진은 양수, 반대 방향 이동은 음수입니다.  

```python
if ego_progress < -threshold:
    return 0.0
```

**② 진행률 점수를 계산합니다. 결과: 0~1 사이 float**

> 사용할 값: ego_progress, expert_progress, threshold  
> 수식(9.1절): min(1, max(p_ego, τ) / max(p_expert, τ))  — 파이썬 내장 min, max를 씁니다.  

```python
ratio = min(1.0, max(ego_progress, threshold) / max(expert_progress, threshold))
```


## `speed_limit_score()`

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **82** · §9.2 [빈칸] 제한속도 준수
- **채점**: `check_speed_limit_score()`
- **배우는 것**: 제한속도를 **얼마나 크게, 얼마나 오래** 넘었는지(초과 속도 그래프의 면적)만큼 감점합니다. 2.23 m/s 는 제한속도가 아니라 감점의 기준값입니다.
- **틀리면**: `check_speed_limit_score()` — 15 초 내내 1.115 m/s 초과 → 0.5, 절반 구간만 2.23 m/s 초과 → 0.5, 크게 초과해도 음수가 아니라 0 이어야 합니다.

**① 위반 손실 L_speed를 계산합니다. 결과: float**

> 사용할 값: overspeed(스텝별 초과 속도 목록), dt, duration(T), max_overspeed(2.23)  
> 수식(9.2절): L = Σ v_over·Δt / (2.23·T)  
> 힌트: Σ v_over → np.sum(overspeed), Δt → dt, 2.23 → max_overspeed, T → duration  

```python
violation_loss = float(np.sum(overspeed)) * dt / (max_overspeed * duration)
```

**② 손실을 점수로 바꿉니다. 결과: 0~1 사이 float**

> 수식(9.2절): max(0, 1 - L)  — L은 위에서 구한 violation_loss입니다.  
> 위반이 없으면 1이고, 손실이 커질수록 0에 가까워집니다. 파이썬 내장 max를 씁니다.  

```python
score = max(0.0, 1.0 - violation_loss)
```


## `drivable_area_logic()`

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **88** · §10.2 [빈칸] 주행 가능 영역 판정
- **채점**: 셀 끝의 검증 코드(✅/❌ 출력)
- **배우는 것**: 네 모서리 중 하나라도 영역 밖으로 0.3 m 이상 나가면 위반이고, 한 번 위반하면 영역 안으로 돌아와도 끝까지 0 점입니다(누적 판정).
- **틀리면**: ② 의 or 누적을 빼면 복귀한 스텝에서 점수가 1 로 돌아옵니다. 셀 끝 검증(세 번째 스텝에 0.35 m 벗어났다가 네 번째 스텝에 복귀 → 0 이어야 함)에서 걸립니다.

**① 이번 스텝에 위반한 모서리가 하나라도 있는지 판정합니다. 결과: bool 하나**

> 사용할 값: outside_t (모서리 4개의 밖 여부), distance_t (모서리 4개의 거리), tolerance  
> 위반 모서리 = 밖에 있고(outside_t) 거리가 tolerance 이상인 모서리입니다.  
> 힌트: 두 bool 배열은 & 로 묶고, 하나라도 True인지는 np.any로 확인합니다.  

```python
step_far = bool(np.any(outside_t & (distance_t >= tolerance)))
```

**② 지금까지의 위반 여부를 갱신합니다. 결과: bool**

> 사용할 값: far_from_drivable_area (이전 스텝까지), step_far (이번 스텝)  
> 한 번 True가 되면 다음 스텝이 정상이어도 False로 돌아가면 안 됩니다.  
> 힌트: 이전 값과 이번 값 중 하나라도 True이면 True입니다(or 연산).  

```python
far_from_drivable_area = far_from_drivable_area or step_far
```

**③ 누적 위반 여부를 점수로 바꿉니다. 결과: 0.0 또는 1.0**

> 위반이 한 번도 없었을 때만 1.0입니다.  
> 힌트: 조건 표현식 `A if 조건 else B`를 씁니다. 조건은 far_from_drivable_area입니다.  

```python
score = 0.0 if far_from_drivable_area else 1.0
```


## `ttc_1d()` · `ttc_gate()`

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **92** · §10.3 [빈칸] TTC 기본 공식
- **채점**: 셀 끝의 검증 코드(✅/❌ 출력)
- **배우는 것**: 차를 점으로 보고 앞차 하나만 고려하는 고전 TTC 입니다. 가까워지지 않으면(v_e − v_a ≤ 0) 무한대이고, 판정은 모든 스텝의 TTC 가 0.95 s 보다 **커야** 통과입니다.
- **틀리면**: ③ 에 `>=` 를 쓰면 `ttc_gate([0.95, 2.0])` 이 1.0 이 되어 셀 끝 검증에서 걸립니다. ①② 는 20 m · 10 m/s vs 5 m/s → 4 s, 반대 속도 → inf 로 확인합니다.

**① 두 차량 사이가 가까워지지 않는 조건을 씁니다. 결과: bool 조건식** (`ttc_1d`)

> 사용할 값: closing_speed (= v_e − v_a)  
> 10.3절 식: v_e − v_a ≤ 0 이면 거리가 줄지 않으므로 TTC는 무한대입니다.  

```python
if closing_speed <= 0:
    return np.inf
```

**② 충돌까지 남은 시간을 계산합니다. 결과: float [s]** (`ttc_1d`)

> 사용할 값: gap [m], closing_speed [m/s]  
> 힌트: 거리를 속도 차로 나눕니다. m ÷ (m/s) = s입니다.  

```python
return gap / closing_speed
```

**③ 모든 스텝의 TTC가 least_min_ttc보다 큰지 판정해 점수로 돌려줍니다. 결과: 0.0 또는 1.0** (`ttc_gate`)

> 사용할 값: values (스텝별 TTC 배열), least_min_ttc  
> 기준값과 같은 값(0.95)도 실패이므로 비교는 >= 가 아니라 > 를 씁니다.  
> 힌트: np.all(values > least_min_ttc)는 모두 통과하면 True입니다. float(...)로 감싸 0.0/1.0으로 바꿉니다.  

```python
return float(np.all(values > least_min_ttc))
```


## `nuplan_ttc_at_timestamp()`

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **94** · §10.4 [빈칸] nuPlan의 TTC 계산
- **채점**: 셀 끝에서 nuPlan 원본 함수와 비교
- **배우는 것**: nuPlan 은 나눗셈 대신 실제 크기의 상자를 0.1 s 씩 앞으로 옮기며 처음 겹치는 시각을 찾습니다. 차에 길이가 있어 중심거리 공식(15 m ÷ 5 m/s = 3 s)보다 이른 2.1 s 에 겹칩니다.
- **틀리면**: 셀 끝에서 같은 장면을 nuPlan 원본 `_compute_time_to_collision_at_timestamp()` 로 계산해 값이 다르면 ❌ 입니다.

**① 모든 주변 객체를 한 스텝(0.1 s)만큼 이동시킵니다. 결과: (객체 수, 2) 배열**

> 사용할 값: projected_tracks[:, :2] (현재 x·y), info.tracks_dxy (객체별 한 스텝 이동량, (객체 수, 2))  
> 위 자차 이동(projected_ego_pose[:2] += ...)과 같은 방식입니다. heading은 그대로 둡니다.  

```python
projected_tracks[:, :2] = projected_tracks[:, :2] + info.tracks_dxy
```

**② 지금 시점에서 자차 상자와 객체 상자가 겹치는지 판정합니다. 결과: bool**

> 사용할 값: projected_ego_box, projected_track_box  
> 힌트: 위에서 import한 in_collision(상자1, 상자2)이 겹치는지를 돌려줍니다.  

```python
collision = in_collision(projected_ego_box, projected_track_box)
```


## `realtime_metric_score()`

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **101** · §11.2 [빈칸] 누적 점수 계산
- **채점**: `check_closed_loop_score()`
- **배우는 것**: 곱셈 지표 4개의 곱(gate)이 하나라도 0 이면 최종 점수가 0 입니다. 가중 지표 4개는 5·5·4·2(합 16)로 가중평균합니다.
- **틀리면**: `check_closed_loop_score()` — progress 0 → 11/16, comfort 0 → 14/16, 충돌 0.5 → 0.5 가 나와야 합니다.

**① 곱셈 지표 4개의 곱(gate)을 계산합니다. 결과: float**

> 사용할 값: values[이름] (지표 값), MULTIPLICATIVE_NAMES (곱셈 지표 이름 4개)  
> 힌트: [values[n] for n in MULTIPLICATIVE_NAMES]로 값 4개를 꺼내고 np.prod로 곱합니다.  
> 하나라도 0이면 gate도 0이 됩니다.  

```python
gate = float(np.prod([values[n] for n in MULTIPLICATIVE_NAMES]))
```

**② 가중 지표 4개의 가중평균을 계산합니다. 결과: 0~1 사이 float**

> 사용할 값: values[이름], REALTIME_WEIGHTS (이름 → 가중치 5·5·4·2)  
> 수식(11.2절): Σ(w·m) / Σw  
> 힌트: 분자는 REALTIME_WEIGHTS.items()로 (이름, 가중치)를 꺼내 w * values[이름]을 더합니다(sum).  
> 분모는 sum(REALTIME_WEIGHTS.values())입니다.  

```python
weighted_average = sum(w * values[n] for n, w in REALTIME_WEIGHTS.items()) / sum(REALTIME_WEIGHTS.values())
```


## `plan_consistency_error()` · `plan_consistency_score()`

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **109** · §11.5 [빈칸] 우리만의 기준: 계획 일관성
- **채점**: 셀 끝의 검증 코드(✅/❌ 출력)
- **배우는 것**: nuPlan 8개 지표는 실제로 주행한 결과만 보므로 스텝마다 계획이 크게 바뀌는 문제가 드러나지 않습니다. 직전 · 현재 계획을 **같은 미래 시각끼리** 비교해(N = 30, 앞으로 3 s) 차이가 τ = 1.0 m 를 넘는 스텝을 셉니다.
- **틀리면**: 셀 끝 검증 — 모든 시각 0.5 m 차이 → 0.500 m, [0.2, 0.5, 1.0, 1.5] 에 τ = 1.0 → 0.750 (1.0 은 일관 스텝이므로 `<=`).

**① 같은 시각끼리 두 위치의 거리를 구해 평균합니다. 결과: float [m]** (`plan_consistency_error`)

> 사용할 값: prev_xy, cur_xy (둘 다 (N, 2) 배열, 같은 행 = 같은 시각)  
> 수식(11.5절): mean_j ‖p_prev − p_cur‖  
> 힌트: np.linalg.norm(prev_xy - cur_xy, axis=1)은 행마다(시각마다) 거리를 줍니다. 그 평균(.mean())을 구합니다.  

```python
error = np.linalg.norm(prev_xy - cur_xy, axis=1).mean()
```

**② 오차가 threshold 이하인 스텝의 비율을 계산합니다. 결과: 0~1 사이 float** (`plan_consistency_score`)

> 사용할 값: errors (스텝별 오차 배열), threshold  
> threshold와 같은 값은 일관된 스텝이므로 비교는 <= 를 씁니다.  
> 힌트: errors <= threshold로 bool 배열을 만들고 np.mean을 구하면 True의 비율이 됩니다.  

```python
score = np.mean(errors <= threshold)
```

---


# 실습 3 빈칸을 채울 때 주의할 점

실습 3 의 §5·§6 에서는
[`refinement_mpc_solver.py`](../src/lib/trajectory_refinement/refinementMPC/refinement_mpc_solver.py) 의
**원본 파일을 직접 고쳐서** MPC 를 완성합니다. 이 파일에는 `# TODO` 로 비워 둔 빈칸이 8 곳 있고,
정답은 같은 폴더의
[`refinement_mpc_solver_answer.py`](../src/lib/trajectory_refinement/refinementMPC/refinement_mpc_solver_answer.py)
에 그대로 들어 있습니다. 정답 파일은 어디에서도 import 하지 않으므로 실행에는 영향을 주지 않습니다.

막혔을 때는 정답과 비교해 보고, 처음부터 다시 하고 싶으면 정답으로 되돌리면 됩니다.

```bash
cd src/lib/trajectory_refinement/refinementMPC

diff -u refinement_mpc_solver.py refinement_mpc_solver_answer.py   # 막혔을 때 정답과 비교
cp refinement_mpc_solver_answer.py refinement_mpc_solver.py        # 정답으로 되돌리기
```

되돌린 뒤에는 꼭 `bash script/build_mpc.sh` 로 다시 빌드하세요. 이유는 바로 아래 ① 에 있습니다.

원본을 직접 고치는 방식이라, 다음 세 가지를 알고 시작하면 헤매는 시간을 크게 줄일 수 있습니다.

## ① 코드를 고쳐도 실제 계산은 다시 빌드해야 바뀝니다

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

## ② 빌드 결과물은 git 으로 되돌릴 수 없습니다 — 시작 전에 백업하세요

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

## ③ 노트북은 고친 `.py` 를 자동으로 다시 읽지 않습니다

이미 `import` 한 커널은 `refinement_mpc_solver.py` 를 고쳐도 예전 내용을 그대로 씁니다.
`script/build_mpc.sh` 는 별도 프로세스라 상관없지만, 노트북에서 `RefinementMPC()` 를 다시 만들
때는 **커널을 재시작**해야 고친 내용이 들어갑니다.

## 빈칸 위치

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
