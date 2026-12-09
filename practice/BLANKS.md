# 빈칸 실습 목록

> **정답지.** 각 빈칸의 위치 · 수식 · 정답 코드를 모아 둔다.
>
> 이 문서는 `python script/make_answer_notebooks.py` 가 노트북에서 **자동 생성**한다.
> 직접 고치지 말 것 — 빈칸을 바꾸고 스크립트를 다시 돌리면 갱신된다.
> 정답 코드는 빈칸본과 정답본을 diff 해서 뽑으므로 둘과 어긋나지 않는다.

## 규약

| 항목 | 내용 |
|---|---|
| 빈칸 표시 | `...` — 유효한 파이썬이라 셀이 파싱되고, 산술에 쓰이면 `TypeError` 로 확실히 실패한다 |
| 주석 | `# [TODO N]` 아래에 **목적 · 채울 것 · 수식** 세 줄 |
| 첫 항 | 한 개는 예시로 채워 둔다 — "따라쓰기" 난이도를 유지한다 |
| 자기 채점 | 셀 끝의 `check_*()` 가 즉시 판정한다. 정답 코드는 출력하지 않는다 |
| 정답본 | `practiceN_ans.ipynb` (자동 생성). `# [TODO N]` 이 `# [해설 N]` 으로 바뀌고 설명은 남는다 |


## 요약

| 노트북 | 셀 | 절 | 함수 | TODO | 빈칸 줄 | 채점 |
|---|---:|---|---|---:|---:|---|
| `practice1` | 23 | 빈칸 ① — 추종 오차의 분해 | `decompose_error` | 2 | 2 | `check_decompose_error` |
| `practice1` | 54 | 빈칸 ② — Open-loop 최종 점수 | `open_loop_score` | 6 | 10 | `check_open_loop_score` |
| `practice2` | 15 | 3.5 [빈칸] 모델 출력을 전역 좌표로 변환 | `local_to_global` | 2 | 2 | `check_local_to_global` |
| `practice2` | 68 | 7.1 [빈칸] 진행률 | `progress_score` | 2 | 3 | `check_progress_score` |
| `practice2` | 70 | 7.2 [빈칸] 제한속도 준수 | `speed_limit_score` | 2 | 2 | `check_speed_limit_score` |
| `practice2` | 76 | 8.2 [빈칸] 주행 가능 영역 판정 | `drivable_area_logic` | 3 | 3 | 셀 끝 검증 |
| `practice2` | 80 | 8.3 [빈칸] TTC 기본 공식 | `ttc_1d`, `ttc_gate` | 3 | 4 | 셀 끝 검증 |
| `practice2` | 82 | 8.4 [빈칸] nuPlan의 TTC 계산 | `nuplan_ttc_at_timestamp` | 2 | 2 | 셀 끝에서 nuPlan 원본 함수와 비교 |
| `practice2` | 89 | 9.2 [빈칸] 누적 점수 계산 | `realtime_metric_score` | 2 | 2 | `check_closed_loop_score` |
| `practice2` | 97 | 9.5 [빈칸] 우리만의 기준: 계획 일관성 | `plan_consistency_error`, `plan_consistency_score` | 2 | 2 | 셀 끝 검증 |

**10묶음 / TODO 26개**

---


# practice1_nuplan_framework.ipynb


## `decompose_error()`

- **위치** — `practice/practice1_nuplan_framework.ipynb` · 코드 셀 **23** · §빈칸 ① — 추종 오차의 분해
- **채점** — `check_decompose_error()`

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

- **위치** — `practice/practice1_nuplan_framework.ipynb` · 코드 셀 **54** · §빈칸 ② — Open-loop 최종 점수
- **채점** — `check_open_loop_score()`

**①  FDE 점수 s_fde   (임계 8 m)**

> 네 지표를 같은 방식으로 [0,1] 점수로 환산한다. 단위가 달라도(거리 m, 헤딩 rad) 임계로 나누면 비교 가능해진다.

수식 — `s = max(0, 1 - 오차/임계)`

출처 — `아래 yaml 들이다: nuplan/planning/script/config/common/simulation_metric/high_level/ planner_expert_*_error_within_bound_statistics.yaml`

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

출처 — `아래 yaml 의 metric_weights 이다: nuplan/planning/script/config/simulation/metric_aggregator/ open_loop_boxes_weighted_average.yaml`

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

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **68** · §7.1 [빈칸] 진행률
- **채점**: `check_progress_score()`

**① 경로 반대 방향으로 threshold보다 더 많이 이동했는지 판정합니다. 결과: bool 조건식**

> 사용할 값: ego_progress, threshold  
> 7.1절: p_ego < -τ 이면 0점입니다. 전진은 양수, 반대 방향 이동은 음수입니다.  

```python
if ego_progress < -threshold:
    return 0.0
```

**② 진행률 점수를 계산합니다. 결과: 0~1 사이 float**

> 사용할 값: ego_progress, expert_progress, threshold  
> 수식(7.1절): min(1, max(p_ego, τ) / max(p_expert, τ))  — 파이썬 내장 min, max를 씁니다.  

```python
ratio = min(1.0, max(ego_progress, threshold) / max(expert_progress, threshold))
```


## `speed_limit_score()`

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **70** · §7.2 [빈칸] 제한속도 준수
- **채점**: `check_speed_limit_score()`

**① 위반 손실 L_speed를 계산합니다. 결과: float**

> 사용할 값: overspeed(스텝별 초과 속도 목록), dt, duration(T), max_overspeed(2.23)  
> 수식(7.2절): L = Σ v_over·Δt / (2.23·T)  
> 힌트: Σ v_over → np.sum(overspeed), Δt → dt, 2.23 → max_overspeed, T → duration  

```python
violation_loss = float(np.sum(overspeed)) * dt / (max_overspeed * duration)
```

**② 손실을 점수로 바꿉니다. 결과: 0~1 사이 float**

> 수식(7.2절): max(0, 1 - L)  — L은 위에서 구한 violation_loss입니다.  
> 위반이 없으면 1이고, 손실이 커질수록 0에 가까워집니다. 파이썬 내장 max를 씁니다.  

```python
score = max(0.0, 1.0 - violation_loss)
```


## `drivable_area_logic()`

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **76** · §8.2 [빈칸] 주행 가능 영역 판정
- **채점**: 셀 끝의 검증 코드(✅/❌ 출력)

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

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **80** · §8.3 [빈칸] TTC 기본 공식
- **채점**: 셀 끝의 검증 코드(✅/❌ 출력)

**① 두 차량 사이가 가까워지지 않는 조건을 씁니다. 결과: bool 조건식** (`ttc_1d`)

> 사용할 값: closing_speed (= v_e − v_a)  
> 8.3절 식: v_e − v_a ≤ 0 이면 거리가 줄지 않으므로 TTC는 무한대입니다.  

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

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **82** · §8.4 [빈칸] nuPlan의 TTC 계산
- **채점**: 셀 끝에서 nuPlan 원본 함수와 비교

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

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **89** · §9.2 [빈칸] 누적 점수 계산
- **채점**: `check_closed_loop_score()`

**① 곱셈 지표 4개의 곱(gate)을 계산합니다. 결과: float**

> 사용할 값: values[이름] (지표 값), MULTIPLICATIVE_NAMES (곱셈 지표 이름 4개)  
> 힌트: [values[n] for n in MULTIPLICATIVE_NAMES]로 값 4개를 꺼내고 np.prod로 곱합니다.  
> 하나라도 0이면 gate도 0이 됩니다.  

```python
gate = float(np.prod([values[n] for n in MULTIPLICATIVE_NAMES]))
```

**② 가중 지표 4개의 가중평균을 계산합니다. 결과: 0~1 사이 float**

> 사용할 값: values[이름], REALTIME_WEIGHTS (이름 → 가중치 5·5·4·2)  
> 수식(9.2절): Σ(w·m) / Σw  
> 힌트: 분자는 REALTIME_WEIGHTS.items()로 (이름, 가중치)를 꺼내 w * values[이름]을 더합니다(sum).  
> 분모는 sum(REALTIME_WEIGHTS.values())입니다.  

```python
weighted_average = sum(w * values[n] for n, w in REALTIME_WEIGHTS.items()) / sum(REALTIME_WEIGHTS.values())
```


## `plan_consistency_error()` · `plan_consistency_score()`

- **위치**: `practice/practice2_ml_planner_evaluation.ipynb` · 셀 **97** · §9.5 [빈칸] 우리만의 기준: 계획 일관성
- **채점**: 셀 끝의 검증 코드(✅/❌ 출력)

**① 같은 시각끼리 두 위치의 거리를 구해 평균합니다. 결과: float [m]** (`plan_consistency_error`)

> 사용할 값: prev_xy, cur_xy (둘 다 (N, 2) 배열, 같은 행 = 같은 시각)  
> 수식(9.5절): mean_j ‖p_prev − p_cur‖  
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
