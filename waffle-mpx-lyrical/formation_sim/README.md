# 편대 시뮬레이션 — 23강 미니과제 (편대 주행 · 충전 후 복귀)

Isaac Sim 6.2(Docker `waffle-pc:lyrical`)에서 3대를 실물과 같은 구조(로봇마다 ROS 도메인, RMF 31)로 돌린다.
Task 로직(편대·이탈·복귀)은 상화 담당 — 시뮬은 **그 로직이 받을 입력과 기록**을 준비한다.

| 파일 | 역할 |
|---|---|
| `../sim/arena_scene.py` | Isaac 장면: arena_1216 벽, waffle1~3, 도메인 71~73, 모의 `/battery_state`·`/battery_set` |
| `../lessons/23-formation/config/formation.yaml` | 사전 설정 (팀 편대 과제 설정 파일을 그대로 씀) |
| `scenario.py` | 배터리 모의 입력(`battery`), 기체별 위치·간격·배터리 CSV 기록(`record`) |

## 요구사항 ↔ 시뮬 대응

| PDF 항목 | 시뮬에서 | 상태 |
|---|---|---|
| 01 로봇 식별 | 로봇별 도메인 71~73, 토픽 분리 | 완료 (기존 SIM=1) |
| 02 SLAM | 고정 지도 사용 — 시뮬 범위 밖 | 제외 |
| 03 Nav2 | 로봇별 Nav2 (Docker, `use_sim_time`) | 완료 |
| 04 RMF / 통신 두절 정지 | RMF 31. 두절 정지는 브링업 쪽 기능 | 두절 시연 TODO |
| 05 간격 유지 | `scenario.py record` 가 인접 간격 기록 | 기록만, 제어는 상화 |
| 06~08 배터리 감시·이탈·충전 대기 | 주행 중 감소, 충전소 0.25 m 내 정차 시 충전. `battery` 로 기준 이하 강제 | 입력 준비됨 |
| 09 완충 자동 복귀 | 충전 속도 `--charge` (%/s) 로 완충 시간 조절 | 입력 준비됨 |
| 10 명령 복귀 | RMF 복귀 명령 — 상화 `task.py` | TODO |
| 11 간격 회복 | 기록 CSV 로 합류 후 간격 확인 | 기록만 |

## 실행 순서 (관제 PC, `waffle-mpx-lyrical/` 에서)

```bash
SIM=1 bash "Script Bash/real_rmf.bash" config/arena.yaml      # 터미널 1: Isaac + 브링업 + Nav2 + RMF, READY 대기
python3 formation_sim/scenario.py record                          # 터미널 2: 기록 시작
python3 formation_sim/scenario.py battery waffle2 25              # 터미널 3: 2호기 이탈 유도 (모의 입력)
```

시연 순서(PDF 07): 편대 주행 → `battery waffle2 25` → 충전 대기 → 완충 자동 복귀 → 다시 `battery waffle2 25` → RMF 복귀 명령.
기록 CSV 는 `lessons/19-open-rmf/runs/formation_*.csv`. 배터리는 **모의 입력**임을 제출물에 명시.
