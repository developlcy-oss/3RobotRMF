19강 경기장 지도 (2026-12-16)

arena_1216_final.pgm / arena_1216_final.yaml  - Nav2 map_server 에 그대로 넣는 지도
arena_1216_final_preview.png                 - 미리보기 (1 m 격자, 숫자 = 칸막이 실측 길이 cm)

- 칸 크기 2.5 cm, 원점 = 슬램을 시작한 자리 (왼쪽 아래 구석 근처)
- 바깥 4.50 x 3.83 m, 가운데 십자 벽 + 양옆 가로 칸막이 76 cm + 짧은 세로 벽 8 개 42 cm
- 실제 슬램 지도를 곧게 펴고 좌우를 가운데 기준 180° 대칭으로 맞춘 것

사용: ros2 launch nav2_bringup bringup_launch.py map:=<경로>/arena_1216_final.yaml ...
처음 위치는 RViz 의 2D Pose Estimate 로 찍기
