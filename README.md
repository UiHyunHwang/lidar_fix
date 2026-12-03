# lidar_fix

광택이 있는 실내 바닥에서 LiDAR 빔이 반사되면 물체의 3차원 point가 바닥 아래에 있는 것처럼 측정될 수 있습니다. `lidar_fix`는 이런 허상 점을 찾아 빔이 처음 바닥에 닿은 위치로 되돌리는 ROS 2 패키지입니다.

![실내 LiDAR 점군의 측면 모습과 위에서 본 복원 전후 비교](docs/images/ground-restoration.png)

*가운데는 복원 전, 오른쪽은 복원 후입니다. 허상 점을 바닥으로 되돌리면 지면으로 인식된 영역(파란색)이 더 dense해진다는 것을 알 수 있습니다.*

## 복원 원리

![지면 아래에 관측된 허상 점 P, 지면 위의 대칭 위치 Ps, 빔이 바닥과 만나는 복원 위치 P′](docs/images/reflection-geometry.png)

1. **지면 높이 추정** — 매 스캔에서 센서와의 수평 거리가 1~3 m인 점을 모읍니다. 높이를 2 cm 간격으로 나눈 히스토그램에서 점이 몰린 높이대를 찾아 지면 높이를 추정합니다.
2. **대칭점 확인** — 지면 아래의 점 P를 지면에 대해 뒤집은 위치 Pₛ를 계산합니다. 64 × 1024 거리 영상(range image)에서 그 위치 주변 3 × 3칸을 탐색해 높이와 수평 거리가 가까운 점을 찾습니다. 반사 강도를 비교할 수 있으면 P의 강도가 대응점의 절반 미만일 때만 허상으로 판단합니다.
3. **지면 복원** — 허상으로 판정한 점은 센서에서 P로 향하는 직선과 지면이 만나는 P′로 옮깁니다. 조건을 만족하지 않는 점은 원래 좌표를 유지하므로 구덩이나 내려가는 계단의 점도 보존할 수 있습니다.

노드는 기본으로 `/ouster/points`에서 `sensor_msgs/msg/PointCloud2`를 받아 보정된 점군을 `/ouster/points/fix`로 발행합니다. [노드 구현](lidar_fix/src/lidar_fix_node.cpp) · [실행 설정](lidar_fix/launch/lidar_fix.launch.xml)

## 실험 결과

논문 그림 3의 점군을 환경별로 비교했습니다. 빨간색은 원래 위치에 있는 점, 노란색은 지면으로 옮긴 점입니다. 마지막 열은 발표 표 1에 보고된 지면 높이 추정 오차(RMSE)입니다.

| 실험 환경 | 원본 점군 | 단순 복원 | 제안 방법 | 지면 높이 RMSE (m) |
| --- | --- | --- | --- | ---: |
| A · 평평한 복도 | ![복도 원본](docs/images/results/corridor-raw.png) | ![복도 단순 복원](docs/images/results/corridor-naive.png) | ![복도 제안 방법](docs/images/results/corridor-ours.png) | 0.022 |
| B · 구덩이 | ![구덩이 원본](docs/images/results/pit-raw.png) | ![구덩이 단순 복원](docs/images/results/pit-naive.png) | ![구덩이 제안 방법](docs/images/results/pit-ours.png) | 0.035 |
| C · 내려가는 계단 | ![계단 원본](docs/images/results/stairs-raw.png) | ![계단 단순 복원](docs/images/results/stairs-naive.png) | ![계단 제안 방법](docs/images/results/stairs-ours.png) | 0.021 |

평평한 복도(A)에서는 두 방법 모두 반사로 비어 보이던 바닥을 복원했습니다. 지면 아래의 모든 점을 바닥으로 옮기는 단순 복원은 구덩이(B)와 계단(C)의 단차까지 메웠습니다. 제안 방법은 주변의 허상 점을 복원하면서 두 지형의 형상을 보존했습니다.

해당 연구는 2026년 평창에서 개최된 KRoC에서 「대칭점 검사를 활용한 실내 LiDAR 지면 반사 복원 방법」 이름으로 발표되었습니다.

[KRoC 논문 최종본 (PDF)](docs/KROC_논문_최종.pdf)
