# 다중 교차로 자동 테스트 입력

세 도로망의 **시뮬레이터 입력 JSON 36개**가 있습니다. [케이스 목록](index.json)과 각 입력의 `test_case`에서 가정한 상황, 총 차량 수, 마지막 유입 시각, 권장 실행 한도를 확인할 수 있습니다. 합성 입력은 생성 시드와 시간대별 차량 수도 포함합니다. 모든 입력에서 **1스텝은 1초**입니다.

| 접두사 | 도로망 | 입력 수 | 차량 범위 |
| --- | --- | ---: | ---: |
| `bucheon_2x3` | 부천의 도약로와 계남로에 있는 여섯 교차로의 2×3 격자 모형 | 14 | 2–660대 |
| `arterial` | 신호교차로 세 곳을 잇는 동서 간선도로와 남북 생활도로 | 11 | 2–450대 |
| `complex` | 서쪽 순환로와 동쪽·남쪽 분기가 중앙 교차로에서 만나는 구조 | 11 | 2–780대 |

| 케이스 이름 | 가정한 상황 |
| --- | --- |
| `minimal` | 간선 차량과 측면 차량 각 한 대를 흘려보내는 기본 동작 확인 |
| `sparse` | 한밤중처럼 차량이 드문드문 유입 |
| `balanced` | 여러 진행 방향에 비교적 고르게 분포한 수요 |
| `commute` | 출근 방향인 동쪽 간선과 합류도로에 약 80% 집중 |
| `changing_flow` | 동쪽, 서쪽, 남북 방향이 45초 간격으로 번갈아 우세 |
| `platoons` | 상류 신호에서 풀리는 차량 무리가 20초 간격으로 유입 |
| `left_turn` | 주차장·진입로 주변에서 보호 좌회전 경로에 약 80% 집중 |
| `pedestrians` | 학교 하교 시간의 남북 통과·좌회전 수요와 가상 보행자 양보 |
| `bottleneck` | 공사로 하류 연결로 한 곳의 직진 차로 저장 용량이 1대로 줄어듦 |
| `pulse_recovery` | 행사 종료 직후 15초 동안 약 80% 유입 후 수요 완화 |
| `extreme` | 90초 동안 모든 교통 흐름이 과밀해지고 연결로 두 곳의 저장 용량도 감소 |
| `sample_mon_night`, `sample_mon_am`, `sample_mon_pm` | 부천 교통량 집계를 바탕으로 생성된 야간·오전·오후 차량 CSV의 첫 120초를 2×3 격자에 옮긴 입력 |

부천 CSV 표본은 저장소의 합성 차량 기록을 사용합니다. 실제 도로 길이와 주행 시간은 2×3 격자 모형의 값으로 단순화됩니다. [부천 원본 데이터 설명](../multi_traffic_simulator/bucheon/README.md)

## 실행

`multi_with_dp`의 웹 화면에 개별 JSON을 불러온 뒤 **알고리즘 비교**를 실행하면 FIFO, Greedy, 고정 순환, Max Pressure, 근사 DP, 정확한 DP, DP(2) + Greedy에 같은 차량과 도로를 적용합니다. 정확한 DP는 `minimal`에서 시작하는 편이 적합합니다. 혼잡 입력에서는 마감 전 완주에 실패하거나 탐색 한도에 도달할 수 있습니다.

워크스페이스 루트에서 Webster식 고정 시간제와 MPC 후보 방식 세 가지도 실행할 수 있습니다.

```powershell
python multi_traffic_simulator/signal_experiment.py --scenario test_input_auto/arterial__commute.json --policy fixed --max-steps 420 --design-seconds 120
python multi_traffic_simulator/signal_experiment.py --scenario test_input_auto/complex__minimal.json --policy mpc --mpc-candidates compare --max-steps 48
```

입력을 다시 만들거나 특정 정책용 JSON을 생성하려면 아래 명령을 사용합니다. 정책을 지정한 출력은 기본 입력과 이름이 다릅니다.

```powershell
python test_input_auto.py
python test_input_auto.py --case bucheon_2x3__minimal --policy dp_exact
python multi_with_dp/geo_engine/simulator.py test_input_auto/bucheon_2x3__minimal--dp_exact.json --max-steps 48 --json
python test_input_auto.py --case bucheon_2x3__sample_mon_am --policy bucheon_tod
python multi_traffic_simulator/geo_engine/simulator.py test_input_auto/bucheon_2x3__sample_mon_am--bucheon_tod.json --max-steps 480 --json
```
