# 지도 도로망 추출기

지정한 사각 영역의 OpenStreetMap 도로를 [Grid 시뮬레이터](../grid_traffic_simulator/README.md)가 읽는 JSON으로 변환합니다. Python 3.10 이상과 표준 라이브러리를 사용합니다.

## 공릉역 주변에서 실행

프로젝트 루트에서 실행합니다. `--bbox` 인수 순서는 **남쪽 위도, 서쪽 경도, 북쪽 위도, 동쪽 경도**입니다. 아래 좌표는 공릉역 주변의 예시 범위입니다.

```powershell
.\map_road_importer\start_importer.cmd --bbox 37.6235 127.0710 37.6275 127.0755 --output gongneung_new_map.json
```

Windows 실행 파일은 사용자 폴더에 설치된 Python, `py`, PATH의 `python` 순서로 Python 3.10 이상을 찾습니다. 다른 운영체제에서는 명령의 실행 파일 부분을 `python3 -B -m map_road_importer`로 바꾸세요.

기본값은 Overpass API에서 지도 데이터를 받습니다. 오프라인에서 실행하려면 해당 영역을 포함하는 OpenStreetMap `.osm` 또는 Overpass `.json` 파일을 지정합니다.

```powershell
.\map_road_importer\start_importer.cmd --bbox 37.6235 127.0710 37.6275 127.0755 --osm map.osm --output gongneung_new_map.json
```

파일 이름만 지정하면 시나리오와 보고서가 [extracted](extracted/) 폴더에 저장됩니다. 다른 폴더에 내보내려면 `--output`에 폴더가 포함된 경로를 지정합니다.

- **저장된 도로망**에서 **공릉역**을 골라 **예제** 또는 **혼잡 예제**를 누른 뒤 **자동 재생**을 누르면 예제 차량이 움직입니다. 두 예제는 하나의 도로망 JSON에 저장되며, 일반 차량은 `vehicles`, 혼잡 차량은 `demand_presets.congestion`에 들어 있습니다. 새로 추출한 파일은 **목록 새로고침** 후 선택할 수 있습니다. 새 시나리오에는 **예제 차량 생성**이나 **차량 추가**로 차량을 넣을 수 있습니다.
- `*.report.json`에는 OSM 노드 ID, 위도·경도, 채택한 경로의 도로 ID와 추정 길이, 제외한 도로가 들어 있습니다. `osm_traffic_signal`은 원본 지도에 신호등 표시가 있던 지점을 뜻합니다. `lane_approaches`에는 각 진입 방향에서 사용한 OSM 웨이, 원래 차로 태그, 적용 여부와 누락·불일치 사유가 들어 있습니다.

## 변환 범위

기본 출력은 실제 좌표를 보존합니다. 도로가 공유하는 OSM 노드로 연결 관계를 판정하고, 중간 굴곡과 비스듬한 교차로, 일반 일방통행을 유지합니다. 선택 경계에서 잘린 연결은 외부 출입구로 변환합니다. 간선과 일반 주거 도로를 가져오며 조건부 일방통행과 접근 제한 도로는 제외합니다. 기존 직각 격자 형식이 필요하면 `--grid`를 지정합니다.

가져온 자동차 도로에서 OSM이 신호등으로 표시한 지점을 `geographic.signalized_nodes`에 넣습니다. 이 지점에만 선택한 신호 정책을 적용합니다. 나머지 교차로는 출구에 들어갈 수 있는 차량 중 먼저 대기한 차량을 단계당 한 대씩 통과시킵니다. 지도에 등록되지 않은 현장 신호는 시나리오에 지점 ID를 추가해 지정할 수 있습니다.

방향별 차로 수와 회전 표시는 각 교차로 바로 앞의 OSM 구간에서 읽습니다. 예를 들어 `turn:lanes:forward=left|through|through;right`는 해당 방향의 왼쪽부터 좌회전, 직진, 직진·우회전 차로로 내보냅니다. 차로 수를 양방향 합계로만 알고 방향별 수를 확인할 수 없으면 시뮬레이터 기본 차로 구성을 사용합니다. 방향별 차로 수만 알 수 있으면 개수는 유지하고, 표시가 불명확한 차로에서는 시뮬레이션이 연결된 도로로의 직진·좌회전·우회전을 허용합니다. 각 근거와 미확인 항목은 보고서에서 확인할 수 있습니다.

차로별 회전 표시는 차량 경로와 신호 통과에 적용됩니다. 도로의 각 좌표 구간에 방향별 `maxspeed` 또는 공통 `maxspeed`를 가져오며, 숫자로 된 제한속도가 없으면 도로 등급별 추정 주행 속도를 내보냅니다. 시나리오에 구간별 평균 주행속도를 직접 설정할 수 있습니다. 별도로 기록된 법적 회전 제한, 현장 신호 주기와 차량 진입 기록은 별도 데이터가 필요합니다.

지도 데이터 © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright). [Overpass 쿼리 명세](https://wiki.openstreetmap.org/wiki/OverpassQL)
