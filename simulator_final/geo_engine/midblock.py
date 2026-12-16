"""Roads with fewer lanes between junctions than at the stop line.

Such a road is split where it widens. Its through lanes end at a fork, an unsignalised point where
a car moves into the approach lane for its turn once that lane has room. A full approach lane then
stops the through lane behind it under the ordinary storage rule.
"""

from math import ceil, floor

TURN_BAY_METERS = 60
RIGHT_ONLY = (2,)


def feeders(movements, count):
    """The through lane behind each stop-line lane, counted from the centre line.

    A straight-and-right lane splits into straight and right where the stop line has a right-only
    lane. Every other added lane is a left-turn bay beside the innermost lane.
    """
    extra = len(movements) - count
    right = 0
    while right < extra and movements[-1 - right] == RIGHT_ONLY:
        right += 1
    return tuple(max(0, min(count - 1, lane - (extra - right))) for lane in range(len(movements)))


def settings(data, as_number):
    counts = data.get("midblock_lanes", {})
    if not isinstance(counts, dict) or any(type(count) is not int or count < 1 for count in counts.values()):
        raise ValueError("midblock_lanes에는 도로별 중간 차로 수를 1 이상의 정수로 입력하세요.")
    if counts and "geographic" not in data:
        raise ValueError("midblock_lanes는 지리 좌표 도로망에서만 사용할 수 있습니다.")
    bay = as_number(data.get("turn_bay_m", TURN_BAY_METERS), "turn_bay_m")
    if not 6 <= bay <= 1000:
        raise ValueError("회전 차로 길이는 6~1000m로 입력하세요.")
    return counts, float(bay)


def widens(edge, count, bay, road_meters, *, entry):
    """Whether the road needs a fork. An entry road is drawn and queued beyond its simulated stub."""
    if count is None or count == len(edge.lanes):
        return False
    if count > len(edge.lanes):
        raise ValueError(f"{edge.id}: 도로 중간 차로 수는 정지선 차로 수보다 많을 수 없습니다.")
    return entry or bay < road_meters


def split_shape(shape, distances, bay):
    """Cut a road line `bay` metres before its end."""
    remaining = sum(distances) - bay
    for i, distance in enumerate(distances):
        if remaining < distance:
            share = remaining / distance
            cut = tuple(a + (b - a) * share for a, b in zip(shape[i], shape[i + 1]))
            before = shape[:i + 1] if share > 0 else shape[:i]
            return (*before, cut), (cut, *shape[i + 1:])
        remaining -= distance
    raise ValueError("The widened part must be shorter than the road")


def approach_ticks(edge, bay, road_meters, time_step, *, entry):
    # The two parts together take as long to drive as the undivided road.
    if entry:
        return edge.travel_ticks
    seconds = sum(edge.travel_seconds) * bay / road_meters
    return max(1, min(edge.travel_ticks - 1, ceil(seconds / float(time_step) - 1e-9)))


def car_count(meters, car_meters):
    return max(1, floor(meters / car_meters))
