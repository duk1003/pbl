"""Shared settings for the grid engines."""


def grid_travel_settings(data):
    default = data.get("travel_steps", 0)
    overrides = data.get("edge_travel_steps", {})
    if not isinstance(overrides, dict) or any(
            type(value) is not int or value < 0 for value in (default, *overrides.values())):
        raise ValueError("연결도로 주행시간은 0 이상의 정수 step으로 입력하세요.")
    return default, overrides


def grid_travel_ticks(extra_steps):
    return 1 + extra_steps if extra_steps else 0


def search_scale(data):
    """How many times the default search limits an exact DP may use."""
    scale = data.get("dp_search_scale", 1)
    if type(scale) is not int or not 1 <= scale <= 100:
        raise ValueError("정확한 DP의 탐색 한도 배수는 1~100의 정수로 입력하세요.")
    return scale
