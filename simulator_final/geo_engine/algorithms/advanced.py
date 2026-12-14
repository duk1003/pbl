"""Configure the fixed-time and predictive controllers for web and CLI runs."""

from math import isfinite

from .mpc import MPCControl, SignalPrograms
from .webster import WebsterControl


def make_control(sim, settings):
    policy = settings["policy"]
    green_steps = settings.get("green_steps", 3)
    if type(green_steps) is not int or not 1 <= green_steps <= 60:
        raise ValueError("녹색 길이는 1~60 step으로 입력하세요.")
    if policy == "webster":
        last_release = float(sim.pending[-1][0]) if sim.pending else 0
        design = float(settings.get("design_seconds", max(60, last_release + float(sim.time_step))))
        cycle = float(settings.get("max_cycle_seconds", 60))
        if not all(isfinite(value) and value > 0 for value in (design, cycle)):
            raise ValueError("설계 시간과 최대 주기는 양수여야 합니다.")
        return WebsterControl(sim, green_steps, design, cycle)

    horizon = settings.get("horizon", 2)
    if type(horizon) is not int or not 1 <= horizon <= 4:
        raise ValueError("MPC 예측 구간은 1~4블록으로 입력하세요.")
    return MPCControl(sim, SignalPrograms(sim.intersections, green_steps), policy, horizon)
