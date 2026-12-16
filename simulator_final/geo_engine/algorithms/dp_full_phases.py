"""Signal control shared by the DP policies that use MPC's green phases."""
if "." in __package__:
    from ..clearance import next_green_tick
    from ..simulator import DirectionControl
else:
    from clearance import next_green_tick
    from simulator import DirectionControl

from .phase_programs import SignalPrograms, planned_green_steps


class FullPhaseControl(DirectionControl):
    def __init__(self, intersections, settings, time_step):
        green_steps = planned_green_steps(settings, time_step)
        super().__init__({"policy": settings["policy"], "pattern": "combined_only", "first": green_steps},
                         cycle_green_steps=green_steps)
        self.programs = SignalPrograms(intersections, green_steps)

    def patterns_at(self, intersection):
        return self.programs.patterns_at(intersection)

    def candidate_phases(self, intersection, tick):
        return self.programs.candidate_phases(intersection, tick)

    def choose(self, intersection, block, tick=None):
        if tick is None:
            tick = next_green_tick(0, block * len(self.block), self.cycle_green_steps)
        return self.candidate_phases(intersection, tick)[0]
