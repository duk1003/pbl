"""State transitions and cost accumulation shared by the network DP policies."""
from . import FULL_PHASE_DP_POLICIES, FULL_PHASE_HYBRID_POLICY, dp_approx, dp_exact, dp_greedy

if "." in __package__:
    from ..clearance import GREEN_STEPS, green_index, is_all_red, next_green_tick
else:
    from clearance import GREEN_STEPS, green_index, is_all_red, next_green_tick


class NetworkDP:
    def __init__(self, sim, deadline):
        self.sim = sim
        self.deadline = (deadline or 10000) if sim.control.policy == "dp_exact" else None
        self.plan = {}
        self.blocks = hasattr(sim.control, "block")
        self.span = len(sim.control.block) if self.blocks else 1
        self.cycle_green_steps = getattr(sim.control, "cycle_green_steps", GREEN_STEPS)
        self.nodes = [n for n in sim.intersections if getattr(n, "signalized", True)]
        self.lanes = [lane for node in sim.intersections
                      for edge in node.inward_edges if edge for lane in edge.lanes]
        self.vehicles = [v for _, v in sim.pending]

    def extra_state(self):
        s = self.sim
        if self.blocks:
            return tuple(s.exiting)
        return s.deadlocked, s._stationary_checked

    def signals(self):
        control = self.sim.control
        return control.directions if self.blocks else control.active

    def save(self):
        s = self.sim
        return (s.tick, tuple(s.pending), tuple(s.arrivals), self.extra_state(),
                self.signals().copy(), [tuple(lane.vehicles) for lane in self.lanes],
                [(v.progression, v.queued_since, v.entered_at, v.arrived_at) for v in self.vehicles])

    def restore(self, state):
        s = self.sim
        (s.tick, pending, arrived, extra,
         active, queues, records) = state
        if self.blocks:
            s.exiting[:] = extra
        else:
            s.deadlocked, s._stationary_checked = extra
        signals = self.signals()
        signals.clear()
        signals.update(active)
        s.pending.clear()
        s.pending.extend(pending)
        s.arrivals[:] = arrived
        for lane, queue in zip(self.lanes, queues):
            lane.vehicles.clear()
            lane.vehicles.extend(queue)
        for v, record in zip(self.vehicles, records):
            v.progression, v.queued_since, v.entered_at, v.arrived_at = record

    def key(self):
        # Each layer has a single time and therefore identical pending releases.
        s = self.sim
        if self.blocks:
            active = tuple((v.input_order, v.queued_since) for v in s.exiting)
        else:
            active = tuple((point, phase, end) for point, (phase, end) in s.control.active.items()
                           if end > green_index(s.tick, self.cycle_green_steps))
        queues = tuple(tuple((v.input_order, v.progression, v.queued_since) for v in lane.vehicles)
                       for lane in self.lanes)
        return active, queues

    def ranked_phases(self, node):
        control = self.sim.control
        if control.policy in FULL_PHASE_DP_POLICIES:
            return control.candidate_phases(node, self.sim.tick)
        if self.blocks:
            scores = []
            for i, edge in enumerate(node.inward_edges):
                if edge is None:
                    continue
                queues = [lane.vehicles for lane in edge.lanes if lane.vehicles]
                count = sum(1 for _ in control.projected_crossings(node, i, queues, self.sim.tick))
                oldest = min((q[0].queued_since for q in queues), default=float("inf"))
                scores.append((-count, oldest, i))
            return [i for _, _, i in sorted(scores)] or [0]
        counts = [0] * 4
        oldest = [float('inf')] * 4
        for direction, edge in enumerate(node.inward_edges):
            for lane in edge.lanes:
                if not lane.vehicles:
                    continue
                head = lane.vehicles[0]
                movement = head.route[head.progression].movement
                if not head.next_edge.may_put(head):
                    continue
                for phase, pattern in enumerate(control.patterns):
                    if pattern.allows(direction, movement):
                        counts[phase] += 1
                        oldest[phase] = min(oldest[phase], head.queued_since)
        return sorted(range(4), key=lambda p: (-counts[p], oldest[p], control.durations[p], p))

    def actions(self):
        s = self.sim
        if is_all_red(s.tick, self.cycle_green_steps):
            return iter(({},))
        nodes = self.nodes if self.blocks else [
            n for n in self.nodes
            if s.control.active.get(n.point, (0, 0))[1] <= green_index(s.tick, self.cycle_green_steps)]
        if s.control.policy == FULL_PHASE_HYBRID_POLICY:
            return dp_greedy.actions(s, nodes, self.span, self.ranked_phases, self.decision_tick(s.tick))
        if s.control.policy == "dp_greedy":
            return dp_greedy.actions(s, nodes, self.span, self.ranked_phases)

        points = [n.point for n in nodes]
        ranks = [self.ranked_phases(n) for n in nodes]
        if self.deadline is not None:
            return dp_exact.actions(self, nodes, points, ranks)
        return dp_approx.actions(s, points, ranks)

    def decision_tick(self, start, blocks=1):
        return (next_green_tick(start, blocks * self.span, self.cycle_green_steps)
                if self.blocks else start + blocks)

    def advance(self, action, end):
        s = self.sim
        waiting = 0
        for offset in range(min(self.decision_tick(s.tick), end) - s.tick):
            event = s.step(action if offset == 0 else {})
            moved = {v for v, _ in event["moved"]}
            waiting += sum(v.queued_since < s.tick and v.id not in moved
                           for lane in self.lanes for v in lane.vehicles)
            if s.complete or getattr(s, "deadlocked", False):
                break
        return waiting

    def choose(self):
        s = self.sim
        green_tick = green_index(s.tick, self.cycle_green_steps)
        if is_all_red(s.tick, self.cycle_green_steps) or (self.blocks and green_tick % self.span):
            return {}
        if s.tick in self.plan:
            return self.plan[s.tick]
        if not self.blocks and all(s.control.active.get(n.point, (0, 0))[1] > green_tick
                                   for n in s.intersections):
            return {}
        root = self.save()
        exact = self.deadline is not None
        end = self.deadline if exact else self.decision_tick(s.tick, dp_approx.HORIZON)
        # State -> (least accumulated waiting ticks, snapshot, chosen actions).
        layer = {self.key(): (0, root, [])}
        best_complete = None
        fallback = None
        transitions = 0
        # Bound peak storage and work independently of the simulation deadline.
        state_size = len(self.vehicles) + len(self.lanes) + 1
        transition_limit = dp_exact.transition_limit(state_size)
        try:
            while layer and next(iter(layer.values()))[1][0] < end:
                following = {}
                for cost, state, path in layer.values():
                    self.restore(state)
                    s.release_vehicles()
                    actions = self.actions()
                    ready = self.save()
                    steps = min(self.decision_tick(s.tick), end) - s.tick
                    for action in actions:
                        transitions += steps
                        if exact and transitions > transition_limit:
                            raise dp_exact.PlanningError(dp_exact.LIMIT_MESSAGE)
                        self.restore(ready)
                        value = cost + self.advance(action, end)
                        history = path + [action]
                        if fallback is None:
                            fallback = history[0]
                        if s.complete:
                            if best_complete is None or value < best_complete[0]:
                                best_complete = value, history
                            continue
                        if getattr(s, "deadlocked", False) or (best_complete and value >= best_complete[0]):
                            continue
                        key = self.key()
                        if key not in following or value < following[key][0]:
                            if exact:
                                dp_exact.check_state_limit(following, state_size, len(history))
                            following[key] = value, self.save(), history
                if not exact:
                    following = dp_approx.retain_states(following)
                layer = following
            if exact:
                self.plan = dp_exact.completed_plan(best_complete, root[0], end, self.decision_tick)
                return self.plan[root[0]]
            candidates = [(cost, path) for cost, _, path in layer.values()]
            if best_complete:
                candidates.append(best_complete)
            if candidates:
                return min(candidates, key=lambda entry: entry[0])[1][0]
            return fallback or {}
        finally:
            self.restore(root)
