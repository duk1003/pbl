"""Choose a direction at each pattern boundary; all controllers share the same signals."""
from lane_queues import DEFAULT_LANE_COUNTS, include_right_grants, planning_queues

ROUND_ROBIN = "round_robin"
SHARED_DP = "dp_shared"
FIXED_DIRECTIONS = (2, 3, 1, 0)  # East, west, south, north in NSEW indices.
PATTERNS = {"straight_first": ("G", "B"), "combined_first": ("B", "G"),
            "separate": ("G", "L")}
PERMITTED = {"G": ("S",), "B": ("L", "S"), "L": ("L",), "R": ()}


def fifo(options):
    return min(options, key=lambda item: item[1])[0]


def greedy(options):
    return min(options, key=lambda item: (-item[2], item[1]))[0]


POLICIES = {"fifo": fifo, "greedy": greedy}


def plan(timeline, settings, policy, seed=None, lane_counts=DEFAULT_LANE_COUNTS):
    if not isinstance(settings, dict):
        raise ValueError("신호 제어 설정은 JSON 객체여야 합니다.")
    pattern = settings.get("pattern", "straight_first")
    first, second = (settings.get(key, 1) for key in ("first", "second"))
    if (not isinstance(pattern, str) or pattern not in PATTERNS
            or not all(type(x) is int and 1 <= x <= 60 for x in (first, second))):
        raise ValueError("신호 패턴과 각 구간 길이(1~60단계)를 확인하세요.")
    first_light, second_light = PATTERNS[pattern]
    block = [first_light]*first + [second_light]*second + ["R"]
    right_turns = settings.get("right_turns", "yield")
    if right_turns not in ("yield", "independent"):
        raise ValueError("우회전 방식은 yield 또는 independent로 입력하세요.")
    queues, right_grants = planning_queues(timeline, lane_counts, policy == SHARED_DP or right_turns == "independent")
    right_finish = max(right_grants, default=0)
    goal = queues.goal
    schedule = {"phases": [], "grants": []}

    def record(grants, direction, light):
        lights = ["R"] * 4
        lights[direction] = light
        schedule["phases"].append(lights)
        schedule["grants"].append(grants)

    if not any(goal):
        return include_right_grants(schedule, right_grants)

    def choices(t, counts):
        arrived = queues.arrived_at(t)
        options = []
        for d in range(4):
            oldest = min((queues.entries[k][counts[k]][:2] for k in queues.protected[d]
                          if counts[k] < arrived[k]),
                         default=(float("inf"),float("inf")))
            score = 0
            if policy == "greedy":
                projected = list(counts)
                for light in block:
                    for lane, end in queues.protected_moves(d, PERMITTED[light], projected, arrived):
                        score += end - projected[lane]
                        projected[lane] = end
            options.append((d,oldest,score))
        return options

    def advance(t, counts, direction, render=False):
        counts = list(counts)
        delay = 0
        for light in block:
            arrived = queues.arrived_at(t)
            moves = queues.protected_moves(direction, PERMITTED[light], counts, arrived)
            queues.add_right_turns(moves, counts, arrived)
            if render:
                record(queues.grant_ids(moves, counts), direction, light)
            for k, end in moves:
                counts[k] = end
            delay += sum(arrived) - sum(counts)
            t += 1
            if t > 10000 or (tuple(counts) == goal and (not render or t > right_finish)):
                break
        return t,tuple(counts),delay

    start = (0,) * len(goal)
    if policy not in ("dp", SHARED_DP):
        counts = start
        t = 1
        while t <= 10000:
            if policy == ROUND_ROBIN:
                block_index = (t - 1) // len(block)
                direction = FIXED_DIRECTIONS[block_index % len(FIXED_DIRECTIONS)]
            else:
                direction = POLICIES[policy](choices(t, counts))
            t,counts,_ = advance(t,counts,direction,True)
            if counts==goal:
                return include_right_grants(schedule, right_grants)
        raise ValueError("10000단계 내에 차량 통과를 완료하지 못했습니다.")

    # At a pattern boundary all directions are eligible, including the previous one.
    costs = {start: 0}
    history = []
    stored = 0
    best = (float("inf"),float("inf"))
    best_depth = None
    finish = None
    for t in range(1,10001,len(block)):
        following,parents = {},{}
        for counts,cost in costs.items():
            if cost > best[0]:
                continue
            for direction in range(4):
                nt,nc,extra = advance(t,counts,direction)
                state = nc
                total = cost + extra
                if nc == goal:
                    if (total, nt) >= best:
                        continue
                    best,best_depth,finish = (total,nt),len(history)+1,state
                else:
                    if total > best[0] or total >= following.get(state,float("inf")):
                        continue
                    following[state] = total
                parents[state] = (counts,direction)
        history.append(parents)
        stored += len(parents)
        if stored > 200000:
            raise ValueError("DP 누적 상태가 20만 개를 넘었습니다.")
        costs = following
        if not costs:
            break
    if best_depth is None:
        raise ValueError("10000단계 내에 차량 통과를 완료하지 못했습니다.")
    path = []
    state = finish
    for i in reversed(range(best_depth)):
        state,direction = history[i][state]
        path.append(direction)
    counts = start
    t = 1
    for direction in reversed(path):
        t,counts,_ = advance(t,counts,direction,True)
    return include_right_grants(schedule, right_grants)
