"""Choose a direction at each pattern boundary; all controllers share the same signals."""
import random
from bisect import bisect_right

PATTERNS = {"straight_first": ("G", "B"), "combined_first": ("B", "G"),
            "separate": ("G", "L")}


def fifo(options, rng):
    return min(options, key=lambda item: item[1])[0]


def greedy(options, rng):
    return min(options, key=lambda item: (-item[2], item[1]))[0]


def random_direction(options, rng):
    return rng.choice(options)[0]


POLICIES = {"fifo": fifo, "greedy": greedy, "random": random_direction}


def pattern_block(settings):
    if not isinstance(settings, dict):
        raise ValueError("신호 제어 설정은 JSON 객체여야 합니다.")
    pattern = settings.get("pattern", "straight_first")
    first, second = (settings.get(key, 1) for key in ("first", "second"))
    if (not isinstance(pattern, str) or pattern not in PATTERNS
            or not all(type(x) is int and 1 <= x <= 60 for x in (first, second))):
        raise ValueError("신호 패턴과 각 구간 길이(1~60단계)를 확인하세요.")
    first_light, second_light = PATTERNS[pattern]
    return (first_light,) * first + (second_light,) * second + ("R",)


def lane_capacities(block):
    return tuple(sum(light in (permission, "B") for light in block)
                 for permission in ("L", "G"))


def plan(timeline, settings, policy, seed):
    block = pattern_block(settings)
    left_capacity, straight_capacity = lane_capacities(block)
    lanes = [[] for _ in range(8)]
    times = [[] for _ in lanes]
    for t in sorted(timeline):
        for rank,(d,turn,car) in enumerate(timeline[t]):
            k = 2*d + (turn=="S")
            lanes[k].append((t,rank,car))
            times[k].append(t)
    goal = tuple(map(len, lanes))
    rng = random.Random(seed)
    schedule = {"phases": [], "grants": []}

    if not any(goal):
        return schedule

    def choices(t, counts):
        options = []
        for d in range(4):
            left,straight = (2*d,2*d+1)
            size = [bisect_right(times[k],t)-counts[k] for k in (left,straight)]
            oldest = min((lanes[k][counts[k]][:2] for k,n in zip((left,straight),size) if n),
                         default=(float("inf"),float("inf")))
            score = min(size[0], left_capacity) + min(size[1], straight_capacity)
            options.append((d,oldest,score))
        return options

    def advance(t, counts, direction, render=False):
        counts = list(counts)
        delay = 0
        for light in block:
            grants = []
            lights = ["R"]*4
            lights[direction] = light
            for offset,permission in enumerate(("L","G")):
                k = 2*direction+offset
                j = counts[k]
                if light in (permission,"B") and j < goal[k] and times[k][j] <= t:
                    grants.append(lanes[k][j][2])
                    counts[k] += 1
            delay += sum(bisect_right(row,t) for row in times)-sum(counts)
            if render:
                schedule["phases"].append(lights)
                schedule["grants"].append(grants)
            t += 1
            if tuple(counts) == goal or t > 10000:
                break
        return t,tuple(counts),delay

    start = (0,)*8
    if policy != "dp":
        counts = start
        t = 1
        while t <= 10000:
            direction = POLICIES[policy](choices(t,counts),rng)
            t,counts,_ = advance(t,counts,direction,True)
            if counts==goal:
                return schedule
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
            for direction,_,_ in choices(t,counts):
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
    return schedule
