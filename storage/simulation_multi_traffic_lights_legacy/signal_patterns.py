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

    def advance(t, counts, direction):
        counts = list(counts)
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
            schedule["phases"].append(lights)
            schedule["grants"].append(grants)
            t += 1
            if tuple(counts) == goal or t > 10000:
                break
        return t, tuple(counts)

    start = (0,)*8
    counts = start
    t = 1
    while t <= 10000:
        direction = POLICIES[policy](choices(t,counts),rng)
        t, counts = advance(t, counts, direction)
        if counts==goal:
            return schedule
    raise ValueError("10000단계 내에 차량 통과를 완료하지 못했습니다.")
