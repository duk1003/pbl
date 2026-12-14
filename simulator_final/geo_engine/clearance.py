"""The common all-red clock for every signalized junction."""

GREEN_STEPS = 3
CYCLE_STEPS = GREEN_STEPS + 1


def is_all_red(tick):
    return tick % CYCLE_STEPS == GREEN_STEPS


def count_all_red(start, end):
    return end // CYCLE_STEPS - start // CYCLE_STEPS


def green_index(tick):
    """Number of non-clearance steps before this tick."""
    return tick - tick // CYCLE_STEPS


def next_green_tick(start, green_steps):
    index = green_index(start) + green_steps
    return index + index // GREEN_STEPS


def display_patterns(patterns, arm_count, signalized=True):
    masks = [pattern.allowed for pattern in patterns]
    if signalized:
        masks.append(tuple((False, False, False) for _ in range(arm_count)))
    return masks
