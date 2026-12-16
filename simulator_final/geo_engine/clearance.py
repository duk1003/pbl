"""Allocate one all-red step for every three green steps."""

GREEN_STEPS = 3


def _block_start(block, cycle_green_steps):
    green = block * cycle_green_steps
    return green + green // GREEN_STEPS


def _block_position(tick, cycle_green_steps):
    # Invert the rounded start time to find the block containing this tick.
    block = (GREEN_STEPS * (tick + 1) - 1) // ((GREEN_STEPS + 1) * cycle_green_steps)
    return block, tick - _block_start(block, cycle_green_steps)


def is_all_red(tick, cycle_green_steps=GREEN_STEPS):
    _, offset = _block_position(tick, cycle_green_steps)
    return offset >= cycle_green_steps


def count_all_red(start, end, cycle_green_steps=GREEN_STEPS):
    return end - start - (green_index(end, cycle_green_steps) - green_index(start, cycle_green_steps))


def green_index(tick, cycle_green_steps=GREEN_STEPS):
    """Number of non-clearance steps before this tick."""
    block, offset = _block_position(tick, cycle_green_steps)
    return block * cycle_green_steps + min(offset, cycle_green_steps)


def next_green_tick(start, green_steps, cycle_green_steps=GREEN_STEPS):
    index = green_index(start, cycle_green_steps) + green_steps
    block, offset = divmod(index, cycle_green_steps)
    return _block_start(block, cycle_green_steps) + offset


def display_patterns(patterns, arm_count, signalized=True):
    masks = [pattern.allowed for pattern in patterns]
    if signalized:
        masks.append(tuple((False, False, False) for _ in range(arm_count)))
    return masks
