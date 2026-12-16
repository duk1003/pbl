"""Give priority to the oldest eligible vehicle at the head of a lane."""


def oldest_waiting(queues, tick=None):
    return min(((queue[0].waiting_since, queue[0].input_order)
                for queue in queues if tick is None or queue[0].queued_since <= tick),
               default=(float("inf"), float("inf")))
