"""Makes small exports for the tests, so that they need neither Rust nor a saved file."""

import copy
import json
import math

RADIUS = 10.0


def document(closed=False, runs=None):
    """An export of a 20 m straight or of a round circuit, with two drives along its center."""
    length = math.tau * RADIUS if closed else 20.0
    count = math.ceil(length / 0.1)
    places = [_place(closed, length * i / count) for i in range(count + 1)]
    if closed:
        places[-1] = (*places[0][:2], math.tau)
    left, right = (
        [(x - side * math.sin(turn), y + side * math.cos(turn)) for x, y, turn in places]
        for side in (2.0, -2.0)
    )
    gates = [("start", None, 0)]
    if closed:
        gates += [("checkpoint", number, count * number // 4) for number in (1, 2, 3)]
    gates.append(("finish", None, count))
    if runs is None:
        runs = [run(closed, "finish", 1010, 20.0), run(closed, "exit", 333, 9.0)]
    return copy.deepcopy(
        {
            "schema": "unitlap-export",
            "schema_version": 1,
            "producer": {"crate_version": "0.1.0", "os": "test", "arch": "test"},
            "sample_period_ms": 1,
            "control_period_ms": 10,
            "track": {
                "name": "oval" if closed else "left corner",
                "closed": closed,
                "length": length,
                "road_width": 4.0,
                "gates": [
                    {
                        "kind": kind,
                        "number": number,
                        "distance": length * i / count,
                        "x": places[i][0],
                        "y": places[i][1],
                        "heading": places[i][2],
                        "left": list(left[i]),
                        "right": list(right[i]),
                    }
                    for kind, number, i in gates
                ],
                "road": {
                    "distance": [length * i / count for i in range(count + 1)],
                    "x": [place[0] for place in places],
                    "y": [place[1] for place in places],
                    "heading": [place[2] for place in places],
                    "left_x": [x for x, _ in left],
                    "left_y": [y for _, y in left],
                    "right_x": [x for x, _ in right],
                    "right_y": [y for _, y in right],
                },
            },
            "vehicle": {"disk_radius": 0.9},
            "runs": runs,
        }
    )


def run(closed, outcome, elapsed_ms, speed, checkpoints=None, kind="fixed_speed"):
    if checkpoints is None:
        checkpoints = [250, 500, 750] if closed and outcome == "finish" else []
    places = [_place(closed, speed * ms / 1000) for ms in range(elapsed_ms + 1)]
    ticks = math.ceil(elapsed_ms / 10)
    requested = [0.02 if tick % 40 < 20 else -0.01 for tick in range(ticks)]
    clearance = [1.1] * (elapsed_ms + 1)
    if outcome == "exit":
        clearance[-1] = -0.0004
    return {
        "log_version": 1,
        "type": kind,
        "delay_ms": 100,
        "outcome": outcome,
        "elapsed_ms": elapsed_ms,
        "checkpoints": [{"number": i, "time_ms": ms} for i, ms in enumerate(checkpoints, 1)],
        "min_clearance": {"value": min(clearance), "time_ms": clearance.index(min(clearance))},
        "samples": {
            "x": [place[0] for place in places],
            "y": [place[1] for place in places],
            "heading": [place[2] for place in places],
            "speed": [speed] * (elapsed_ms + 1),
            "clearance": clearance,
        },
        "controls": {
            "requested_curvature": requested,
            # The delay of 100 ms is 10 ticks.
            "applied_curvature": ([0.0] * 10 + requested)[:ticks],
            "requested_acceleration": None if kind == "fixed_speed" else [0.0] * ticks,
        },
    }


def encoded(content):
    return json.dumps(content).encode()


def _place(closed, distance):
    if not closed:
        return -25.0 + distance, 0.0, 0.0
    turn = distance / RADIUS
    return -25.0 + RADIUS * math.sin(turn), RADIUS * (1 - math.cos(turn)), turn
