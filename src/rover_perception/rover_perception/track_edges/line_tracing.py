# Joins white-line points found in consecutive image rows into continuous lines.
import numpy as np

MAX_GAP = 4.0       # m: longest gap a line is still joined across
HISTORY = 4         # number of last points used to estimate the line direction
MAX_SLOPE = 1.5     # lateral metres per metre forward: direction limit
GATE = 0.35         # m: allowed deviation from the predicted position
GATE_GROWTH = 0.35  # gate increase per metre of distance


def trace_lines(rows):
    # rows: [(x, [y, ...]), ...] ordered from the car outwards; a fork inherits the start of its parent line
    segments = []
    for x, lateral_positions in rows:
        extended = set()
        for y in lateral_positions:
            best = None
            for index, segment in enumerate(segments):
                last_x, last_y = segment[-1]
                if last_x >= x or x - last_x > MAX_GAP:
                    continue
                if len(segment) > 1:
                    reference = max(0, len(segment) - 1 - HISTORY)
                    slope = (last_y - segment[reference][1]) / (last_x - segment[reference][0])
                else:
                    slope = 0.0
                slope = max(-MAX_SLOPE, min(MAX_SLOPE, slope))
                error = abs(y - last_y - slope * (x - last_x))
                if error < GATE + GATE_GROWTH * (x - last_x) and (best is None or error < best[0]):
                    best = (error, index)
            if best is None:
                segments.append([(x, y)])
            elif best[1] in extended:
                segments.append(segments[best[1]][:-1] + [(x, y)])  # fork
            else:
                extended.add(best[1])
                segments[best[1]].append((x, y))
    return [np.array(segment) for segment in segments if len(segment) >= 4]
