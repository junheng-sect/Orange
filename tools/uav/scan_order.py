"""按三维总路程对单个观察点的标签排序，计入下一航点。"""
import numpy as np
from orange_gates import LIMITS


def shortest_order(start, points, finish):
    """Return the ID order and total 3D Euclidean distance, including the fixed finish."""
    keys = sorted(points)
    n = len(keys)
    if n > LIMITS['inspection']['max_tags']:
        raise ValueError('more than 10 distinct tags at one observation point')
    if not n:
        return (), float(np.linalg.norm(start - finish))
    p = np.asarray([points[key] for key in keys])
    distances = np.linalg.norm(p[:, None] - p[None, :], axis=2)
    initial = np.linalg.norm(p - start, axis=1)
    final = np.linalg.norm(p - finish, axis=1)
    dp = {(1 << i, i): (initial[i], (keys[i],)) for i in range(n)}
    for mask in range(1, 1 << n):
        for i in range(n):
            if not mask & (1 << i) or mask == 1 << i:
                continue
            previous = mask ^ (1 << i)
            dp[mask, i] = min((dp[previous, j][0] + distances[j, i],
                               dp[previous, j][1] + (keys[i],))
                              for j in range(n) if previous & (1 << j))
    distance, order = min((dp[(1 << n) - 1, i][0] + final[i], dp[(1 << n) - 1, i][1])
                          for i in range(n))
    return order, float(distance)
