#tính quỹ đạo, kiểm tra mô phỏng

"""Quỹ đạo sáu khớp: xuất phát và kết thúc khi đứng yên."""

import numpy as np

V_MAX = 0.25   # rad/s
A_MAX = 0.50   # rad/s^2
J_MAX = 2.00   # rad/s^3

def vector6(value):
    value = np.asarray(value, dtype=float)

    if value.shape != (6,) or not np.isfinite(value).all():
        raise ValueError("Cần đúng 6 số hữu hạn")

    return value

def duration_for(q0, q1):
    delta = np.abs(vector6(q1) - vector6(q0))

    by_v = 1.875 * delta / V_MAX 
    #từ hàm quintic, max V = 1.875 *abs (delta q)/T -> T: thời gian tối thiểu theo giới hạn vận tốc

    by_a = np.sqrt(
        (10 / np.sqrt(3)) * delta / A_MAX
    )

    by_j = np.cbrt(
        60 * delta / J_MAX
    )

    return float(
        max(
            2.0,
            by_v.max(),
            by_a.max(),
            by_j.max(),
        )
    )

def quintic(q0, q1, T, times): #tính quỹ đạo quintic 
    q0 = vector6(q0)
    q1 = vector6(q1)

    if not np.isfinite(T) or T <= 0:
        raise ValueError("T phải dương, hữu hạn")

    times = np.atleast_1d(
        np.asarray(times, dtype=float)
    )

    if times.ndim != 1 or not np.isfinite(times).all():
        raise ValueError(
            "times phải là một dãy số hữu hạn"
        )

    u = np.clip(
        times / T,
        0.0,
        1.0,
    )[:, None] #giới hạn u trong khoảng 0-1, chuyển dãy thời gian thành một cột

    delta = q1 - q0

    s = 10*u**3 - 15*u**4 + 6*u**5

    ds = (
        30*u**2 - 60*u**3 + 30*u**4
    ) / T

    dds = (
        60*u - 180*u**2 + 120*u**3
    ) / T**2

    ddds = (
        60 - 360*u + 360*u**2
    ) / T**3

    q = q0 + s * delta
    v = ds * delta
    a = dds * delta
    j = ddds * delta

    return q, v, a, j

def plan(q0, q1, lower, upper):
    q0 = vector6(q0)
    q1 = vector6(q1)

    lower = vector6(lower)
    upper = vector6(upper)

    if np.any(lower >= upper):
        raise ValueError(
            "Giới hạn khớp không hợp lệ"
        )

    margin = 0.02

    for q in (q0, q1):
        if (
            np.any(q < lower + margin)
            or np.any(q > upper - margin)
        ):
            raise ValueError(
                "Góc nằm ngoài vùng giới hạn có dự phòng"
            )

    T = duration_for(q0, q1)

    count = int(np.ceil(T / 0.05)) + 1

    times = np.linspace(
        0.0,
        T,
        count,
    )

    q, v, a, j = quintic(
        q0,
        q1,
        T,
        times,
    )

    return times, q, v, a, j