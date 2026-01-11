from math import sin, cos, sqrt, atan2, acos, pi
import math
from ..curve import Curve, Curvature, Line, Arc
from ..interpolation import utils


def _mod2pi(x: float) -> float:
    return x % (2 * pi)


def _LSL(th0: float, th1: float, k: float) -> tuple[bool, float, float, float]:
    C = cos(th1) - cos(th0)
    S = 2 * k + sin(th0) - sin(th1)
    r = 1 / k
    s1 = r * _mod2pi(atan2(C, S) - th0)
    tmp = 2 + 4 * k**2 - 2 * cos(th0 - th1) + 4 * k * (sin(th0) - sin(th1))
    if tmp < 0:
        return False, None, None, None
    s2 = r * sqrt(tmp)
    s3 = r * _mod2pi(th1 - atan2(C, S))
    return True, s1, s2, s3


def _RSR(th0: float, th1: float, k: float) -> tuple[bool, float, float, float]:
    C = cos(th0) - cos(th1)
    S = 2 * k - sin(th0) + sin(th1)
    r = 1 / k
    s1 = r * _mod2pi(th0 - atan2(C, S))
    tmp = 2 + 4 * k**2 - 2 * cos(th0 - th1) - 4 * k * (sin(th0) - sin(th1))
    if tmp < 0:
        return False, None, None, None
    s2 = r * sqrt(tmp)
    s3 = r * _mod2pi(atan2(C, S) - th1)
    return True, s1, s2, s3


def _LSR(th0: float, th1: float, k: float) -> tuple[bool, float, float, float]:
    C = cos(th0) + cos(th1)
    S = 2 * k + sin(th0) + sin(th1)
    r = 1 / k
    tmp = -2 + 4 * k**2 + 2 * cos(th0 - th1) + 4 * k * (sin(th0) + sin(th1))
    if tmp < 0:
        return False, None, None, None
    s2 = r * sqrt(tmp)
    s1 = r * _mod2pi(atan2(-C, S) - atan2(-2, k * s2) - th0)
    s3 = r * _mod2pi(atan2(-C, S) - atan2(-2, k * s2) - th1)
    return True, s1, s2, s3


def _RSL(th0: float, th1: float, k: float) -> tuple[bool, float, float, float]:
    C = cos(th0) + cos(th1)
    S = 2 * k - sin(th0) - sin(th1)
    r = 1 / k
    tmp = -2 + 4 * k**2 + 2 * cos(th0 - th1) - 4 * k * (sin(th0) + sin(th1))
    if tmp < 0:
        return False, None, None, None
    s2 = r * sqrt(tmp)
    s1 = r * _mod2pi(th0 - atan2(C, S) + atan2(2, k * s2))
    s3 = r * _mod2pi(th1 - atan2(C, S) + atan2(2, k * s2))
    return True, s1, s2, s3


def _RLR(th0: float, th1: float, k: float) -> tuple[bool, float, float, float]:
    C = cos(th0) - cos(th1)
    S = 2 * k - sin(th0) + sin(th1)
    r = 1 / k
    tmp = (6 - 4 * k**2 + 2 * cos(th0 - th1) + 4 * k * (sin(th0) - sin(th1))) / 8
    if abs(tmp) > 1:
        return False, None, None, None
    s2 = r * _mod2pi(2 * pi - acos(tmp))
    s1 = r * _mod2pi(th0 - atan2(C, S) + k * s2 / 2)
    s3 = r * _mod2pi(th0 - th1 + k * (s2 - s1))
    return True, s1, s2, s3


def _LRL(th0: float, th1: float, k: float) -> tuple[bool, float, float, float]:
    C = cos(th1) - cos(th0)
    S = 2 * k + sin(th0) - sin(th1)
    r = 1 / k
    tmp = (6 - 4 * k**2 + 2 * cos(th0 - th1) - 4 * k * (sin(th0) - sin(th1))) / 8
    if abs(tmp) > 1:
        return False, None, None, None
    s2 = r * _mod2pi(2 * pi - acos(tmp))
    s1 = r * _mod2pi(-th0 + atan2(C, S) + k * s2 / 2)
    s3 = r * _mod2pi(th1 - th0 + k * (s2 - s1))
    return True, s1, s2, s3

# Tuple of solver functions
_sol_fns = (_LSL, _RSR, _LSR, _RSL, _RLR, _LRL)
# Tuple of associated sequences of curvatures
_curvatures = (
    (Curvature.CCW, Curvature.S, Curvature.CCW),
    (Curvature.CW, Curvature.S, Curvature.CW),
    (Curvature.CCW, Curvature.S, Curvature.CW),
    (Curvature.CW, Curvature.S, Curvature.CCW),
    (Curvature.CW, Curvature.CCW, Curvature.CW),
    (Curvature.CCW, Curvature.CW, Curvature.CCW),
)


def _std_dubins(p0, th0, p1, th1, k):
    """
    Return scaled and rotated dubins problem where p0 is in (0,0) and p1 in (1,0)
    """
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    scale = math.hypot(dx, dy) / 2
    ang = atan2(dy, dx)
    k_std = scale * k
    return _mod2pi(th0 - ang), _mod2pi(th1 - ang), k_std, scale


def _curve_element_from_dubins_segment(p, th, seg_len, curvature, r):
    """
    Create a Curve element for one segment and return element and new pose.
    """
    x, y = p
    if curvature == Curvature.S:
        # Straight line
        start = p
        end = (x + seg_len * cos(th)), y + seg_len * sin(th)
        el = Line(start, end)
        return el, end[0], end[1], th
    else:
        # Arc
        if curvature == Curvature.CCW:
            cx = x - r * sin(th)
            cy = y + r * cos(th)
        elif curvature == Curvature.CW:
            cx = x + r * sin(th)
            cy = y - r * cos(th)
        else:
            raise ValueError
        start_angle = atan2(y - cy, x - cx) % (2 * pi)
        angle_change = curvature.value * (seg_len / r)
        end_angle = (start_angle + angle_change) % (2 * pi)
        el = Arc((cx, cy), r, start_angle, end_angle, curvature)
        nx = cx + r * cos(end_angle)
        ny = cy + r * sin(end_angle)
        nth = th + angle_change
        return el, nx, ny, nth


def _dubins_curve(p0: list[float], tangent0: list[float], p1: list[float], tangent1: list[float], R: float) -> Curve:
    """
    shortest path with limited radius between two poses
    """
    k = 1.0 / R  # Curvature
    th0 = atan2(tangent0[1], tangent0[0])
    th1 = atan2(tangent1[1], tangent1[0])
    th0_std, th1_std, k_std, scale = _std_dubins(p0, th0, p1, th1, k)

    # Try all solution types, and select shortest
    rec_L = math.inf
    best_config = None
    shortest = None
    for i, fn in enumerate(_sol_fns):
        # Find candidate segment lengths
        ok, s1, s2, s3 = fn(th0_std, th1_std, k_std)
        if not ok:
            continue
        L = s1 + s2 + s3
        if L < rec_L:
            rec_L = L
            shortest = [s1, s2, s3]
            best_config = _curvatures[i]
    assert rec_L < math.inf, "Found no valid dubins path."
    # Scale back from standard formulation
    shortest = [s * scale for s in shortest]

    # Build curve elements in world coordinates
    r = 1.0 / k
    p = p0
    th = th0
    elements = []
    for seg_len, curvature in zip(shortest, best_config):
        elem, nx, ny, th = _curve_element_from_dubins_segment(p, th, seg_len, curvature, r)
        p = (nx, ny)
        elements.append(elem)

    return Curve(elements)


def _dubins2L_segment(
    p0: list[float],
    tangent0: list[float],
    p1: list[float],
    tangent1: list[float],
    R: float,
    link_length: float,
) -> Curve:
    """Create elements of snake path between two contects. First and last elements are
    straight lines of length link_length. Middle section is Dubins path.

    Args:
        p0 (list[float]): Starting point. [x, y].
        tangent0 (list[float]): Path tangent in starting point.
        p1 (list[float]): End point. [x, y].
        tangent1 (list[float]): Path tangent in end point.
        R (float): Minimum turning radius.
        link_length (float): Snake link length.

    Returns:
        Curve: Resulting curve
    """
    # First line element
    line0_x0, line0_y0 = p0
    tangent0_len = math.hypot(*tangent0)
    line0_x1 = line0_x0 + link_length * tangent0[0] / tangent0_len
    line0_y1 = line0_y0 + link_length * tangent0[1] / tangent0_len
    line0 = Line(p0, [line0_x1, line0_y1])
    # Last line element
    line1_x1, line1_y1 = p1
    tangent1_len = math.hypot(*tangent1)
    line1_x0 = line1_x1 - link_length * tangent1[0] / tangent1_len
    line1_y0 = line1_y1 - link_length * tangent1[1] / tangent1_len
    line1 = Line([line1_x0, line1_y0], p1)
    # Middle dubins part
    dubins_section = _dubins_curve(
        [line0_x1, line0_y1], tangent0, [line1_x0, line1_y0], tangent1, R
    )
    return line0 + dubins_section + line1


def dubins2L_curve(
    points: list[list[float]],
    normals: list[list[float]],
    sides: list[str],
    R: float,
    L: float,
) -> Curve:
    """Create snake path from contact normals. Adjacent to each contact is a
    straight segment of length 2*link_length. These segments are connected with
    Dubins paths.

    Args:
        points (list[list[float]]): Contact points.
        normals (list[list[float]]): Contact normals.
        sides (list[str]): Side of snake where contacts occur. Each element should be either "left", "l", "right" or "r".
        R (float): Minimum turning radius.
        L (float): Link length of snake.

    Returns:
        Curve: Resulting path.
    """
    assert len(points) == len(normals) == len(sides)
    tangents = utils.contact_tangents(normals, sides)
    crv = Curve()
    for i in range(len(points) - 1):
        crv += _dubins2L_segment(
            points[i], tangents[i], points[i + 1], tangents[i + 1], R, L
        )
    return crv