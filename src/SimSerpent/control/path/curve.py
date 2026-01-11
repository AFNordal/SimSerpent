import math
from abc import ABC, abstractmethod
from enum import Enum
from typing import Union


class Curvature(Enum):
    """Represents curvature of arc (CCW or CW) or line (S)"""

    CCW = 1  # Counter-ClockWise
    CW = -1  # ClockWise
    S = 0  # Straight


class CurveElement(ABC):
    """Abstract class for general curve element."""

    @abstractmethod
    def length(self) -> float:
        """
        Return the length of the curve element.

        Returns:
            float: The length.
        """
        pass

    @abstractmethod
    def point_at(self, s: float) -> list[float]:
        """Return the (x, y) point at distance s along the curve element.

        Args:
            s (float): Distance along element.

        Returns:
            list[float]: The point [x, y].
        """
        pass

    @abstractmethod
    def tangent_at(self, s: float) -> list[float]:
        """Return the unit tangent in the positive direction at distance s along the curve element.

        Args:
            s (float): Distance along element.

        Returns:
            list[float]: The unit tangent [x, y].
        """
        pass

    def normal_at(self, s: float) -> list[float]:
        """Return the unit normal pointing right at distance s along the curve element.

        Args:
            s (float): Distance along element.

        Returns:
            list[float]: The unit normal pointing right [x, y].
        """
        return [self.tangent_at(s)[1], -self.tangent_at(s)[0]]

    @abstractmethod
    def get_render_points(self, interval: float) -> list[list[float]]:
        """Return points suitable for rendering the element.

        Args:
            interval (float): Curve length between consecutive points in curved segments.

        Returns:
            list[list[float]]: The list of points.
        """
        pass

    @abstractmethod
    def points_at_dist_from(
        self, point: list[float], dist: float
    ) -> tuple[list[list[float]], list[float]]:
        """Return all points on the element that are at distance dist from the given point.

        Args:
            point (list[float]): The point to measure from.
            dist (float): The distance.

        Returns:
            tuple: A tuple of resulting points and distances.
                list[list[float]]: The resulting points.
                list[float]: The respective distances along the curve element.
        """
        pass

    @abstractmethod
    def closest_point(self, point: list[float]) -> tuple[float, float]:
        """Finds the closest point on the curve element to the given point.

        Args:
            point (list[float]): The point [x, y].

        Returns:
            tuple: A tuple of (distance along path, distance to point).
                float: Distance along the path.
                float: Distance to the point.
        """
        pass


class Line(CurveElement):
    """A line segment."""
    def __init__(self, start: list[float], end: list[float]):
        """
        Args:
            start (list[float]): Start point of line. [x, y].
            end (list[float]): End point of line. [x, y].
        """
        self.start = start
        self.end = end
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        self._length = math.hypot(dx, dy)
        assert self._length > 0, "Line length must be positive"
        self._direction = (dx / self._length, dy / self._length)

    def _project(self, point: list[float]) -> tuple[float, float]:
        """Parameterize point in terms of shortest distance from line and distance along line to projection of point.

        Args:
            point (list[float]): Point to project.

        Returns:
            u (float): Shortest distance from point to line.
            q (float): Distance along line to projection of point.
        """
        nx, ny = self.normal_at(0)
        x, y = point
        x0, y0 = self.start
        tx, ty = self.tangent_at(0)
        # Transpose problem to avoid divide-by-0
        if abs(tx) > abs(ty):
            u = (y - y0 - (x - x0) * ty / tx) / (ny - nx * ty / tx)
            q = (x - x0 - u * nx) / tx
        else:
            u = (x - x0 - (y - y0) * tx / ty) / (nx - ny * tx / ty)
            q = (y - y0 - u * ny) / ty
        return u, q

    def length(self) -> float:
        return self._length

    def point_at(self, s: float) -> list[float]:
        assert 0 <= s <= self._length, "s out of bounds"
        return [self.start[0] + self._direction[0] * s, self.start[1] + self._direction[1] * s]

    def tangent_at(self, s: float) -> list[float]:
        assert 0 <= s <= self._length, "s out of bounds"
        return self._direction

    def get_render_points(self, interval: float) -> list[list[float]]:
        return [self.point_at(0), self.point_at(self._length)]

    def points_at_dist_from(self, point: list[float], dist: float) -> tuple[list[list[float]], list[float]]:
        # This is roughly equivalent to circle-line intersection
        u, q = self._project(point)
        # Check if point is too far away from line
        if abs(u) > dist:
            return [], []
        # Find collision points and check if they are within line segment
        w = math.sqrt(dist * dist - u * u)
        points = []
        dists_along = []
        if 0 <= q - w <= self._length:
            points.append(self.point_at(q - w))
            dists_along.append(q - w)
        if 0 <= q + w <= self._length:
            points.append(self.point_at(q + w))
            dists_along.append(q + w)
        return points, dists_along

    def closest_point(self, point: list[float]) -> tuple[float, float]:
        u, q = self._project(point)
        if 0 <= q <= self._length:
            return q, abs(u)
        elif q < 0:
            return 0, math.hypot(self.start[0] - point[0], self.start[1] - point[1])
        else:
            return self._length, math.hypot(self.end[0] - point[0], self.end[1] - point[1])


class Arc(CurveElement):
    """A circle arc."""
    def __init__(
        self,
        center: list[float],
        radius: float,
        start_angle: float,
        end_angle: float,
        dir: Curvature,
    ):
        """
        Args:
            center (list[float]): center point. [x, y].
            radius (float): radius.
            start_angle (float): clockwise angle from positive x-axis where arc starts.
            end_angle (float): clockwise angle from positive x-axis where arc ends.
            dir (Curvature): direction of arc. Must be CW or CCW.
        """
        assert radius > 0
        assert dir in (Curvature.CCW, Curvature.CW)
        assert 0 <= start_angle < (2 * math.pi)
        assert 0 <= end_angle < (2 * math.pi)

        self.center = center
        self.radius = radius
        self.start_angle = start_angle
        self.end_angle = end_angle
        self.dir = dir
        self._signed_angle_diff = self.dir.value * self._angle_along(self.end_angle)
        self._length = abs(self._signed_angle_diff) * self.radius

    def length(self) -> float:
        return self._length

    def point_at(self, s: float) -> list[float]:
        assert 0 <= s <= self._length, "s out of bounds"
        theta = self.start_angle + self.dir.value * s / self.radius
        return [
            self.center[0] + self.radius * math.cos(theta),
            self.center[1] + self.radius * math.sin(theta),
        ]

    def tangent_at(self, s: float) -> list[float]:
        assert 0 <= s <= self._length, "s out of bounds"
        theta = (
            self.start_angle
            + self.dir.value * abs(self.start_angle - self.end_angle) * s / self._length
        )
        return [-self.dir * math.sin(theta), self.dir * math.cos(theta)]

    def get_render_points(self, interval: float) -> list[list[float]]:
        n_points = math.ceil(self._length / interval) + 1
        points = []
        for i in range(n_points):
            if i == n_points - 1:
                # Avoid floating point error
                points.append(self.point_at(self._length))
            else:
                points.append(self.point_at(i * self._length / n_points))
        return points

    def points_at_dist_from(self, point: list[float], dist: float) -> tuple[list[list[float]], list[float]]:
        # This is roughly equivalent to a circle-circle intersection.
        cx, cy = self.center
        x, y = point
        r = self.radius
        d = math.hypot(cx - x, cy - y)
        # Triangle inequality to confirm validity
        if d > r + dist or d + dist < r or d + r < dist:
            return [], []
        cos_alpha = (r**2 + d**2 - dist**2) / (2 * r * d)
        # Ignore floating point error from division. We already checked that triangle is valid.
        cos_alpha = min(max(-1, cos_alpha), 1)
        # Cosine rule
        alpha = math.acos(cos_alpha)  # range [0, pi]
        theta = math.atan2(y - cy, x - cx) % (2 * math.pi)
        cand1 = (theta - alpha) % (2 * math.pi)
        cand2 = (theta + alpha) % (2 * math.pi)

        # Check if candidates are on arc and find respective distances along arc
        points = []
        dists_along = []
        if self._angle_within(cand1):
            dist_along = self._angle_along(cand1) * r
            points.append(self.point_at(dist_along))
            dists_along.append(dist_along)
        if self._angle_within(cand2):
            dist_along = self._angle_along(cand2) * r
            points.append(self.point_at(dist_along))
            dists_along.append(dist_along)
        return points, dists_along

    def _angle_within(self, angle: float) -> bool:
        """Check if an angle falls between arc's start and end angle.

        Args:
            angle (float): Angle to check.

        Returns:
            bool: Result.
        """
        assert 0 <= angle <= 2 * math.pi
        if self.dir == Curvature.CCW:
            if self.start_angle <= self.end_angle:
                return self.start_angle <= angle <= self.end_angle
            else:
                return self.start_angle <= angle or angle <= self.end_angle
        else:
            if self.start_angle >= self.end_angle:
                return self.start_angle >= angle >= self.end_angle
            else:
                return self.start_angle >= angle or angle >= self.end_angle

    def _angle_along(self, angle: float) -> float:
        """Return angle between arc's start angle and argument, in arc's positive direction.

        Args:
            angle (float): Argument angle.

        Returns:
            float: Resulting angle.
        """
        assert 0 <= angle <= 2 * math.pi
        if self.dir == Curvature.CCW:
            if self.start_angle < angle:
                return angle - self.start_angle
            else:
                return 2 * math.pi + angle - self.start_angle
        else:
            if self.start_angle < angle:
                return 2 * math.pi + self.start_angle - angle
            else:
                return self.start_angle - angle

    def closest_point(self, point: list[float]) -> tuple[float, float]:
        angle0 = math.atan2(
            self.center[1] - point[1],
            self.center[0] - point[0],
        ) % (2 * math.pi)
        angle1 = (angle0 + math.pi) % (2 * math.pi)
        if self._angle_within(angle0):
            s = self._angle_along(angle0) * self.radius
            p = self.point_at(s)
            d = math.hypot(p[0] - point[0], p[1] - point[1])
            return s, d
        elif self._angle_within(angle1):
            s = self._angle_along(angle1) * self.radius
            p = self.point_at(s)
            d = math.hypot(p[0] - point[0], p[1] - point[1])
            return s, d
        else:
            p0 = self.point_at(0)
            d0 = math.hypot(p0[0] - point[0], p0[1] - point[1])
            p1 = self.point_at(self._length)
            d1 = math.hypot(p1[0] - point[0], p1[1] - point[1])
            if d0 <= d1:
                return 0, d0
            else:
                return self._length, d1


class Curve:
    """A general 2d curve, built from CurveElements"""

    def __init__(self, elements: list[CurveElement] = []):
        """
        Args:
            elements (list[CurveElement]): Curve elements.
        """
        self.elements = elements
        self._length = sum(el.length() for el in elements)

    def __add__(self, other: Union["Curve", CurveElement]):
        if isinstance(other, Curve):
            new = Curve(self.elements + other.elements)
            return new
        elif isinstance(other, CurveElement):
            new = Curve(self.elements + [other])
            return new
        else:
            return NotImplemented

    def __radd__(self, other: CurveElement):
        if isinstance(other, CurveElement):
            new = Curve([other] + self.elements)
            return new
        else:
            return NotImplemented

    def __iadd__(self, other: "Curve"):
        if isinstance(other, Curve):
            self.concatenate(other)
            return self
        else:
            return NotImplemented

    def concatenate(self, other: "Curve"):
        """
        Concatenates another curve to this curve.

        Args:
            other (Curve): The curve to concatenate.
        """
        self.elements += other.elements
        self._length += other.length()

    def append(self, element: CurveElement):
        """
        Appends a curve element to the end of the curve.

        Args:
            element (CurveElement): The element to append.
        """
        self.elements.append(element)
        self._length += element.length()

    def prepend(self, element: CurveElement):
        """
        Prepends a curve element to the beginning of the curve.

        Args:
            element (CurveElement): The element to prepend.
        """
        self.elements.insert(0, element)
        self._length += element.length()

    def length(self) -> float:
        """Return the total length of the curve.

        Returns:
            float: The length.
        """
        return self._length

    def element_at(self, s: float) -> tuple[CurveElement, float]:
        """Return the curve element at distance s along the curve and the local distance along that element.

        Args:
            s (float): The distance along the curve.

        Returns:
            tuple: A tuple of the element and local distance.
                CurveElement: The found element.
                float: The corresponding local distance.
        """
        assert 0 <= s <= self._length, "s out of bounds"
        accumulated = 0
        for i, element in enumerate(self.elements):
            elem_length = element.length()
            if accumulated + elem_length >= s:
                return element, s - accumulated
            accumulated += elem_length

    def point_at(self, s: float) -> list[float]:
        """Return the (x, y) point at distance s along the curve.

        Args:
            s (float): Distance along the curve.

        Returns:
            list[float]: The point [x, y].
        """
        element, s_local = self.element_at(s)
        return element.point_at(s_local)

    def tangent_at(self, s: float) -> list[float]:
        """Return unit tangent in positive direction at distance s along the curve.

        Args:
            s (float): Distance along curve.

        Returns:
            list[float]: Unit normal pointing right. [x, y].
        """
        element, s_local = self.element_at(s)
        return element.tangent_at(s_local)

    def normal_at(self, s: float) -> list[float]:
        """Return unit normal pointing right at distance s along the curve.

        Args:
            s (float): Distance along curve.

        Returns:
            list[float]: Unit normal pointing right. [x, y].
        """
        return (self.tangent_at(s)[1], -self.tangent_at(s)[0])

    def get_render_points(self, interval: float) -> list[list[float]]:
        """Return points suitable for rendering the curve. This results in only two points per line segment.

        Args:
            interval (float): Curve length between consecutive points in curved segments.

        Returns:
            list[list[float]]: List of points.
        """
        points = [self.point_at(0)]
        for element in self.elements:
            points += element.get_render_points(interval)[1:]
        return points

    def equally_spaced_points(self, dist: float, n_points: int, start_dist: float) -> list[list[float]]:
        """Return sequence of points equally spaced (Cartesian distance) along curve, in positive direction.

        Args:
            dist (float): Cartesian distance between consecutive points.
            n_points (int): Number of returned points.
            start_dist (float): Distance along curve to first point.

        Returns:
            list[list[float]]: Points.
        """
        # Keep track of segment where previous point was found
        current_element, dist_on_current = self.element_at(start_dist)
        search_element_index = self.elements.index(current_element)
        # Keep track of which element we are searching on
        current_search_element = current_element
        points = [self.point_at(start_dist)]
        for i in range(1, n_points):
            # Iterate through curve elements until we find next point
            while True:
                if search_element_index >= len(self.elements):
                    raise ValueError(f"Cannot fit {n_points} points with distance {dist} on curve.")
                current_search_element = self.elements[search_element_index]
                ps, dists_along = current_search_element.points_at_dist_from(points[-1], dist)
                # No candidate points on current_search_element. Continue to next one.
                if len(ps) == 0:
                    search_element_index += 1
                    dist_on_current = 0
                    continue
                # One candidate point
                elif len(ps) == 1:
                    # If this is behind us, continue searching. Otherwise, save point
                    if dists_along[0] < dist_on_current:
                        search_element_index += 1
                        dist_on_current = 0
                        continue
                    else:
                        dist_on_current = dists_along[0]
                        points.append(ps[0])
                        current_element = current_search_element
                        break
                # Two candidate points
                elif len(ps) == 2:
                    # Save first point that is not behind us. If both are behind, keep searching
                    if dists_along[0] < dists_along[1]:
                        # if current_element is current_search_element:
                        if dists_along[0] >= dist_on_current:
                            dist_on_current = dists_along[0]
                            points.append(ps[0])
                            current_element = current_search_element
                            break
                        elif dists_along[1] >= dist_on_current:
                            dist_on_current = dists_along[1]
                            points.append(ps[1])
                            current_element = current_search_element
                            break
                        else:
                            search_element_index += 1
                            dist_on_current = 0
                            continue
                    else:
                        # if current_element is current_search_element:
                        if dists_along[1] >= dist_on_current:
                            dist_on_current = dists_along[1]
                            points.append(ps[1])
                            current_element = current_search_element
                            break
                        elif dists_along[0] >= dist_on_current:
                            dist_on_current = dists_along[0]
                            points.append(ps[0])
                            current_element = current_search_element
                            break
                        else:
                            search_element_index += 1
                            dist_on_current = 0
                            continue
                else:
                    raise RuntimeError
        return points

    def closest_point(self, point: list[float]) -> tuple[float, float]:
        record_dist = math.inf
        s_to_record = 0
        search_dist_along = 0
        for element in self.elements:
            s, d = element.closest_point(point)
            if d < record_dist:
                record_dist = d
                s_to_record = search_dist_along + s
            search_dist_along += element.length()
        return s_to_record, record_dist


if __name__ == "__main__":
    # Example usage
    # line = Line((0, 0), (3, 4))
    # print("Line length:", line.length())
    # print("Point at s=2:", line.point_at(2))
    # print("normal at s=2:", line.normal_at(2))
    # print("Tangent at s=2:", line.tangent_at(2))

    arc = Arc((1, 0), 2.5, 0, math.pi)
    print(arc.points_at_dist_from([2.5, 3], 2))
