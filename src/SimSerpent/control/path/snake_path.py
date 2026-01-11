import math
from .interpolation import dubins2L


class SnakePath:
    """A snake path parameterized in time."""

    def __init__(self, path_description: dict, snake_description: dict):
        """
        Args:
            trajectory_description (dict): Trajectory description.
            snake_description (dict): Snake description.
        """
        contacts = path_description.get("contacts")
        points = list(c["point"] for c in contacts)
        normals = list(c["normal"] for c in contacts)
        sides = list(c["side"] for c in contacts)
        interpolation_method = path_description.get("interpolation_method", "dubins2L")
        self.link_length = snake_description.get("link_length_m")
        R = path_description.get("turning_radius_m")
        joint_range_deg = snake_description.get("joint_range_deg")
        # Find minimum feasible turning radius for snake
        min_truning_radius = max(
            self.link_length / 2.0,
            self.link_length / (2.0 * math.sin(math.radians(joint_range_deg) / 2.0)),
        )
        if R is None:
            R = min_truning_radius
        elif R < min_truning_radius:
            raise ValueError(f"Spcified turning radius {R}m not physically feasible.")

        if interpolation_method == "dubins2L":
            self.curve = dubins2L.dubins2L_curve(points, normals, sides, R, self.link_length)
        # Add new interpolation methods here
        else:
            raise NotImplementedError(
                f"{interpolation_method} is not a known interpolation method."
            )

        self.n_links = snake_description.get("n_links")

    def to_snake_pose(self, start_dist: float, unit: str = "deg") -> list[float]:
        """Calculate pose of snake laying on path.

        Args:
            start_dist (float): Distance along curve to rear end of tail link.
            unit (str, optional): Unit of returned joint angles. "deg" or "rad. Defaults to "deg".

        Returns:
            list[float]: Snake pose. First three elements are coordinates and heading of tail link. The rest are joint angles.
        """
        pose = self.curve.point_at(start_dist)
        link_endpoints = self.curve.equally_spaced_points(
            self.link_length, self.n_links + 1, start_dist
        )
        current_heading = 0
        for i in range(len(link_endpoints) - 1):
            p0 = link_endpoints[i]
            p1 = link_endpoints[i + 1]
            link_heading = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
            joint_angle = ((link_heading - current_heading + math.pi) % (2 * math.pi)) - math.pi
            current_heading = link_heading
            if unit == "rad":
                pose.append(joint_angle)
            elif unit == "deg":
                pose.append(math.degrees(joint_angle))
        return pose

    def point_at(self, s: float) -> list[float]:
        """Return point at distance along trajectory.

        Args:
            s (float): distance parameter.

        Returns:
            list[float]: Point.
        """
        assert s <= self.curve.length()
        return self.curve.point_at(s)
    
    def closest_point(self, point: list[float]) -> tuple[float, float]:
        """
        Find the closest point on the path to the given point.

        Args:
            point (list[float]): The point [x, y].

        Returns:
            tuple: (distance along path to nearest point, distance to point).
        """
        return self.curve.closest_point(point)

    def plot(self):
        """
        Plot the snake path using matplotlib.
        """
        from matplotlib import pyplot as plt
        disp_points = self.curve.get_render_points(0.01)
        plt.plot(list(i[0] for i in disp_points), list(i[1] for i in disp_points))
        plt.show()


# demo/test:
if __name__ == "__main__":
    from matplotlib import pyplot as plt
    import matplotlib
    import random

    matplotlib.use("webagg")
    points = [[0, 1], [1, 0], [2, 1], [1.5, 2]]
    normals = [[1, 0], [0, 1], [1, 1], [-1, 0]]
    sides = ["l", "l", "r", "l"]
    R = 0.2
    L = 0.3
    c = dubins2L.dubins2L_curve(
        points,
        normals,
        sides,
        R,
        L,
    )
    disp_points = c.get_render_points(0.01)
    l = 0.5
    pose_points = c.equally_spaced_points(l, 5, 2)


    ax = plt.axes()
    for p, n, s in zip(points, normals, sides):
        ax.arrow(p[0], p[1], n[0] / 10, n[1] / 10)
    ax.plot(list(i[0] for i in disp_points), list(i[1] for i in disp_points))
    ax.scatter(list(i[0] for i in pose_points), list(i[1] for i in pose_points))
    for p in pose_points:
        circ = plt.Circle(p, l, fill=False)
        ax.add_patch(circ)

    for i in range(100):
        P = [random.random() * 2.7, random.random() * 2.1]
        s, d = c.closest_point(P)
        x, y = c.point_at(s)
        ax.plot((x, P[0]), (y, P[1]))
    ax.set_aspect("equal")
    plt.show()
