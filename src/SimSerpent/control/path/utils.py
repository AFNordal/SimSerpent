import math

def contacts_to_obstacle_centers(contacts: list[dict], offset: float) -> list[float]:
    """
    Calculate obstacle centers from contact points and normals.

    Args:
        contacts (list[dict]): List of contact dictionaries with 'point' and 'normal'.
        offset (float): Offset distance.

    Returns:
        list[list[float]]: List of obstacle center points.
    """
    contact_points = list(c["point"] for c in contacts)
    normals = list(c["normal"] for c in contacts)
    assert len(normals) == len(contact_points)

    obstacle_centers = []
    for p, n in zip(contact_points, normals):
        length = math.hypot(*n)
        obstacle_centers.append([p[0] + offset * n[0] / length, p[1] + offset * n[1] / length])

    return obstacle_centers
