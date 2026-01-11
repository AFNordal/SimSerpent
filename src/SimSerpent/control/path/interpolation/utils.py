def contact_tangents(normals: list[list[float]], sides: list[str]):
    """
    Calculate tangents from normals and sides.

    Args:
        normals (list[list[float]]): List of normal vectors.
        sides (list[str]): List of sides ('left', 'right', 'l', 'r').

    Returns:
        list: List of tangent vectors.
    """
    assert len(normals) == len(sides)
    assert all(s.lower() in ("left", "right", "l", "r") for s in sides)
    tangents = []
    # Convert normals + sides to tangents
    for n, s in zip(normals, sides):
        t = (n[1], -n[0]) if s.lower() in ("left", "l") else (-n[1], n[0])
        tangents.append(t)
    return tangents
