"""How many trees look like copies of a neighbour: the same mesh at about the same size and turn, close by. A street of
them reads as cloned (published clips, December 2026); scenery.TreePicker chooses the meshes and sizes against it."""
import math

CLONE_NEAR_M = 15.0     # m: about the next tree or two of a street row, seen in the same view
CLONE_SCALE = 0.05      # sizes this alike (share) are not told apart
CLONE_YAW_DEG = 15.0    # nor turns this alike


def clone_share(trees):
    """The share (0 to 1) of trees [(x, y, mesh, scale, yaw), ...] with a clone: another tree within CLONE_NEAR_M with
    the same mesh, a scale within CLONE_SCALE and a yaw within CLONE_YAW_DEG."""
    cells = {}
    for i, t in enumerate(trees):
        cells.setdefault((int(t[0] // CLONE_NEAR_M), int(t[1] // CLONE_NEAR_M)), []).append(i)

    def cloned(i):
        x, y, mesh, scale, yaw = trees[i]
        cx, cy = int(x // CLONE_NEAR_M), int(y // CLONE_NEAR_M)
        for a in (-1, 0, 1):
            for b in (-1, 0, 1):
                for j in cells.get((cx + a, cy + b), ()):
                    u, v, other, s, turn = trees[j]
                    if (j != i and other == mesh and math.hypot(u - x, v - y) <= CLONE_NEAR_M
                            and max(s, scale) <= min(s, scale) * (1 + CLONE_SCALE) + 1e-9
                            and abs((turn - yaw + 180.0) % 360.0 - 180.0) <= CLONE_YAW_DEG):
                        return True
        return False
    return sum(cloned(i) for i in range(len(trees))) / len(trees) if trees else 0.0


def trees_of(data, mdir=None):
    """[(x, y, mesh, scale, yaw), ...] of a scenery.json dict's trees as a trial shows them (scenery.trial_trees on
    CARLA 1.0: the full-crowned stand-ins, and with the map's folder the crowns that clear its roads)."""
    meshes, items = data["meshes"], data["items"]
    if not str(data.get("catalog", "")).startswith("0."):
        from .scenery import trial_trees
        meshes, items = trial_trees(meshes, items, mdir=mdir)
    return [(it[1], it[2], meshes[it[0]], it[5], it[4]) for it in items
            if it is not None and len(it) > 6 and it[6] == "tree"]
