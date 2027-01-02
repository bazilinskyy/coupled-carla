"""The world's vehicle actors without going through every actor each time.

world.get_actors() builds a client object for every actor of the world. A map's scenery is actors too (47,000 meshes
within 400 m at Port Said), so `world.get_actors().filter("vehicle.*")` on every step of the crowd took 38 % of the
loop of a trial there, to find a few dozen cars (py-spy, win5090, 2026-12-30). Finder reads the ids in the world's
snapshot, which the client already has, and asks for an actor only the first time its id is seen. Where the server
leaves the static scenery out of the snapshot (staticactors.py) hardly any ids remain.
"""


class Finder:
    """finder() -> the vehicle actors now in the world, in the snapshot's order, as
    world.get_actors().filter("vehicle.*") gives them."""

    def __init__(self, world):
        self.world = world
        self._known = set()         # ids already looked up
        self._vehicles = {}         # id -> actor, the vehicles among them

    def __call__(self):
        ids = [a.id for a in self.world.get_snapshot()]
        new = [i for i in ids if i not in self._known]
        if new:
            for a in self.world.get_actors(new):        # an id it does not answer for is asked again next time
                self._known.add(a.id)
                if a.type_id.startswith("vehicle."):
                    self._vehicles[a.id] = a
        if len(self._known) > len(ids):                 # actors that are gone
            now = set(ids)
            self._known &= now
            self._vehicles = {i: a for i, a in self._vehicles.items() if i in now}
        return [self._vehicles[i] for i in ids if i in self._vehicles]
