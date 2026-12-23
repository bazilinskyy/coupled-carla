"""realworld.overture_release: the pinned Overture release, else the newest one still on S3."""
from coupledcarla import realworld


class _Con:
    def __init__(self, releases, fail=False):
        self.releases, self.fail = releases, fail

    def execute(self, q):
        if self.fail:
            raise OSError("offline")
        self.rows = [(f"s3://overturemaps-us-west-2/release/{r}/theme=buildings/type=building/part-00000-x.parquet",)
                     for r in self.releases]
        return self

    def fetchall(self):
        return self.rows


def test_the_pinned_release_while_s3_has_it(monkeypatch):
    monkeypatch.setattr(realworld, "_RELEASE", {})
    assert realworld.overture_release(_Con(["2026-11-18.0", "2026-12-16.0"]), "2026-11-18.0") == "2026-11-18.0"


def test_the_newest_release_when_the_pinned_one_is_gone(monkeypatch):
    monkeypatch.setattr(realworld, "_RELEASE", {})
    said = []
    got = realworld.overture_release(_Con(["2026-12-16.0", "2026-11-18.0"]), "2026-10-21.0", said.append)
    assert got == "2026-12-16.0" and "no longer on S3" in said[0]
    assert realworld.overture_release(_Con([], fail=True), "2026-10-21.0") == "2026-12-16.0"     # asked once


def test_the_pinned_release_when_s3_cannot_be_listed(monkeypatch):
    monkeypatch.setattr(realworld, "_RELEASE", {})
    assert realworld.overture_release(_Con([], fail=True), "2026-12-16.0") == "2026-12-16.0"
