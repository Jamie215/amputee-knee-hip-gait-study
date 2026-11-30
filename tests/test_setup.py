import pytest

from gaitimu.model.setup import Joint, Segment, Setup, load_setup


def test_all_shipped_setups_load(setups_dir):
    files = sorted(setups_dir.glob("*.yaml"))
    assert len(files) >= 4
    for f in files:
        s = load_setup(f)
        assert len(s.segments) >= 2 and s.joints


def test_roundtrip_dict(knee_setup):
    assert Setup.from_dict(knee_setup.to_dict()).to_dict() == knee_setup.to_dict()


def test_legacy_node_mapping(knee_setup):
    assert knee_setup.segment_for_node("thigh").name == "thigh"
    assert knee_setup.segment_for_node("shank").name == "shank"


@pytest.mark.parametrize("bad", [
    dict(segments=[Segment("a", 0)], joints=[Joint("j", "a", "a")]),
    dict(segments=[Segment("a", 0), Segment("b", 0)], joints=[Joint("j", "a", "b")]),
    dict(segments=[Segment("a", 0), Segment("b", 1)], joints=[Joint("j", "a", "c")]),
    dict(segments=[Segment("a", 0), Segment("b", 1)], joints=[Joint("j", "a", "b", "slider")]),
    dict(segments=[Segment("a", 0), Segment("b", 1)], joints=[]),
])
def test_validation_rejects_bad_setups(bad):
    with pytest.raises(ValueError):
        Setup(name="x", **bad)
