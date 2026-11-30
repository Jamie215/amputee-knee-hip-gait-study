import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
SETUPS = ROOT / "configs" / "setups"


@pytest.fixture(scope="session")
def setups_dir():
    return SETUPS


@pytest.fixture(scope="session")
def knee_setup():
    from gaitimu.model import load_setup
    return load_setup(SETUPS / "two_node_knee.yaml")


@pytest.fixture(scope="session")
def hip_knee_setup():
    from gaitimu.model import load_setup
    return load_setup(SETUPS / "hip_knee_one_leg.yaml")


@pytest.fixture(scope="session")
def hip_knee_sim(hip_knee_setup):
    """3-node chain (pelvis, thigh, shank), random mountings, 100 Hz."""
    from gaitimu.sources.simulator import Protocol, SimConfig, simulate
    return simulate(hip_knee_setup, Protocol(walk_s=40), SimConfig(fs=100, seed=2))


@pytest.fixture(scope="session")
def knee_sim(knee_setup):
    """Existing hardware: 2 nodes at 50 Hz."""
    from gaitimu.sources.simulator import Protocol, SimConfig, simulate
    return simulate(knee_setup, Protocol(walk_s=30), SimConfig(fs=50, seed=4))
