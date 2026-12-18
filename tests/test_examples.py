"""
The shipped examples are valid: every config in examples/ loads, and the
live rig matches the image it names.

The only tests that read examples/, the live setup: everything else runs on
the frozen fixtures in tests/data. A check that needs a recorded run
(gitignored, so absent from a fresh checkout) is skipped without it.
"""

from __future__ import annotations

from pathlib import Path

import pytest

from janus_motus.campaign import CampaignConfig, ClosedLoopSegment, check_records
from janus_motus.ck3m import Ck3mSpec
from janus_motus.config import ExperimentConfig
from janus_motus.profile import ProfileConfig
from janus_motus.rig import RigSpec
from janus_motus.travel import TravelConfig

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def _loader(path: Path):  # type: ignore[no-untyped-def]
    if path.name.startswith("tune_"):
        from janus_motus.tune.objective import TuneConfig

        return TuneConfig.from_json
    if path.name.startswith("nn_suite"):
        from janus_motus.nn_suite import NnSuiteConfig

        return NnSuiteConfig.from_json
    if path.name.startswith("nn_") and not path.name.startswith("nn_shadow"):
        from janus_motus.nn_run import NnRunConfig

        return NnRunConfig.from_json
    if path.name.startswith("nn_shadow"):
        from janus_motus.nn_shadow import NnShadowConfig

        return NnShadowConfig.from_json
    if path.name == "campaign.json":
        return CampaignConfig.from_json
    if path.name.startswith("profile"):
        return ProfileConfig.from_json
    if path.name.startswith("travel"):
        return TravelConfig.from_json
    return ExperimentConfig.from_json


@pytest.mark.parametrize("path", sorted(EXAMPLES.glob("*.json")), ids=lambda p: p.name)
def test_every_example_config_loads(path: Path):
    assert _loader(path)(path) is not None


def test_the_rig_matches_the_image_it_names():
    rig = RigSpec.from_toml(EXAMPLES / "rig.toml")
    assert rig.board is not None and rig.board_problems() == []


def test_the_ck3m_config_loads():
    spec = Ck3mSpec.from_toml(EXAMPLES / "ck3m.toml")
    assert spec.motors and set(spec.axis_motors.values()) <= set(spec.motors)


def test_the_campaign_builds():
    campaign = CampaignConfig.from_json(EXAMPLES / "campaign.json")
    kinds = {getattr(s, "kind", "") for s in campaign.segments}
    assert {"mimo", "noise", "moves", "sweep", "quiet", "closed_loop"} <= kinds
    assert any(isinstance(s, ClosedLoopSegment) for s in campaign.segments)
    assert [b.name for b in campaign.reference_bands] == ["ref_low", "ref_high"]
    assert campaign.ck3m is not None


def test_the_campaign_records_exist():
    campaign = CampaignConfig.from_json(EXAMPLES / "campaign.json")
    runs = [campaign.baseline, *campaign.travel_runs]
    if not all(r is not None and r.exists() for r in runs):
        pytest.skip("the campaign's recorded runs are not in this checkout")
    assert check_records(campaign) == []


def test_the_profile_reads_its_bands():
    profile = ProfileConfig.from_json(EXAMPLES / "profile.json")
    assert [b.name for b in profile.bands] == ["band_low", "band_mid", "band_high"]
    assert all(b.chirp is None for b in profile.bands)
    assert profile.ck3m is not None
