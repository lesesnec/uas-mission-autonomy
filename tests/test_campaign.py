"""Robustness: a small randomized fault-injection campaign must pass every safety property.

The full campaign (hundreds of runs) is in docs/campaign.md; this keeps a quick
version in the regular test suite so a regression is caught on every push.
"""
from autonomy.campaign import ORACLES, run_campaign, wilson_lower


def test_wilson_bound():
    assert wilson_lower(0, 0) != wilson_lower(0, 0)  # nan for no data
    assert 0.98 < wilson_lower(200, 200) < 0.99
    assert wilson_lower(50, 100) < 0.5


def test_small_campaign_all_properties_hold():
    runs, rows = run_campaign(12, first_seed=5000, workers=2)
    assert len(rows) == len(ORACLES)
    bad = [r for r in rows if r["passed"] != r["applicable"]]
    assert not bad, bad
