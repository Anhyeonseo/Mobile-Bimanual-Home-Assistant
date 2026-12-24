"""Independent scoring of the fixed Step 3 comparison."""
import pytest
pytest.importorskip("mujoco")

from collections import Counter

from tools.lib.recovery_bench import conditions, summary


def test_disjoint_additional_combinations_and_comparison_sizes():
    plan = list(conditions())
    assert Counter(g for g,*_ in plan)==dict(previous=9,normal=1,hf_pilot=4,stress=5,
                                             expanded=72,additional=12)
    assert len(set(j[1] for j in plan))==103
    prior = {c.grams for group,_,c,_,_ in plan if group!="additional"}
    extra = [c for group,_,c,_,_ in plan if group=="additional"]
    assert not prior.intersection(c.grams for c in extra)
    assert Counter(c.case for c in extra)=={"dry":4,"sudden":4,"gradual":4}


def test_score_does_not_infer_contact_from_low_current_or_stop_state():
    r = dict(alert_ms=0,carry="lost",stop_1000ms="STOPPED",opening_ms=None,
             table_at_opening=None,airborne_without_finger_contact_after_carry_ms=None,
             contact_windows_after_carry=5,recontact_ms=None,fault="OK",off_bench=False,
             final_clear=False,final_stopped=True,final_supported=True,supported_clear_stopped=False)
    score = summary([r,dict(r,table_at_opening=False,opening_ms=100,off_bench=True,
                            final_supported=False,final_clear=True)])
    assert score["stopped_1000ms"]==score["alerts"]==score["lost_during_carry"]==2
    assert score["supported_clear_stopped"]==0
    assert score["off_bench"]==score["opened"]==score["opening_without_table"]==1
