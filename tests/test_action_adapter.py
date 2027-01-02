"""Policy conversion contracts before timing and motion guards."""
import math

import pytest

from so101_arm_bridge.action_adapter import ACTION_DIMS, ActionAdapter


ANCHOR = (.36, -.31, .54, -.41, .46, .39, .033,
          -.33, .29, -.49, .18, -.36, .27, .031,
          .12, -.07, .19, .21)


def convert(kind, rows, *, dt_ms=20, ik=None, anchor=ANCHOR):
    return ActionAdapter(ik).convert(kind, rows, anchor=anchor, dt_ms=dt_ms)


@pytest.mark.parametrize("kind,size", [
    ("whole_body",18), ("velocity",18), ("joint_delta",18),
    ("joint_position",14), ("aloha",14), ("base_velocity",3), ("gripper",2),
    ("tcp_pose",18), ("tcp_delta",18),
])
def test_shapes_and_atomic_nonfinite_rejection(kind,size):
    assert ACTION_DIMS[kind] == size
    row = [0.]*size
    for rows in ([], row, [row[:-1]], [row, row+[0]], [row, row[:-1]+[math.nan]],
                 [row, row[:-1]+[True]]):
        with pytest.raises(ValueError):
            convert(kind, rows, ik=lambda *_a, **_kw: pytest.fail("used a malformed chunk"))


@pytest.mark.parametrize("period", [True, 0., 20., 0, -1, 10**400])
def test_period_must_be_positive_finite_integer_ms(period):
    with pytest.raises(ValueError):
        convert("whole_body", [ANCHOR], dt_ms=period)


def test_unknown_bad_anchor_and_overflow_are_rejected():
    with pytest.raises(ValueError):
        convert("mystery", [ANCHOR])
    with pytest.raises(ValueError):
        convert("whole_body", [ANCHOR], anchor=ANCHOR[:-1]+(math.inf,))
    with pytest.raises(ValueError):
        convert("velocity", [[1.e308]*18],dt_ms=2500)
    with pytest.raises(ValueError):
        convert("joint_delta", [[1.e308]*18]*2)


def test_immutable_whole_body_preserves_every_raw_si_request_for_supervisor():
    rows = [list(ANCHOR),list(ANCHOR)]
    rows[1][0],rows[1][13] = 1.51,.050001
    result = convert("whole_body",rows)
    rows[1][0] = 0.
    assert result[0] == ANCHOR
    assert isinstance(result,tuple) and isinstance(result[1],tuple)
    assert (result[1][0],result[1][13]) == (1.51,.050001)


def test_dense_numpy_array_inputs_are_copied_and_nonnumeric_arrays_fail():
    np = pytest.importorskip("numpy")
    row = np.array([ANCHOR],dtype=np.float32)
    expected = tuple(row[0].tolist())
    output = convert("whole_body",row,anchor=np.asarray(ANCHOR))
    row[0,0] = 1
    assert output == (expected,)
    for values in (row.astype(str), row.astype(bool), row.astype(complex),
                   np.ma.array(row,mask=True), row[0], row[None,:,:]):
        with pytest.raises(ValueError):
            convert("whole_body",values)


@pytest.mark.parametrize("kind,scale", [("velocity",.025),("joint_delta",1.)])
def test_only_nonbase_axes_accumulate(kind,scale):
    row = (0.01,-.01,.02,.04,.02,.01,-.002)*2 + (-.08,.05,-.04,.003)
    result = convert(kind, [row,row], dt_ms=25)
    for n,target in enumerate(result,1):
        for i in range(18):
            expected = row[i] if 14<=i<17 else ANCHOR[i]+n*scale*row[i]
            assert target[i] == pytest.approx(expected)


def test_partial_commands_do_not_leak_base_motion():
    body = convert("base_velocity", [[.2,-.1,.14]])[0]
    assert body == (*ANCHOR[:14],.2,-.1,.14, ANCHOR[17])
    fingers = convert("gripper", [[.05,0]])[0]
    assert fingers == (*ANCHOR[:6],.05,*ANCHOR[7:13],0.,0.,0.,0.,ANCHOR[17])
    assert convert("joint_position", [ANCHOR[:14]])[0] == (*ANCHOR[:14],0.,0.,0.,ANCHOR[17])


def test_aloha_is_fractional_and_preserves_tiny_overshoots_for_supervision():
    row = [0.]*6+[.25]+[.1]*6+[1.]
    target = convert("aloha",[row])[0]
    assert target == pytest.approx((*row[:6], .0125,*row[7:13],.05,0.,0.,0.,.21))
    row[6], row[13] = -1.e-6,1.+1.e-6
    target = convert("aloha",[row])[0]
    assert target[6]<0 and target[13]>.05
    for width in (-.00001,1.00001):
        with pytest.raises(ValueError):
            convert("aloha",[row,row[:13]+[width]])


def test_ik_required_and_both_arms_must_succeed():
    with pytest.raises(ValueError,match="IK"):
        convert("tcp_pose", [ANCHOR])
    def fail_right(side, pose, **kw):
        return [0.]*6 if side=="left" else [math.nan]*6
    with pytest.raises(ValueError):
        convert("tcp_delta", [ANCHOR],ik=fail_right)


@pytest.mark.parametrize("kind",["tcp_pose","tcp_delta"])
def test_noncommuting_tcp_chunks_reach_both_endpoints_at_new_lifts(kind):
    np = pytest.importorskip("numpy")
    Rotation = pytest.importorskip("scipy.spatial.transform").Rotation
    from tools.lib.action_ik import OfflineIK
    from tools.lib.upgrade_calibration import load_calibration, tcp_pose

    model = load_calibration()
    ik = OfflineIK(model)
    rows = []
    expected = []
    previous = ANCHOR
    for n in (1,2):
        lift = ANCHOR[17]+.002*n
        goal = list(ANCHOR)
        goal[17] = lift
        row, transforms = [], []
        for offset,side in ((0,"left"), (7,"right")):
            goal[offset] += .012*n
            goal[offset+4] -= .019*n
            goal[offset+5] += .018*n
            target = tcp_pose(model,side,goal[offset:offset+6],lift)
            transforms.append(target)
            position,rotation = target[:3,3],target[:3,:3]
            if kind=="tcp_delta":
                before = tcp_pose(model,side,previous[offset:offset+6],previous[17])
                position = position-before[:3,3]
                rotation = rotation @ before[:3,:3].T
            row.extend([*position,*Rotation.from_matrix(rotation).as_rotvec(),.02+.001*offset])
        row.extend([.03,-.01,.09,lift])
        rows.append(row)
        expected.append(transforms)
        previous = goal

    for q,pair,row in zip(convert(kind,rows,ik=ik),expected,rows,strict=True):
        assert q[14:]==tuple(row[14:]) and (q[6],q[13])==(row[6],row[13])
        for offset,side,target in ((0,"left",pair[0]),(7,"right",pair[1])):
            got = tcp_pose(model,side,q[offset:offset+6],q[17])
            assert np.linalg.norm(got[:3,3]-target[:3,3]) < .0001
            assert Rotation.from_matrix(got[:3,:3].T @ target[:3,:3]).magnitude() < .001

    invalid = list(rows[1])
    invalid[7] = 8.
    with pytest.raises(ValueError,match="bounded TCP solution"):
        convert(kind,[rows[0],invalid],ik=ik)
