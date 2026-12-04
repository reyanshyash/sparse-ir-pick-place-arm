"""Error terms must preserve cancellation and changes of gripper orientation."""
from pathlib import Path
import sys
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from decompose_error import components


@pytest.mark.parametrize('angle', [0., np.pi/2])
def test_perception_offsets_are_carried_in_the_gripper_frame(angle):
    source = np.array([.2, .2, .225])
    estimate = source + [.003, 0, 0]
    pickup = estimate + [0, 0, .008]
    target = np.array([.35, -.28, .225])
    release_tool = target + [.002, 0, .03]
    c, s = np.cos(angle), np.sin(angle)
    rotation = np.array([[c,-s,0],[s,c,0],[0,0,1.]])
    relative = source - pickup
    release_block = release_tool + rotation @ relative
    delta = 1000 * (release_block - target)[:2] * [1,-1]
    snap = dict(tool_m=pickup.tolist(), block_m=source.tolist(), tool_rotation=np.eye(3).tolist())
    trial = dict(terminal=dict(delta_mm=delta.tolist()), diagnostic=dict(
        plan=dict(source_true_m=source.tolist(), source_estimate_m=estimate.tolist(),
                  pick_fk_m=pickup.tolist(), release_fk_m=release_tool.tolist(),
                  destination_xy_m=release_tool[:2].tolist()),
        pre_close=snap, after_close=snap,
        release=dict(tool_m=release_tool.tolist(), block_m=release_block.tolist(), tool_rotation=rotation.tolist()),
    ))
    result = components(trial,target)
    np.testing.assert_allclose(result['fine_mm']['destination_perception'], [2,0],atol=1e-10)
    np.testing.assert_allclose(result['fine_mm']['source_perception'], [-3*c,3*s],atol=1e-10)
    np.testing.assert_allclose(result['grouped_mm']['perception'],delta,atol=1e-10)
    np.testing.assert_allclose(result['fine_mm']['transport_motion'],[0,0],atol=1e-10)
    np.testing.assert_allclose(result['residual_mm'],[0,0],atol=1e-10)
