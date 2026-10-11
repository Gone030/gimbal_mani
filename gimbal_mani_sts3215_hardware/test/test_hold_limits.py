import copy
import importlib.util
import math
from pathlib import Path
from unittest.mock import patch

import pytest
import yaml
from launch import LaunchContext
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('arm_real', ROOT / 'launch' / 'arm_real.launch.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def config():
    return yaml.safe_load((ROOT / 'config' / 'sts3215_arm.yaml').read_text())


def test_hold_endpoints_remain_inside_raw_command_limits():
    cfg = config()
    limits = module.hold_joint_limits(cfg)
    for i, name in enumerate(module.ARM_JOINTS):
        c = cfg['joints'][name]
        low, high, home = c['min_tick'], c['max_tick'], c['home_tick']
        if low > high:
            high += 4096
            if home < low:
                home += 4096
        for angle in (limits['hold_min_positions'][i], limits['hold_max_positions'][i]):
            raw = home + c['direction'] * (angle - c['ros_home']) * 4096 / (2 * math.pi)
            assert low <= raw <= high


def test_elbow_feedback_does_not_expand_hold_command_limit():
    cfg = config()
    upper = module.hold_joint_limits(cfg)['hold_max_positions'][2]
    raw = 2097 + (upper - cfg['joints']['Elbow']['ros_home']) * 4096 / (2 * math.pi)
    assert 2106.999 < raw < 2107
    assert round(raw) == 2107
    assert cfg['joints']['Elbow']['feedback_max_tick'] == 2112


def test_gripper_hold_preserves_wrapped_interval():
    cfg = config()
    limits = module.hold_joint_limits(cfg)
    low, high = (4080 + limits[k][5] * 4096 / (2 * math.pi)
                 for k in ('hold_min_positions', 'hold_max_positions'))
    assert round(low) == 4000
    assert round(high) % 4096 == 300


def test_override_and_invalid_calibration():
    cfg = copy.deepcopy(config())
    cfg['joints']['Elbow']['max_tick'] = 2099
    angle = module.hold_joint_limits(cfg)['hold_max_positions'][2]
    assert round(2097 + (angle - math.pi / 2) * 4096 / (2 * math.pi)) == 2099
    cfg['joints']['Elbow']['home_tick'] = 2200
    with pytest.raises(ValueError):
        module.hold_joint_limits(cfg)


def test_launch_uses_selected_calibration_file(tmp_path):
    cfg = config()
    cfg['joints']['Elbow']['max_tick'] = 2099
    path = tmp_path / 'overridden.yaml'
    path.write_text(yaml.safe_dump(cfg))
    context = LaunchContext()
    context.launch_configurations['sts3215_config'] = str(path)
    with patch.object(module, 'Node', lambda **kwargs: kwargs):
        node = module.launch_gateway(context, LaunchConfiguration('sts3215_config'))[0]
    assert node['parameters'][0]['hold_max_positions'] == module.hold_joint_limits(cfg)['hold_max_positions']
