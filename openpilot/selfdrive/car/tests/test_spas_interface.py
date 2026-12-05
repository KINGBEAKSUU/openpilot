import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
from opendbc.car.hyundai.spas import kick_compatible, SPAS
from opendbc.car.hyundai.values import HyundaiFlags


def test_retired_host_spas_flag_is_never_assigned():
  # The host SPAS path (CanfdBlinkerControl -> CANFD_SPAS_BLINKERS) is retired: its bits stay reserved and unset.
  source = Path('opendbc_repo/opendbc/car/hyundai/interface.py')
  tree = ast.parse(source.read_text(encoding='utf-8'))
  assigns = [ast.unparse(n) for n in ast.walk(tree) if isinstance(n, (ast.Assign, ast.AugAssign))]
  assert not [a for a in assigns if 'CANFD_SPAS_BLINKERS' in a]


@pytest.mark.parametrize('kick', [False, True])
@pytest.mark.parametrize('control', [False, True])
def test_blinker_kick_switches_spas_control_off(kick, control):
  # joongyu01: CanfdBlinkerKick on -> CanfdBlinkerControl cleared at boot, so the two never pause APRK together
  source = Path('opendbc_repo/opendbc/car/hyundai/interface.py')
  tree = ast.parse(source.read_text(encoding='utf-8'))
  node = next(n for n in ast.walk(tree) if isinstance(n, ast.If) and 'CanfdBlinkerKick' in ast.unparse(n.test))
  store = {'CanfdBlinkerKick': kick, 'CanfdBlinkerControl': control}
  params = NS(get_bool=store.get, put_bool=store.__setitem__)
  exec(compile(ast.Module(body=[node], type_ignores=[]), str(source), 'exec'), {'params': params, 'docs': False})
  assert store['CanfdBlinkerControl'] == (control and not kick)


# carrot-wip 6af3073e tests that hold on this branch. Its protocol-gated Kick tests (CANFD_BLINKER_KICK) do not: this
# branch's Kick is not limited to kick_compatible and its CANFD_BLINKER_KICK is 0 (values.py).
@pytest.mark.parametrize('missing', [0x165, 0x16A, 0x3C1])
@pytest.mark.parametrize('wrong_length', [None, 8, 16, 24, 32])
def test_kick_rejects_missing_or_wrong_contract(missing, wrong_length):
  contract = {**SPAS, 0x3C1: 8}
  expected = contract[missing]
  if wrong_length is None:
    del contract[missing]
  else:
    contract[missing] = wrong_length
  assert kick_compatible({0: contract}, 0, True) == (wrong_length == expected)


@pytest.mark.parametrize('fingerprint', ['HYUNDAI_IONIQ_5_PE', 'KIA_EV4', 'OTHER_MODEL'])
@pytest.mark.parametrize('passive', [False, True])
def test_model_observers_do_not_gate_on_model_name(fingerprint, passive):
  source = Path('openpilot/selfdrive/modeld/modeld.py')
  tree = ast.parse(source.read_text(encoding='utf-8'))
  call = next(n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'DesireHelper')
  cp = NS(brand='hyundai', passive=passive, carFingerprint=fingerprint)
  expr = next(k.value for k in call.keywords if k.arg == 'boundary_indicator_supported')
  assert eval(compile(ast.Expression(expr), str(source), 'eval'), {'CP': cp}) == (not passive)


@pytest.mark.parametrize('camera', [False, True])
@pytest.mark.parametrize('length', [None, 8, 16, 32])
def test_hold_capability_follows_camera_message(camera, length):
  from opendbc.car.hyundai.values import HyundaiExtFlags
  source = Path('opendbc_repo/opendbc/car/hyundai/interface.py')
  tree = ast.parse(source.read_text(encoding='utf-8'))
  node = next(n for n in ast.walk(tree) if isinstance(n, ast.If) and 'CANFD_INDICATOR_HOLD' in ast.unparse(n) and len(n.body) == 1)
  ret = NS(flags=HyundaiFlags.CAMERA_SCC if camera else 0, extFlags=0)
  exec(compile(ast.Module(body=[node],type_ignores=[]),str(source),'exec'),
       {'ret':ret, 'fingerprint':{2:{0x1EA:length}}, 'CAN':NS(CAM=2), 'HyundaiFlags':HyundaiFlags, 'HyundaiExtFlags':HyundaiExtFlags})
  assert bool(ret.extFlags & HyundaiExtFlags.CANFD_INDICATOR_HOLD) == (camera and length == 32)


def test_retired_settings_cannot_be_selected_and_send_mode_is_an_explicit_choice():
  import json
  catalog = json.loads(Path('openpilot/selfdrive/carrot_settings.json').read_text(encoding='utf8'))
  params = {item['name']: item for item in catalog['params']}
  for name in ('CanfdBlinkerControl', 'CanfdBlinkerTest'):
    assert name not in params
    assert name not in json.dumps(catalog['menu'])
  assert params['CanfdBlinkerKick']['default'] == 0
  # This fork keeps its four Kick send modes (0 ECU reply, 1 piggyback, 2/3 direct); the default stays piggyback.
  mode = params['CanfdBlinkerKickMode']
  assert (mode['min'], mode['max'], mode['default']) == (0, 3, 1)
