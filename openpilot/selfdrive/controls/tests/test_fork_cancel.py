from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib.desire_lib.fork_cancel import ForkCancel


@pytest.mark.parametrize('side,turn,opposite', [(1, 3, -400), (2, 4, 400)])
def test_same_fork_rejects_own_lamp_and_accepts_new_stalk(side, turn, opposite):
  guard = ForkCancel()
  nav = SimpleNamespace(xTurnInfo=turn, xDistToTurn=450, atcType='fork left prepare' if side == 1 else 'fork right prepare')
  cs = SimpleNamespace(steeringPressed=True, steeringTorque=opposite)
  guard.update(nav, cs, True, True, True, 0, side, 0, 0.)
  guard.cancel(side, side)
  cs.steeringPressed = False
  for t in (1., 2.):
    guard.update(nav, cs, True, True, True, 0, 0, 0, t)
  guard.update(nav, cs, True, True, True, 0, side, side, 2.1)
  assert guard.side == guard.tail == side
  guard.update(nav, cs, True, True, True, 0, side, 0, 2.2)
  assert guard.side == guard.tail == side
  guard.update(nav, cs, True, True, True, side, side, 0, 2.3)
  assert guard.side == guard.tail == 0


def test_cancel_while_idle_masks_lamp_through_instruction_change():
  guard = ForkCancel()
  nav = SimpleNamespace(xTurnInfo=3, xDistToTurn=127, atcType='fork left canceled')
  cs = SimpleNamespace(steeringPressed=True, steeringTorque=-480)
  guard.update(nav, cs, True, True, True, 0, 0, 0, 1.)
  assert guard.side == 1
  cs.steeringPressed = False
  for t in (2., 3.):
    guard.update(nav, cs, True, True, True, 0, 0, 0, t)
  cs.steeringPressed, cs.steeringTorque = True, 530
  guard.update(nav, cs, True, True, True, 0, 1, 0, 4.)
  assert guard.tail == 1
  nav.xTurnInfo, nav.atcType = 2, 'turn right prepare'
  guard.update(nav, cs, True, True, True, 0, 1, 0, 5.)
  assert guard.side == 0 and guard.tail == 1
  guard.update(nav, cs, True, True, True, 0, 0, 0, 6.)
  assert guard.tail == 0


@pytest.mark.parametrize('new_request', ['lamp', 'same_side_next_exit', 'disengage'])
def test_independent_request_after_cancel(new_request):
  guard = ForkCancel()
  nav = SimpleNamespace(xTurnInfo=4, xDistToTurn=220, atcType='fork right')
  cs = SimpleNamespace(steeringPressed=False, steeringTorque=0)
  guard.update(nav, cs, True, True, True, 0, 0, 0, 0.)
  guard.cancel(2, 0)
  guard.update(nav, cs, True, True, True, 0, 0, 0, 1.)
  guard.update(nav, cs, True, True, True, 0, 0, 0, 2.)
  if new_request == 'same_side_next_exit':
    nav.xDistToTurn = 680
  guard.update(nav, cs, new_request != 'disengage', True, True, 0, 2 if new_request == 'lamp' else 0, 0, 3.)
  assert guard.side == guard.tail == 0
