"""The retired host SPAS / parked-stalk flag (4096) must not admit anything, even with cached flags.

This fork keeps its own Panda/Kick policy for 0x7B1/0x165/0x16A/0x3C1, so instead of asserting a blanket
deny (upstream), assert that setting the retired bit never changes a TX decision.
"""
import sys
import pytest
from opendbc.car.structs import CarParams
from opendbc.car.hyundai.spas import SPAS, frame
from opendbc.safety.tests.libsafety import libsafety_py

pytestmark = pytest.mark.skipif(sys.platform != 'linux', reason='native CAN packet ABI requires Linux')


def tx_decisions(flags, bus):
  safety = libsafety_py.libsafety
  assert safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, flags) == 0
  safety.init_tests()
  for i in range(12):
    safety.set_timer(1000000+i*20000)
    for addr in SPAS:
      safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, frame(addr, i, None, bus).dat))
  for reply in ('0250030000000000', '0268030000000000'):
    safety.safety_rx_hook(libsafety_py.make_CANPacket(0x7B9, bus, bytes.fromhex(reply)))
  safety.set_timer(1230000)
  commands = [(0x7B1, bytes.fromhex(s)) for s in ('0210030000000000', '0328030100000000', '0328830100000000')]
  commands += [(a, frame(a, 12, 'left', bus).dat) for a in SPAS]
  commands += [(0x3C1, bytes(8))]
  return [bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, data))) for addr, data in commands]


@pytest.mark.parametrize('flags', [0, 16, 16|8, 4, 16|128])
@pytest.mark.parametrize('bus', [0, 1, 2])
def test_retired_flag_never_changes_tx_admission(flags, bus):
  assert tx_decisions(flags | 4096, bus) == tx_decisions(flags, bus)
