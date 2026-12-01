from unittest.mock import patch

from openpilot.cereal import log
from openpilot.system.hardware.base import next_cpu_thermal_cap
from openpilot.system.hardware.tici import hardware as tici_hw
from openpilot.system.hardware.tici.hardware import CPU_THERMAL_CAP_KHZ, Tici


def test_set_power_save_false_unlocks_little_and_big_cpu_to_cpuinfo_max():
  writes = []
  fake_max = {
    "/sys/devices/system/cpu/cpufreq/policy0/cpuinfo_max_freq": "1766400\n",
    "/sys/devices/system/cpu/cpufreq/policy4/cpuinfo_max_freq": "2803200\n",
  }

  tici = Tici.__new__(Tici)
  tici.amplifier = None

  with patch.object(tici_hw, "sudo_read", side_effect=lambda p: fake_max[p]), \
       patch.object(tici_hw, "sudo_write", side_effect=lambda v, p: writes.append((p, v))), \
       patch.object(tici_hw, "affine_irq"):
    tici.set_power_save(False)

  written = dict(writes)
  assert written["/sys/devices/system/cpu/cpufreq/policy0/scaling_governor"] == "performance"
  assert written["/sys/devices/system/cpu/cpufreq/policy4/scaling_governor"] == "performance"
  assert written["/sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq"] == "1766400"
  assert written["/sys/devices/system/cpu/cpufreq/policy4/scaling_max_freq"] == "2803200"


def test_set_cpu_thermal_cap_switches_between_cap_and_max_freq():
  writes = []
  fake_max = {
    "/sys/devices/system/cpu/cpufreq/policy0/cpuinfo_max_freq": "1766400\n",
    "/sys/devices/system/cpu/cpufreq/policy4/cpuinfo_max_freq": "2649600\n",
  }

  tici = Tici.__new__(Tici)
  with patch.object(tici_hw, "sudo_read", side_effect=lambda p: fake_max[p]), \
       patch.object(tici_hw, "sudo_write", side_effect=lambda v, p: writes.append((p, v))):
    tici.set_cpu_thermal_cap(True)
    assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq"] == CPU_THERMAL_CAP_KHZ
    assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy4/scaling_max_freq"] == CPU_THERMAL_CAP_KHZ

    writes.clear()
    tici.set_cpu_thermal_cap(False)
    assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq"] == "1766400"
    assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy4/scaling_max_freq"] == "2649600"


def test_next_cpu_thermal_cap_hysteresis():
  green = log.DeviceState.ThermalStatus.green
  yellow = log.DeviceState.ThermalStatus.yellow

  # Cool & green -> unlocked
  assert not next_cpu_thermal_cap(False, 56.0, green)
  # Between off/on thresholds -> keep current state
  assert not next_cpu_thermal_cap(False, 75.0, green)
  # Hot or yellow -> cap to 1.69 GHz
  assert next_cpu_thermal_cap(False, 80.0, green)
  assert next_cpu_thermal_cap(False, 72.0, yellow)
  # Cooling down -> stay capped until <= 70C and green
  assert next_cpu_thermal_cap(True, 74.0, green)
  assert not next_cpu_thermal_cap(True, 70.0, green)
