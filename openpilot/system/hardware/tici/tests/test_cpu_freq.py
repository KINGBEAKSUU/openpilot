from unittest.mock import patch

from openpilot.cereal import log
from openpilot.system.hardware.base import next_cpu_thermal_cap
from openpilot.system.hardware.tici import hardware as tici_hw
from openpilot.system.hardware.tici.hardware import (
  CPU_BIG_MAX_KHZ,
  CPU_THERMAL_CAP_KHZ,
  GPU_THERMAL_CAP_PWRLEVEL,
  GPU_UNLOCK_PWRLEVEL,
  Tici,
)


def test_set_power_save_false_caps_big_cpu_to_2_3ghz_and_unlocks_gpu():
  writes = []
  fake_sysfs = {
    "/sys/devices/system/cpu/cpufreq/policy0/cpuinfo_max_freq": "1766400\n",
    "/sys/devices/system/cpu/cpufreq/policy4/cpuinfo_max_freq": "2803200\n",
    "/sys/devices/system/cpu/cpufreq/policy4/scaling_available_frequencies":
      "825600 1689600 1996800 2150400 2227200 2323200 2400000 2649600 2803200\n",
  }

  tici = Tici.__new__(Tici)
  tici.amplifier = None

  with patch.object(tici_hw, "sudo_read", side_effect=lambda p: fake_sysfs[p]), \
       patch.object(tici_hw, "sudo_write", side_effect=lambda v, p: writes.append((p, v))), \
       patch.object(tici_hw, "affine_irq"):
    tici.set_power_save(False)

  written = dict(writes)
  assert written["/sys/devices/system/cpu/cpufreq/policy0/scaling_governor"] == "performance"
  assert written["/sys/devices/system/cpu/cpufreq/policy4/scaling_governor"] == "performance"
  assert written["/sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq"] == "1766400"
  assert written["/sys/devices/system/cpu/cpufreq/policy4/scaling_max_freq"] == str(CPU_BIG_MAX_KHZ)

  gpu_writes = [(p, v) for p, v in writes if "kgsl-3d0" in p]
  assert gpu_writes == [
    ("/sys/class/kgsl/kgsl-3d0/min_pwrlevel", GPU_UNLOCK_PWRLEVEL),
    ("/sys/class/kgsl/kgsl-3d0/max_pwrlevel", GPU_UNLOCK_PWRLEVEL),
  ]


def test_big_cpu_falls_back_when_exact_2323200_step_absent():
  writes = []
  fake_sysfs = {
    "/sys/devices/system/cpu/cpufreq/policy4/cpuinfo_max_freq": "2649600\n",
    "/sys/devices/system/cpu/cpufreq/policy4/scaling_available_frequencies":
      "825600 1689600 2150400 2246400 2476800 2649600\n",
  }
  tici = Tici.__new__(Tici)
  with patch.object(tici_hw, "sudo_read", side_effect=lambda p: fake_sysfs[p]), \
       patch.object(tici_hw, "sudo_write", side_effect=lambda v, p: writes.append((p, v))):
    tici._apply_cpu_max_freq("4", capped=False)
  assert writes == [("/sys/devices/system/cpu/cpufreq/policy4/scaling_max_freq", "2246400")]


def test_set_cpu_thermal_cap_switches_cpu_and_gpu_in_safe_order():
  writes = []
  fake_sysfs = {
    "/sys/devices/system/cpu/cpufreq/policy0/cpuinfo_max_freq": "1766400\n",
    "/sys/devices/system/cpu/cpufreq/policy4/cpuinfo_max_freq": "2649600\n",
    "/sys/devices/system/cpu/cpufreq/policy4/scaling_available_frequencies":
      "1689600 2323200 2649600\n",
  }

  tici = Tici.__new__(Tici)
  with patch.object(tici_hw, "sudo_read", side_effect=lambda p: fake_sysfs[p]), \
       patch.object(tici_hw, "sudo_write", side_effect=lambda v, p: writes.append((p, v))):
    tici.set_cpu_thermal_cap(True)
    assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq"] == CPU_THERMAL_CAP_KHZ
    assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy4/scaling_max_freq"] == CPU_THERMAL_CAP_KHZ
    # Raising pwrlevel (0 -> 1): max_pwrlevel must be written before min_pwrlevel
    assert [(p, v) for p, v in writes if "kgsl-3d0" in p] == [
      ("/sys/class/kgsl/kgsl-3d0/max_pwrlevel", GPU_THERMAL_CAP_PWRLEVEL),
      ("/sys/class/kgsl/kgsl-3d0/min_pwrlevel", GPU_THERMAL_CAP_PWRLEVEL),
    ]

    writes.clear()
    tici.set_cpu_thermal_cap(False)
    assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq"] == "1766400"
    assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy4/scaling_max_freq"] == "2323200"
    # Lowering pwrlevel (1 -> 0): min_pwrlevel must be written before max_pwrlevel
    assert [(p, v) for p, v in writes if "kgsl-3d0" in p] == [
      ("/sys/class/kgsl/kgsl-3d0/min_pwrlevel", GPU_UNLOCK_PWRLEVEL),
      ("/sys/class/kgsl/kgsl-3d0/max_pwrlevel", GPU_UNLOCK_PWRLEVEL),
    ]


def test_next_cpu_thermal_cap_hysteresis():
  green = log.DeviceState.ThermalStatus.green
  yellow = log.DeviceState.ThermalStatus.yellow

  assert not next_cpu_thermal_cap(False, 56.0, green)
  assert not next_cpu_thermal_cap(False, 75.0, green)
  assert next_cpu_thermal_cap(False, 80.0, green)
  assert next_cpu_thermal_cap(False, 72.0, yellow)
  assert next_cpu_thermal_cap(True, 74.0, green)
  assert not next_cpu_thermal_cap(True, 70.0, green)
