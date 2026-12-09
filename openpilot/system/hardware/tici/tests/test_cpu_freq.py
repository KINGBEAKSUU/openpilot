from unittest.mock import patch

from openpilot.cereal import log
from openpilot.system.hardware.base import next_cpu_thermal_cap
from openpilot.system.hardware.tici import hardware as tici_hw
from openpilot.system.hardware.tici.hardware import (
  CPU_BIG_MID_MAX_KHZ,
  CPU_CLOCK_MODE_2_2GHZ,
  CPU_CLOCK_MODE_STOCK,
  CPU_CLOCK_MODE_UNLOCK,
  CPU_THERMAL_CAP_KHZ,
  GPU_CLOCK_MODE_AUTO,
  GPU_CLOCK_MODE_STOCK,
  GPU_CLOCK_MODE_UNLOCK,
  GPU_GOVERNOR_AUTO,
  GPU_GOVERNOR_FIXED,
  GPU_THERMAL_CAP_PWRLEVEL,
  GPU_UNLOCK_PWRLEVEL,
  Tici,
)

FAKE_SYSFS = {
  "/sys/devices/system/cpu/cpufreq/policy0/cpuinfo_max_freq": "1766400\n",
  "/sys/devices/system/cpu/cpufreq/policy4/cpuinfo_max_freq": "2803200\n",
  "/sys/devices/system/cpu/cpufreq/policy4/scaling_available_frequencies":
    "825600 1689600 1996800 2150400 2227200 2323200 2400000 2649600 2803200\n",
}


def test_default_mode_0_matches_stock_openpilot_clock_caps():
  writes = []
  tici = Tici.__new__(Tici)
  tici.amplifier = None

  with patch.object(tici, "_read_clock_modes", return_value=(CPU_CLOCK_MODE_STOCK, GPU_CLOCK_MODE_STOCK)), \
       patch.object(tici_hw, "sudo_read", side_effect=lambda p: FAKE_SYSFS[p]), \
       patch.object(tici_hw, "sudo_write", side_effect=lambda v, p: writes.append((p, v))), \
       patch.object(tici_hw, "affine_irq"):
    tici.set_power_save(False)

  written = dict(writes)
  assert written["/sys/devices/system/cpu/cpufreq/policy0/scaling_governor"] == "performance"
  assert written["/sys/devices/system/cpu/cpufreq/policy4/scaling_governor"] == "performance"
  assert written["/sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq"] == CPU_THERMAL_CAP_KHZ
  assert written["/sys/devices/system/cpu/cpufreq/policy4/scaling_max_freq"] == CPU_THERMAL_CAP_KHZ
  assert [(p, v) for p, v in writes if "kgsl-3d0" in p] == [
    ("/sys/class/kgsl/kgsl-3d0/max_pwrlevel", GPU_THERMAL_CAP_PWRLEVEL),
    ("/sys/class/kgsl/kgsl-3d0/min_pwrlevel", GPU_THERMAL_CAP_PWRLEVEL),
    ("/sys/class/kgsl/kgsl-3d0/devfreq/governor", GPU_GOVERNOR_FIXED),
  ]


def test_cpu_and_gpu_modes_are_independent_across_all_three_levels():
  tici = Tici.__new__(Tici)

  # CPU=1 (2.2GHz) + GPU=1 (Auto 596-710MHz)
  writes = []
  with patch.object(tici_hw, "sudo_read", side_effect=lambda p: FAKE_SYSFS[p]), \
       patch.object(tici_hw, "sudo_write", side_effect=lambda v, p: writes.append((p, v))):
    tici.apply_clock_modes(CPU_CLOCK_MODE_2_2GHZ, GPU_CLOCK_MODE_AUTO, thermal_capped=False)
  assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq"] == "1766400"
  assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy4/scaling_max_freq"] == str(CPU_BIG_MID_MAX_KHZ)
  assert [(p, v) for p, v in writes if "kgsl-3d0" in p] == [
    ("/sys/class/kgsl/kgsl-3d0/min_pwrlevel", GPU_UNLOCK_PWRLEVEL),
    ("/sys/class/kgsl/kgsl-3d0/max_pwrlevel", GPU_THERMAL_CAP_PWRLEVEL),
    ("/sys/class/kgsl/kgsl-3d0/devfreq/governor", GPU_GOVERNOR_AUTO),
  ]

  # CPU=2 (Unlocked max) + GPU=0 (Stock 596MHz)
  writes.clear()
  with patch.object(tici_hw, "sudo_read", side_effect=lambda p: FAKE_SYSFS[p]), \
       patch.object(tici_hw, "sudo_write", side_effect=lambda v, p: writes.append((p, v))):
    tici.apply_clock_modes(CPU_CLOCK_MODE_UNLOCK, GPU_CLOCK_MODE_STOCK, thermal_capped=False)
  assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq"] == "1766400"
  assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy4/scaling_max_freq"] == "2803200"
  assert [(p, v) for p, v in writes if "kgsl-3d0" in p] == [
    ("/sys/class/kgsl/kgsl-3d0/max_pwrlevel", GPU_THERMAL_CAP_PWRLEVEL),
    ("/sys/class/kgsl/kgsl-3d0/min_pwrlevel", GPU_THERMAL_CAP_PWRLEVEL),
    ("/sys/class/kgsl/kgsl-3d0/devfreq/governor", GPU_GOVERNOR_FIXED),
  ]

  # CPU=0 (Stock 1.69GHz) + GPU=2 (Unlocked 710MHz fixed)
  writes.clear()
  with patch.object(tici_hw, "sudo_read", side_effect=lambda p: FAKE_SYSFS[p]), \
       patch.object(tici_hw, "sudo_write", side_effect=lambda v, p: writes.append((p, v))):
    tici.apply_clock_modes(CPU_CLOCK_MODE_STOCK, GPU_CLOCK_MODE_UNLOCK, thermal_capped=False)
  assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq"] == CPU_THERMAL_CAP_KHZ
  assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy4/scaling_max_freq"] == CPU_THERMAL_CAP_KHZ
  assert [(p, v) for p, v in writes if "kgsl-3d0" in p] == [
    ("/sys/class/kgsl/kgsl-3d0/min_pwrlevel", GPU_UNLOCK_PWRLEVEL),
    ("/sys/class/kgsl/kgsl-3d0/max_pwrlevel", GPU_UNLOCK_PWRLEVEL),
    ("/sys/class/kgsl/kgsl-3d0/devfreq/governor", GPU_GOVERNOR_FIXED),
  ]


def test_big_cpu_2_2ghz_falls_back_when_exact_step_absent():
  writes = []
  fake_sysfs = {
    "/sys/devices/system/cpu/cpufreq/policy4/cpuinfo_max_freq": "2649600\n",
    "/sys/devices/system/cpu/cpufreq/policy4/scaling_available_frequencies":
      "825600 1689600 2150400 2246400 2476800 2649600\n",
  }
  tici = Tici.__new__(Tici)
  with patch.object(tici_hw, "sudo_read", side_effect=lambda p: fake_sysfs[p]), \
       patch.object(tici_hw, "sudo_write", side_effect=lambda v, p: writes.append((p, v))):
    tici._apply_cpu_max_freq("4", capped=False, cpu_mode=CPU_CLOCK_MODE_2_2GHZ)
  assert writes == [("/sys/devices/system/cpu/cpufreq/policy4/scaling_max_freq", "2150400")]


def test_thermal_cap_overrides_unlocked_modes_and_restores_in_safe_order():
  writes = []
  tici = Tici.__new__(Tici)
  with patch.object(tici, "_read_clock_modes", return_value=(CPU_CLOCK_MODE_UNLOCK, GPU_CLOCK_MODE_UNLOCK)), \
       patch.object(tici_hw, "sudo_read", side_effect=lambda p: FAKE_SYSFS[p]), \
       patch.object(tici_hw, "sudo_write", side_effect=lambda v, p: writes.append((p, v))):
    tici.set_cpu_thermal_cap(True)
    assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq"] == CPU_THERMAL_CAP_KHZ
    assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy4/scaling_max_freq"] == CPU_THERMAL_CAP_KHZ
    assert [(p, v) for p, v in writes if "kgsl-3d0" in p] == [
      ("/sys/class/kgsl/kgsl-3d0/max_pwrlevel", GPU_THERMAL_CAP_PWRLEVEL),
      ("/sys/class/kgsl/kgsl-3d0/min_pwrlevel", GPU_THERMAL_CAP_PWRLEVEL),
      ("/sys/class/kgsl/kgsl-3d0/devfreq/governor", GPU_GOVERNOR_FIXED),
    ]

    writes.clear()
    tici.set_cpu_thermal_cap(False)
    assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq"] == "1766400"
    assert dict(writes)["/sys/devices/system/cpu/cpufreq/policy4/scaling_max_freq"] == "2803200"
    assert [(p, v) for p, v in writes if "kgsl-3d0" in p] == [
      ("/sys/class/kgsl/kgsl-3d0/min_pwrlevel", GPU_UNLOCK_PWRLEVEL),
      ("/sys/class/kgsl/kgsl-3d0/max_pwrlevel", GPU_UNLOCK_PWRLEVEL),
      ("/sys/class/kgsl/kgsl-3d0/devfreq/governor", GPU_GOVERNOR_FIXED),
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
