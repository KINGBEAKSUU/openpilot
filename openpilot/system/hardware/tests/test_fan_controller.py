import pytest

from openpilot.system.hardware.fan_controller import FanController

ALL_CONTROLLERS = [FanController]

def patched_controller(mocker, controller_class, device_type="tici"):
  mocker.patch("os.system", new=mocker.Mock())
  return controller_class(2, device_type)

class TestFanController:
  def wind_up(self, controller, ignition=True):
    for _ in range(2000):
      controller.update(100, ignition)

  def wind_down(self, controller, ignition=False):
    for _ in range(1000):
      controller.update(10, ignition)

  @pytest.mark.parametrize("controller_class", ALL_CONTROLLERS)
  def test_hot_onroad(self, mocker, controller_class):
    controller = patched_controller(mocker, controller_class)
    self.wind_up(controller)
    assert controller.update(100, True) >= 70

  @pytest.mark.parametrize(("device_type", "max_offroad_speed"), [("tici", 30), ("tizi", 30), ("mici", 33)])
  def test_offroad_limits(self, mocker, device_type, max_offroad_speed):
    controller = patched_controller(mocker, FanController, device_type)
    self.wind_up(controller, False)
    assert controller.update(100, False) == max_offroad_speed

  @pytest.mark.parametrize("device_type", ["tici", "mici"])
  def test_no_fan_wear(self, mocker, device_type):
    controller = patched_controller(mocker, FanController, device_type)
    self.wind_down(controller)
    assert controller.update(10, False) == 0

  @pytest.mark.parametrize(("device_type", "max_speed"), [("tici", 100), ("mici", 77)])
  def test_limited(self, mocker, device_type, max_speed):
    controller = patched_controller(mocker, FanController, device_type)
    self.wind_up(controller, True)
    assert controller.update(100, True) == max_speed

  @pytest.mark.parametrize("controller_class", ALL_CONTROLLERS)
  def test_windup_speed(self, mocker, controller_class):
    controller = patched_controller(mocker, controller_class)
    self.wind_down(controller, True)
    for _ in range(10):
      controller.update(90, True)
    assert controller.update(90, True) >= 60

  @pytest.mark.parametrize("device_type", ["tici", "tizi"])
  def test_c3_temperature_feedforward(self, mocker, device_type):
    controller = patched_controller(mocker, FanController, device_type)
    assert controller.update(60, True) == 30
    assert controller.update(80, True) == 50
    assert controller.update(90, True) == 75

  def test_mici_boosts_fan_target(self, mocker):
    controller = patched_controller(mocker, FanController, "mici")
    assert controller.update(60, True) == 33
    assert controller.update(90, True) == 33
