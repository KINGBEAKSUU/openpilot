import os
import pytest
import signal
import time
from types import SimpleNamespace

from openpilot.cereal import car
from openpilot.common.params import Params
import openpilot.system.manager.manager as manager
from openpilot.system.manager.process import ensure_running
from openpilot.system.manager.process_config import managed_processes, procs
from openpilot.system.hardware import HARDWARE

os.environ['FAKEUPLOAD'] = "1"

MAX_STARTUP_TIME = 3
BLACKLIST_PROCS = ['manage_athenad', 'pandad', 'pigeond']


@pytest.mark.parametrize("was_onroad", [False, True])
@pytest.mark.parametrize("panda_confirms", [False, True])
def test_prepare_reboot_waits_for_fresh_panda_confirmation(monkeypatch, was_onroad, panda_confirms):
  state = {"IsOnroad": was_onroad, "DoReboot": True}
  params = SimpleNamespace(get_bool=state.__getitem__, put_bool=state.__setitem__)
  no_output = SimpleNamespace(safetyModel="noOutput", controlsAllowed=False)
  active = SimpleNamespace(safetyModel="hyundaiCanfd", controlsAllowed=True)
  responses = iter([
    (True, True, 99, [no_output]),  # Stale confirmation.
    (True, False, 101, [no_output]),
    (False, True, 101, [no_output]),
    (True, True, 102, []),
    (True, True, 103, [no_output, active]),
    (True, True, 104, [no_output, no_output] if panda_confirms else [active]),
  ])

  class FakePandaStates:
    polls = 0

    def update(self, timeout):
      assert state["IsOnroad"] is False
      self.polls += 1
      updated, valid, timestamp, self.pandas = next(responses)
      self.updated = {"pandaStates": updated}
      self.valid = {"pandaStates": valid}
      self.logMonoTime = {"pandaStates": timestamp}

    def __getitem__(self, service):
      assert service == "pandaStates"
      return self.pandas

  sm = FakePandaStates()
  times = iter([0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 3.0])
  monkeypatch.setattr(manager, "time", SimpleNamespace(CLOCK_MONOTONIC=time.CLOCK_MONOTONIC,
                                                      monotonic=lambda: next(times), clock_gettime_ns=lambda _: 100))

  assert manager.prepare_reboot(params, sm) is panda_confirms
  assert sm.polls == 6
  assert state == {"IsOnroad": False if panda_confirms else was_onroad, "DoReboot": panda_confirms}


class TestManager:
  def setup_method(self):
    HARDWARE.set_power_save(False)

    # ensure clean CarParams
    params = Params()
    params.clear_all()

  def teardown_method(self):
    manager.manager_cleanup()

  def test_manager_prepare(self):
    os.environ['PREPAREONLY'] = '1'
    manager.main()

  def test_duplicate_procs(self):
    assert len(procs) == len(managed_processes), "Duplicate process names"

  def test_driver_monitoring_setting_and_session_disable_stop_only_model(self):
    CP = car.CarParams.new_message()
    params = Params()
    params.put_bool("IsDriverViewEnabled", False)
    params.put_bool("DriverMonitoringEnabled", True)

    params.remove("DriverMonitoringSessionDisabled")
    assert managed_processes["dmonitoringmodeld"].should_run(True, params, CP)
    assert managed_processes["dmonitoringd"].should_run(True, params, CP)

    params.put_bool("DriverMonitoringSessionDisabled", True)
    assert not managed_processes["dmonitoringmodeld"].should_run(True, params, CP)
    assert managed_processes["dmonitoringd"].should_run(True, params, CP)
    assert not managed_processes["dmonitoringmodeld"].should_run(False, params, CP)
    assert not managed_processes["dmonitoringd"].should_run(False, params, CP)

    params.remove("DriverMonitoringSessionDisabled")
    params.put_bool("DriverMonitoringEnabled", False)
    assert not managed_processes["dmonitoringmodeld"].should_run(True, params, CP)
    assert managed_processes["dmonitoringd"].should_run(True, params, CP)

    params.put_bool("IsDriverViewEnabled", True)
    assert managed_processes["dmonitoringmodeld"].should_run(False, params, CP)
    assert managed_processes["dmonitoringd"].should_run(False, params, CP)

  def test_ignition_reset_stops_dm_writer_before_clearing_session_params(self, monkeypatch):
    events = []

    class FakeDmProcess:
      def stop(self, block=True):
        events.append(("stop", block))

    class FakeParams:
      def clear_all(self, flag):
        events.append(("clear", flag))

    monkeypatch.setitem(manager.managed_processes, "dmonitoringd", FakeDmProcess())
    manager.clear_ignition_on_params(FakeParams())

    assert events == [
      ("stop", True),
      ("clear", manager.ParamKeyFlag.CLEAR_ON_IGNITION_ON),
    ]


  def test_radard_is_always_carrot_radar(self):
    CP = car.CarParams.new_message()
    params = Params()
    process = managed_processes["radard"]

    assert "radard_dpath" not in managed_processes
    assert process.module == "openpilot.selfdrive.carrot.radar.radard_dpath"
    assert not process.should_run(False, params, CP)
    assert process.should_run(True, params, CP)

  def test_carrot_navi_is_permanent_7714_owner(self):
    process = managed_processes["carrot_navi"]
    CP = car.CarParams.new_message()
    params = Params()

    params.put("ClusterHud", "0")
    assert process.should_run(False, params, CP)
    params.put("ClusterHud", "1")
    assert process.should_run(False, params, CP)

  def test_cluster_hud_allows_carrot_vision_processes(self):
    CP = car.CarParams.new_message()
    CP.notCar = False
    params = Params()
    params.put_bool("CarrotVisionEnabled", True)
    params.put_bool("CarrotVisionActive", False)

    params.put("ClusterHud", "0")
    assert not managed_processes["carrot_vision_encoderd"].should_run(False, params, CP)
    assert managed_processes["carrot_webrtcd"].should_run(True, params, CP)
    assert managed_processes["carrot_vision_encoderd"].should_run(True, params, CP)
    params.put_bool("CarrotVisionActive", True)
    assert managed_processes["carrot_vision_encoderd"].should_run(True, params, CP)

    params.put("ClusterHud", "1")
    assert managed_processes["carrot_cluster"].should_run(True, params, CP)
    assert managed_processes["carrot_webrtcd"].should_run(True, params, CP)
    assert managed_processes["carrot_vision_encoderd"].should_run(True, params, CP)
    assert not managed_processes["carrot_vision_encoderd"].should_run(False, params, CP)

    params.put_bool("CarrotVisionActive", False)
    assert managed_processes["carrot_vision_encoderd"].should_run(True, params, CP)
    params.put_bool("CarrotVisionEnabled", False)
    assert managed_processes["carrot_cluster"].should_run(True, params, CP)
    assert not managed_processes["carrot_webrtcd"].should_run(True, params, CP)
    assert not managed_processes["carrot_vision_encoderd"].should_run(True, params, CP)

  def test_removed_cluster_hud_mode_is_inactive(self):
    CP = car.CarParams.new_message()
    CP.notCar = False
    params = Params()
    params.put_bool("CarrotVisionEnabled", True)
    params.put_bool("CarrotVisionActive", True)
    params.put("ClusterHud", "2")

    assert not managed_processes["carrot_cluster"].should_run(True, params, CP)
    assert managed_processes["carrot_webrtcd"].should_run(True, params, CP)
    assert managed_processes["carrot_vision_encoderd"].should_run(True, params, CP)

  def test_blacklisted_procs(self):
    # TODO: ensure there are blacklisted procs until we have a dedicated test
    assert len(BLACKLIST_PROCS), "No blacklisted procs to test not_run"

  def test_set_params_with_default_value(self):
    params = Params()
    params.clear_all()

    os.environ['PREPAREONLY'] = '1'
    manager.main()
    for k in params.all_keys():
      default_value = params.get_default_value(k)
      if default_value is not None:
        assert params.get(k) == default_value
    assert params.get("OpenpilotEnabledToggle")
    assert params.get("RouteCount") == 0

  @pytest.mark.skip("this test is flaky the way it's currently written, should be moved to test_onroad")
  def test_clean_exit(self, subtests):
    """
      Ensure all processes exit cleanly when stopped.
    """
    HARDWARE.set_power_save(False)
    manager.manager_init()

    CP = car.CarParams.new_message()
    procs = ensure_running(managed_processes.values(), True, Params(), CP, not_run=BLACKLIST_PROCS)

    time.sleep(10)

    for p in procs:
      with subtests.test(proc=p.name):
        state = p.get_process_state_msg()
        assert state.running, f"{p.name} not running"
        exit_code = p.stop(retry=False)

        assert p.name not in BLACKLIST_PROCS, f"{p.name} was started"

        assert exit_code is not None, f"{p.name} failed to exit"

        # TODO: interrupted blocking read exits with 1 in cereal. use a more unique return code
        exit_codes = [0, 1]
        if p.sigkill:
          exit_codes = [-signal.SIGKILL]
        assert exit_code in exit_codes, f"{p.name} died with {exit_code}"
