"""Tests for USB Jetson Orin N16 KR v8 selection, preparation, and status reporting."""
from __future__ import annotations

import json
from types import SimpleNamespace
import pytest

from openpilot.common import jetson_pick, jetlink_status
from openpilot.selfdrive.modeld.jetlink import contracts, mac
from jetlink.client import EngineMissing
from jetlink.spec import ModelSpec


def test_jetson_pick_roundtrip_and_spec_resolution(tmp_path):
  assert jetson_pick.read(tmp_path) == 'default'
  assert jetson_pick.resolve_spec(tmp_path) is None

  jetson_pick.save('n16-kr-v8', tmp_path)
  assert jetson_pick.read(tmp_path) == 'n16-kr-v8'
  spec_dict = jetson_pick.resolve_spec(tmp_path)
  assert spec_dict is not None
  assert spec_dict['sha256'] == jetson_pick.KR_V8_SHA
  spec = ModelSpec.from_dict(spec_dict)
  assert contracts.validate_model_spec(spec).sha256 == jetson_pick.KR_V8_SHA
  assert contracts.model_name(spec) == 'N16 KR v8'

  jetson_pick.save('n16', tmp_path)
  spec_n16 = jetson_pick.resolve_spec(tmp_path)
  assert spec_n16 is not None and spec_n16['sha256'] == jetson_pick.N16_SHA

  jetson_pick.save('default', tmp_path)
  assert jetson_pick.resolve_spec(tmp_path) is None

  with pytest.raises(ValueError):
    jetson_pick.save('unknown-model', tmp_path)


def test_prepare_jetson_selects_kr_v8_and_enforces_gates(tmp_path):
  jetson_pick.save('n16-kr-v8', tmp_path)
  spec_dict = jetson_pick.resolve_spec(tmp_path)
  expected_spec = ModelSpec.from_dict(spec_dict)

  class FakeClient:
    def __init__(self, *, missing=False):
      self.t = SimpleNamespace()
      self.progress_cb = None
      self._should_stop = lambda: False
      self.calls = []
      self.missing = missing

    def ensure_engine(self, sha, nbytes, **kw):
      self.calls.append((sha, nbytes))
      if self.missing:
        raise EngineMissing('need_upload')
      return expected_spec

    def state(self):
      return {'loaded': None, 'engine_state': 'none'}

  # 1. v2 without navigation capabilities must fail closed
  peer_bad_v2 = {'protocol': 2, 'carrot_host': 'jetson', 'backend': 'trt', 'device': 'Orin NX', 'loaded': jetson_pick.KR_V8_SHA}
  with pytest.raises(ValueError, match='v2 navigation'):
    mac.prepare_jetson(FakeClient(), peer_bad_v2, lambda: True, lambda: True, lambda *a: None, cache=tmp_path)

  # 2. Missing engine in Jetson cache raises clear deferred error (never uploads)
  peer_v2 = {**peer_bad_v2, 'stateful_v2': True, 'carrot_nav_u8_v1': True}
  with pytest.raises(mac.PreparationDeferred, match='N16 KR v8 requires its prepared engine'):
    mac.prepare_jetson(FakeClient(missing=True), peer_v2, lambda: True, lambda: True, lambda *a: None, cache=tmp_path)

  # 3. Ready prepared engine validates and returns KR v8 spec
  client = FakeClient(missing=False)
  res = mac.prepare_jetson(client, peer_v2, lambda: True, lambda: True, lambda *a: None, cache=tmp_path)
  assert res.sha256 == jetson_pick.KR_V8_SHA
  assert client.calls == [(jetson_pick.KR_V8_SHA, expected_spec.nbytes)]


def test_jetlink_diagnostics_exposes_sha256_when_ready(tmp_path, monkeypatch):
  link_path = tmp_path / 'carrot-jetlink.json'
  model_path = tmp_path / 'carrot-jetlink-model.json'
  monkeypatch.setattr(jetlink_status, 'LINK_STATUS', link_path)
  monkeypatch.setattr(jetlink_status, 'MODEL_STATUS', model_path)
  monkeypatch.setattr(jetlink_status.time, 'monotonic', lambda: 100.0)

  link_path.write_text(json.dumps({
    'state': 'ready',
    'updated': 99.5,
    'sha256': jetson_pick.KR_V8_SHA,
    'peer': {'carrot_host': 'jetson', 'backend': 'trt', 'device': 'Orin NX'},
    'telemetry': {'carrot_health': {'age_s': 0.1, 'severity': 'ok', 'temp_c': 55.0, 'addresses': []}},
    'telemetry_updated': 99.5,
  }), encoding='utf-8')
  diag = jetlink_status.diagnostics()
  assert diag is not None
  assert diag['label'] == 'jetSON'
  assert diag['sha256'] == jetson_pick.KR_V8_SHA
