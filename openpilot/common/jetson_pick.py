"""Dedicated USB Jetson Orin model preference (default / n16 / n16-kr-v8).

Ported from bin9208/carrot-rust-dev (jetson_pick.rs): keeps an explicit Orin USB
override separate from Android/Mac app picks and eGPU catalog selection.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import tempfile

ROOT = Path(__file__).resolve().parents[2]
N16_SPEC_PATH = ROOT / 'openpilot/selfdrive/modeld/model_catalog/n16.json'
DEFAULT_CACHE = Path('/data/models/carrot-jetlink-mac')
FILE_NAME = 'orin-model'

N16_SHA = '01effc679eb46d6036ce0302673a87fe2dcfcc95a679daeeb929679e53c3647a'
KR_V8_SHA = '82c9330e32bee3909aff9bd34461c51c2b2b4f5434ec06721b2b3b6332a4392e'
ORIN_MODELS = ('default', 'n16', 'n16-kr-v8')
ORIN_LABELS = {
  N16_SHA: 'N16 Nav',
  KR_V8_SHA: 'N16 KR v8',
}


def read(cache: Path = DEFAULT_CACHE) -> str:
  try:
    value = (Path(cache) / FILE_NAME).read_text(encoding='utf-8').strip()
  except FileNotFoundError:
    return 'default'
  return value if value in ORIN_MODELS else 'default'


def save(key: str, cache: Path = DEFAULT_CACHE) -> str:
  if key not in ORIN_MODELS:
    raise ValueError('unknown Orin model')
  cache_dir = Path(cache)
  cache_dir.mkdir(parents=True, exist_ok=True)
  fd, tmp_name = tempfile.mkstemp(dir=cache_dir, prefix='.orin-model-', suffix='.tmp')
  tmp_path = Path(tmp_name)
  try:
    with os.fdopen(fd, 'w', encoding='utf-8') as stream:
      stream.write(key)
      stream.flush()
      os.fsync(stream.fileno())
    os.replace(tmp_path, cache_dir / FILE_NAME)
  except Exception:
    tmp_path.unlink(missing_ok=True)
    raise
  return key


def resolve_spec(cache: Path = DEFAULT_CACHE) -> dict | None:
  """Return the pinned ModelSpec dict for the Orin override, or None for default."""
  key = read(cache)
  if key == 'default':
    return None
  spec = json.loads(N16_SPEC_PATH.read_text(encoding='utf-8'))
  if key == 'n16-kr-v8':
    spec['sha256'] = KR_V8_SHA
  return spec


def model_label(sha256: str | None) -> str | None:
  if not isinstance(sha256, str):
    return None
  return ORIN_LABELS.get(sha256.lower())
