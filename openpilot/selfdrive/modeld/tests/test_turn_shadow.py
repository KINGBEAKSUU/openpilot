import json
import socket
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from openpilot.selfdrive.modeld import turn_shadow


def frame(i):
  return SimpleNamespace(frame_id=i, timestamp_eof=i * 50_000_000)


def pair(i, extra=None):
  return object(), frame(i), object(), frame(i if extra is None else extra)


def sample(i):
  return dict(frame=i, extra=i, eof=frame(i).timestamp_eof, extra_eof=frame(i).timestamp_eof)


def test_match_requires_both_exposures_and_discards_old_samples(monkeypatch):
  monkeypatch.setattr(turn_shadow.time, 'monotonic_ns', lambda: frame(10).timestamp_eof)
  samples = [2, 7, 8, 9, 10]
  sock = Mock()
  sock.recv.side_effect = [json.dumps(sample(i)).encode() for i in samples]
  camera = Mock(side_effect=[pair(6), pair(8, 7), pair(10)])
  matches = turn_shadow.matched_frames(None, None, sock, sample(1), camera)
  matched, images = next(matches)
  assert matched == sample(10)
  assert images[1].frame_id == images[3].frame_id == 10


def test_observer_transport_is_nonblocking_and_optional(tmp_path, monkeypatch):
  monkeypatch.chdir(tmp_path)
  address = 'cmp'
  monkeypatch.setattr(turn_shadow, 'ADDRESS', address)
  transforms = {'img': np.eye(3), 'big_img': np.eye(3)}
  with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sender, socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as receiver:
    turn_shadow.send_context(sender, frame(2), frame(3), transforms)
    receiver.bind(address)
    turn_shadow.send_context(sender, frame(2), frame(3), transforms, curvature=.01)
    record = json.loads(receiver.recv(8192))
    assert (record['frame'], record['extra'], record['curvature']) == (2, 3, .01)
    assert record['transforms']['big_img'] == transforms['big_img'].tolist()
    with_socket = Mock()
    with_socket.sendto.side_effect = BlockingIOError
    turn_shadow.send_context(with_socket, frame(2), frame(3), transforms)
    assert with_socket.sendto.call_args.args[1] == socket.MSG_DONTWAIT
