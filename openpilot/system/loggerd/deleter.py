#!/usr/bin/env python3
import os
import shutil
import threading
from openpilot.apex import drive_upload
from openpilot.apex.web import drive_retention
from openpilot.common.hardware.hw import Paths
from openpilot.common.swaglog import cloudlog
from openpilot.system.loggerd.config import get_available_bytes, get_available_percent
from openpilot.system.loggerd.uploader import listdir_by_creation
from openpilot.system.loggerd.xattr_cache import getxattr

MIN_BYTES = 5 * 1024 * 1024 * 1024
MIN_PERCENT = 10

DELETE_LAST = ['boot', 'crash']

PRESERVE_ATTR_NAME = 'user.preserve'
PRESERVE_ATTR_VALUE = b'1'
PRESERVE_COUNT = 5


def has_preserve_xattr(d: str) -> bool:
  return getxattr(os.path.join(Paths.log_root(), d), PRESERVE_ATTR_NAME) == PRESERVE_ATTR_VALUE


def get_preserved_segments(dirs_by_creation: list[str]) -> set[str]:
  # skip deleting most recent N preserved segments (and their prior segment)
  preserved = set()
  for n, d in enumerate(filter(has_preserve_xattr, reversed(dirs_by_creation))):
    if n == PRESERVE_COUNT:
      break
    date_str, _, seg_str = d.rpartition("--")

    # ignore non-segment directories
    if not date_str:
      continue
    try:
      seg_num = int(seg_str)
    except ValueError:
      continue

    # preserve segment and two prior
    for _seg_num in range(max(0, seg_num - 2), seg_num + 1):
      preserved.add(f"{date_str}--{_seg_num}")

  return preserved


_last_meta_err_t = 0.0


def deleter_step() -> tuple[bool, str | None]:
  global _last_meta_err_t
  import time
  log_root = Paths.log_root()
  out_of_bytes = get_available_bytes(default=MIN_BYTES + 1) < MIN_BYTES
  out_of_percent = get_available_percent(default=MIN_PERCENT + 1) < MIN_PERCENT
  out_of_space = out_of_percent or out_of_bytes

  # apex: read saved drives under lock (fail closed + rate-limit error log without 0.1s spin)
  try:
    with drive_retention.locked_saved(log_root) as saved_routes:
      saved_copy = set(saved_routes)
  except Exception:
    now = time.monotonic()
    if now - _last_meta_err_t >= 60.0:
      _last_meta_err_t = now
      cloudlog.exception("apex/deleter: saved-drive metadata unreadable, pausing deletion")
    return False, None

  dirs = listdir_by_creation(log_root)

  # apex: enforce 7-day retention on unsaved drives even when disk space is healthy
  if not out_of_space:
    try:
      expired = drive_retention.expired_routes(log_root, dirs, time.time()) - saved_copy
      expired -= drive_upload.awaiting_upload(log_root, dirs, expired)  # apex: wait for the upload, up to 30 days
    except Exception:
      expired = set()
    if not expired:
      return False, None
    for delete_dir in dirs:
      route_name = drive_retention.segment_route(delete_dir)
      if not route_name or route_name not in expired or route_name in saved_copy:
        continue
      delete_path = os.path.join(log_root, delete_dir)
      try:
        if any(name.endswith(".lock") for name in os.listdir(delete_path)):
          continue
        cloudlog.info(f"deleting expired {delete_path}")
        shutil.rmtree(delete_path)
        return True, delete_path
      except OSError:
        cloudlog.exception(f"issue deleting expired {delete_path}")
    return False, None

  preserved_dirs = get_preserved_segments(dirs)

  # remove the earliest directory we can
  for delete_dir in sorted(dirs, key=lambda d: (d in DELETE_LAST, d in preserved_dirs)):
    route_name = drive_retention.segment_route(delete_dir)
    if route_name and route_name in saved_copy:
      continue
    delete_path = os.path.join(log_root, delete_dir)

    if any(name.endswith(".lock") for name in os.listdir(delete_path)):
      continue

    try:
      cloudlog.info(f"deleting {delete_path}")
      shutil.rmtree(delete_path)
      return True, delete_path
    except OSError:
      cloudlog.exception(f"issue deleting {delete_path}")
  return True, None


def deleter_thread(exit_event: threading.Event):
  while not exit_event.is_set():
    out_of_space, _ = deleter_step()
    exit_event.wait(.1 if out_of_space else 30)


def main():
  deleter_thread(threading.Event())


if __name__ == "__main__":
  main()
