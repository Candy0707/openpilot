#!/usr/bin/env python3
# MIT License - Copyright (c) 2026 Candy

import importlib
from itertools import chain
import os
from unittest.mock import patch

from openpilot.common.basedir import BASEDIR
from openpilot.system.ui.lib.multilang import SYSTEM_UI_DIR, UI_DIR, TRANSLATIONS_DIR, multilang
from openpilot.selfdrive.ui.translations.potools import (extract_strings, extract_event_strings, generate_pot, merge_po, init_po)
import openpilot.selfdrive.selfdrived.events as events_mod
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP

LANGUAGES_FILE = os.path.join(str(TRANSLATIONS_DIR), "languages.json")
POT_FILE = os.path.join(str(TRANSLATIONS_DIR), "app.pot")


def update_translations():
  """掃描 UI 檔案與事件字典，更新 .pot 樣板與各語系 .po 翻譯檔。"""
  files = []
  for root, _, filenames in chain(os.walk(SYSTEM_UI_DIR),
                                  os.walk(os.path.join(str(UI_DIR), "widgets")),
                                  os.walk(os.path.join(str(UI_DIR), "layouts")),
                                  os.walk(os.path.join(str(UI_DIR), "onroad")),
                                  os.walk(os.path.join(str(UI_DIR), "mici")),
                                  os.walk(os.path.join(str(UI_DIR), "sunnypilot")),
                                  ):
    for filename in filenames:
      if filename.endswith(".py"):
        files.append(os.path.relpath(os.path.join(root, filename), BASEDIR))

  # 提取 UI 原始碼中的可翻譯字串
  entries = extract_strings(files, BASEDIR)

  # 分別模擬標 tizi 與 mici 裝置重新載入 events.py
  for device_type in ("tizi", "mici"):
    with patch.object(events_mod.HARDWARE, "get_device_type", return_value=device_type):
      importlib.reload(events_mod)
      entries = extract_event_strings(events_mod.EVENTS, "openpilot/selfdrive/selfdrived/events.py", entries)

  entries = extract_event_strings(EVENTS_SP, "openpilot/sunnypilot/selfdrive/selfdrived/events.py", entries)
  generate_pot(entries, POT_FILE)

  # 更新或初始化各語系的 .po 翻譯檔
  for name in multilang.languages.values():
    po_file = os.path.join(str(TRANSLATIONS_DIR), f"app_{name}.po")
    if os.path.exists(po_file):
      merge_po(po_file, POT_FILE)
    else:
      init_po(POT_FILE, po_file, name)


if __name__ == "__main__":
  update_translations()
