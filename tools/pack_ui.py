#!/usr/bin/env python3
"""Packt web/*.html als gzip-PROGMEM nach src/web/UiPagesGz.h."""
from __future__ import annotations

import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "src" / "web" / "UiPagesGz.h"
PAGES = (('index.html', 'PAGE_MAIN_GZ', 'PAGE_MAIN_GZ_LEN'), ('ota.html', 'PAGE_OTA_GZ', 'PAGE_OTA_GZ_LEN'), ('login.html', 'PAGE_LOGIN_GZ', 'PAGE_LOGIN_GZ_LEN'))


def _core():
    tools_candidates = []
    env = os.environ.get("ESPHUB_HUB_ROOT", "").strip()
    if env:
        tools_candidates.append(Path(env).expanduser().resolve() / "tools")
    here = Path(__file__).resolve()
    for parent in here.parents:
        tools_candidates.append(parent / "ESP32.esp-hub" / "tools")
        if parent.name == "ESP32.esp-hub":
            tools_candidates.append(parent / "tools")
    for tools in tools_candidates:
        if (tools / "pack_ui_core.py").is_file():
            sys.path.insert(0, str(tools))
            import pack_ui_core as core  # noqa: WPS433
            return core
    raise SystemExit(
        "SOURCE_UNAVAILABLE: pack_ui_core — set ESPHUB_HUB_ROOT to ESP32.esp-hub root"
    )


def main() -> int:
    return _core().pack_pages(root=ROOT, out=OUT, pages=list(PAGES))


if __name__ == "__main__":
    raise SystemExit(main())
