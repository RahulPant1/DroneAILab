"""Where the games keep the player's progress (best times, stars, coins): data/ normally.

Set DRONELAB_SAVE_DIR to put them somewhere else: the browser checks (scripts/ui_check.sh) point it at a
temporary folder so flying test laps never touches a real player's saves. Read once, at import.
"""

from __future__ import annotations

import os
from pathlib import Path

SAVE_DIR = Path(os.environ.get("DRONELAB_SAVE_DIR") or Path(__file__).resolve().parents[2] / "data")
