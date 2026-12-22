"""Use the checked-out mission ledger in uninstalled field tests."""
from pathlib import Path
import sys


sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'ros2_ws/src/mission_manager'))
