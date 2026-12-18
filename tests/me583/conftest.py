"""ME583 test setup: put the course helper on sys.path (markers are registered in tests/conftest.py)."""
import sys
from pathlib import Path

HELPER_DIR = Path(__file__).resolve().parents[2] / 'shared' / 'ME583' / 'python'
if str(HELPER_DIR) not in sys.path:
    sys.path.insert(0, str(HELPER_DIR))
