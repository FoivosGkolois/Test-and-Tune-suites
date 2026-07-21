from pathlib import Path
import sys

PC = Path(__file__).resolve().parents[1]
if str(PC) not in sys.path:
    sys.path.insert(0, str(PC))
