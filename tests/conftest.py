import sys
from pathlib import Path

# Let tests import robot modules (e.g. `from telem.fieldGeometry import ...`) the way robot.py does
sys.path.insert(0, str(Path(__file__).parent.parent / "src"))
