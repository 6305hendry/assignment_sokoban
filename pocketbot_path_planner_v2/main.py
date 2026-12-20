"""Single-command entry point for the Pocketbot Path Planner v2 web app and API."""
from pathlib import Path
import sys

PLANNER_SOURCE = Path(__file__).resolve().parent / "path_planner" / "src"
sys.path.insert(0, str(PLANNER_SOURCE))

from pocketbot_planner.api import main


if __name__ == "__main__":
    main()
