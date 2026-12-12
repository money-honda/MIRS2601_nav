"""Start the M1 program from its own installation directory."""
from pathlib import Path
import runpy

if __name__ == "__main__":
    runpy.run_path(str(Path(__file__).resolve().with_name("run.py")), run_name="__main__")
