"""Start the existing preview with multi-person detection for this process only."""
from dataclasses import replace
from pathlib import Path
import runpy
import sys


def main():
    directory = Path(sys.argv.pop(1)).resolve()
    sys.path.insert(0, str(directory))
    import recognition_settings

    # The prior single-person profile can hide a second person from the gate.
    configured = recognition_settings.SETTINGS
    recognition_settings.SETTINGS = replace(configured, max_people=3, confirm_hits=max(2, configured.confirm_hits))
    runpy.run_path(str(directory/'preview.py'), run_name='__main__')


if __name__ == '__main__':
    main()
