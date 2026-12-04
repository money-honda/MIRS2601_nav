from pathlib import Path
import shutil

root = Path(__file__).resolve().parent
candidate = root / 'candidate' / 'tools'
candidate.mkdir(parents=True, exist_ok=True)
shutil.copy2(root / 'current/tools/live_map_http.py', candidate / 'live_map_http.py')
