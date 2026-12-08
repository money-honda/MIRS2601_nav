"""Use the camera that the Pi 4 forwards over the LAN cable (pi4/camera-forward) when this Pi 5 has no USB camera.

The existing previews look in /dev/v4l/by-id and open with CAP_V4L2; install() makes that lookup fall back to
the Pi 4 stream and opens it with FFmpeg, so they need no edits. A USB camera on the Pi 5 still wins.

Run another preview through it:  python pi4_camera.py preview.py [args...]
"""
from pathlib import Path
import runpy
import sys

URL = 'tcp://192.168.50.4:8554'
BY_ID = Path('/dev/v4l/by-id')


def install(cv2):
    glob = Path.glob

    def glob_or_pi4(self, pattern, *args, **kwargs):
        found = list(glob(self, pattern, *args, **kwargs))
        return found or ([URL] if self == BY_ID and pattern == '*-video-index0' else [])

    capture = cv2.VideoCapture

    def open_url_with_ffmpeg(source, *args):
        return capture(source, cv2.CAP_FFMPEG) if str(source) == URL else capture(source, *args)

    # ponytail: process-wide patches; give the previews a camera-source option if they ever get edited anyway.
    Path.glob = glob_or_pi4
    cv2.VideoCapture = open_url_with_ffmpeg


if __name__ == '__main__':
    import cv2
    install(cv2)
    target = Path(sys.argv[1]).resolve()
    sys.argv = sys.argv[1:]
    sys.path.insert(0, str(target.parent))
    runpy.run_path(str(target), run_name='__main__')
