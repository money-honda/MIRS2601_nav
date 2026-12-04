"""Start the interaction app. Default demo mode never contacts the robot."""
import argparse
from pathlib import Path
import threading
import webbrowser
from interaction_config import load_config
from interaction_manager import InteractionManager
from navigation_client import DemoNavigation, NavigationClient
from session_store import SessionStore
from stress_analyzer import DemoAnalyzer, CommandAnalyzer
from web_server import make_server


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', default=str(Path(__file__).with_name('interaction_settings.json')))
    p.add_argument('--mode', choices=['demo', 'live'])
    p.add_argument('--port', type=int, default=8790)
    p.add_argument('--open-browser', action='store_true')
    a = p.parse_args()
    cfg = load_config(a.config, a.mode)
    demo = cfg['mode'] == 'demo'
    manager = InteractionManager(cfg, DemoNavigation() if demo else NavigationClient(cfg['navigation_url']),
                                 DemoAnalyzer() if demo else CommandAnalyzer(cfg), SessionStore(cfg['data_dir']))
    try:
        server = make_server(manager, a.port)
    except Exception:
        manager.close()
        raise
    url = f'http://127.0.0.1:{server.server_port}'
    print(f'MIRS interaction: {url}  mode={cfg["mode"]}', flush=True)
    if demo:
        print('DEMO: no motor commands, no camera capture, analysis value is simulated.', flush=True)
    if a.open_browser:
        threading.Timer(.3, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        pass
    finally:
        manager.close()
        server.server_close()


if __name__ == '__main__':
    main()
