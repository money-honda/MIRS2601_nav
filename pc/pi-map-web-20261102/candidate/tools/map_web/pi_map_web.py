"""Serve the map and navigation UI on this Pi's LAN and Tailscale addresses.

This service only polls the existing loopback APIs. It never starts ROS nodes,
resets maps, releases faults, or sends motion without an authenticated UI POST.
"""
import argparse
import gzip
import http.client
import ipaddress
import json
import os
from pathlib import Path
import secrets
import subprocess
import threading
import time
import urllib.request

os.environ['MIRS_DISABLE_WSL_RECOVERY'] = '1'
import loopback_map as bridge
from share_live_map import ShareServer, PRIVATE_NETWORKS

ROOT = Path(__file__).resolve().parents[2]
CODE_FILE = ROOT / 'logs/map-web-access-code'
VPN_NETWORK = ipaddress.ip_network('100.64.0.0/10')
MAX_BYTES = 32 * 1024 * 1024
STOP = threading.Event()


def interfaces(data=None):
    if data is None:
        result = subprocess.run(['ip', '-j', '-4', 'addr', 'show', 'up'], check=True, capture_output=True, text=True, timeout=3)
        data = json.loads(result.stdout)
    selected = {}
    for item in data:
        name = item['ifname']
        if name == 'lo' or name.startswith(('docker', 'br-', 'veth', 'virbr')) or 'LOWER_UP' not in item.get('flags', []):
            continue
        for address in item.get('addr_info', []):
            if address.get('family') != 'inet' or address.get('scope') != 'global':
                continue
            ip = ipaddress.IPv4Address(address['local'])
            network = ipaddress.IPv4Network(f"{ip}/{address['prefixlen']}", strict=False)
            if name == 'tailscale0' and ip in VPN_NETWORK:
                selected[str(ip)] = str(VPN_NETWORK)
            elif any(ip in private and network.subnet_of(private) for private in PRIVATE_NETWORKS):
                selected[str(ip)] = str(network)
    return selected


def access_code():
    CODE_FILE.parent.mkdir(parents=True, exist_ok=True)
    try:
        descriptor = os.open(CODE_FILE, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    except FileExistsError:
        pass
    else:
        with os.fdopen(descriptor, 'w') as output:
            output.write(secrets.token_urlsafe(18) + '\n')
    if os.name != 'nt':
        CODE_FILE.chmod(0o600)
    code = CODE_FILE.read_text().strip()
    if len(code) < 16 or not code.isascii():
        raise ValueError('Invalid map-web-access-code file')
    return code


class MapCache:
    def __init__(self, url='http://127.0.0.1:8768/state'):
        self.url = url
        self.lock = threading.Lock()
        self.state = {'received_at': 0, 'map': None, 'transforms': {}}

    def fetch(self):
        request = urllib.request.Request(self.url, headers={'Accept-Encoding': 'gzip'})
        with urllib.request.urlopen(request, timeout=2) as response:
            payload = response.read(MAX_BYTES + 1)
            if len(payload) > MAX_BYTES:
                raise ValueError('Map export exceeds limit')
            if response.headers.get('Content-Encoding') == 'gzip':
                payload = gzip.decompress(payload)
        if len(payload) > MAX_BYTES:
            raise ValueError('Map payload exceeds limit')
        state = json.loads(payload)
        if state.get('server_name') != 'live_map_http_readonly':
            raise ValueError('Unexpected map exporter')
        if state.get('map') is not None and not isinstance(state['map'].get('data'), list):
            raise ValueError('Invalid map data')
        with self.lock:
            self.state = state

    def poll(self):
        while not STOP.is_set():
            start = time.monotonic()
            try:
                self.fetch()
            except (OSError, ValueError, KeyError, http.client.HTTPException):
                pass  # Keep the last observation's real timestamp; never mark it fresh.
            STOP.wait(max(.05, .5 - (time.monotonic() - start)))

    def snapshot(self):
        with self.lock:
            result = dict(self.state)
        with bridge.nav_lock:
            result['navigation'] = dict(bridge.navigation)
        result.update(bridge_server_time=time.time(), web_server='mirs_pi_map_web')
        return result


def local_handler(cache):
    class LocalHandler(bridge.Handler):
        def do_GET(self):
            if self.path == '/state':
                if not self.local_host():
                    self.send_error(403)
                    return
                self.send_json(cache.snapshot())
            elif self.path == '/health' and self.local_host():
                self.send_json({'server': 'mirs_pi_map_web', 'pid': os.getpid()})
            else:
                super().do_GET()
    return LocalHandler


def run(port=8769):
    code = access_code()
    cache = MapCache()
    local = bridge.ThreadingHTTPServer(('127.0.0.1', 8766), local_handler(cache))
    local.daemon_threads = True
    listeners = {}
    for target in (local.serve_forever, cache.poll, bridge.poll_navigation):
        threading.Thread(target=target, daemon=True).start()
    try:
        while not STOP.is_set():
            try:
                desired = interfaces()
            except (OSError, ValueError, subprocess.SubprocessError):
                STOP.wait(5)
                continue
            for address in list(listeners):
                if desired.get(address) != str(listeners[address].network):
                    server = listeners.pop(address)
                    server.shutdown()
                    server.server_close()
            for address, network in desired.items():
                if address in listeners:
                    continue
                try:
                    server = ShareServer((address, port), network, code)
                except OSError as error:
                    print(f'Waiting for {address}:{port}: {error}', flush=True)
                    continue
                listeners[address] = server
                threading.Thread(target=server.serve_forever, daemon=True).start()
                print(f'Map UI ready: http://{server.allowed_host}/', flush=True)
            STOP.wait(5)
    except KeyboardInterrupt:
        pass
    finally:
        STOP.set()
        for server in listeners.values():
            server.shutdown()
            server.server_close()
        local.shutdown()
        local.server_close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--info', action='store_true')
    args = parser.parse_args()
    if args.info:
        for address in interfaces():
            print(f'地図URL: http://{address}:8769/')
        print('接続コード:', access_code())
    else:
        run()


if __name__ == '__main__':
    main()
