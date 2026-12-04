"""Run on the server machine: the unchanged upstream stress_server.py, served over HTTPS.

STRESS_CERT=cert.pem STRESS_KEY=key.pem STRESS_TOKEN=... python stress_server_tls.py <MIRS2601_mental-detect>
"""
import http.server
import os
from pathlib import Path
import runpy
import ssl
import sys


def main():
    repo = Path(sys.argv.pop(1)).resolve()
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(os.environ['STRESS_CERT'], os.environ['STRESS_KEY'])

    class TLSServer(http.server.ThreadingHTTPServer):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            # Handshake in the request thread, so a stalled client cannot block accept().
            self.socket = context.wrap_socket(self.socket, server_side=True, do_handshake_on_connect=False)

    http.server.ThreadingHTTPServer = TLSServer
    sys.path.insert(0, str(repo))
    runpy.run_path(str(repo/'stress_server.py'), run_name='__main__')


if __name__ == '__main__':
    main()
