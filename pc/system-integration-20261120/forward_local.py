"""Forward one TCP service for an explicitly allowed client address."""

import argparse
import ipaddress
import select
import socket
import socketserver


class RelayHandler(socketserver.BaseRequestHandler):
    def handle(self):
        if self.client_address[0] != self.server.allowed_client:
            return
        try:
            with socket.create_connection(self.server.target, timeout=5) as upstream:
                self.request.settimeout(5)
                peers = {self.request: upstream, upstream: self.request}
                readable = list(peers)
                while readable:
                    ready, _, _ = select.select(readable, [], [], 30)
                    if not ready:
                        break
                    for source in ready:
                        data = source.recv(65536)
                        if data:
                            peers[source].sendall(data)
                        else:
                            readable.remove(source)
                            peers[source].shutdown(socket.SHUT_WR)
        except OSError:
            return


class Relay(socketserver.ThreadingTCPServer):
    daemon_threads = True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('listen_ip', type=ipaddress.IPv4Address)
    parser.add_argument('listen_port', type=int)
    parser.add_argument('allowed_client', type=ipaddress.IPv4Address)
    parser.add_argument('target_ip', type=ipaddress.IPv4Address)
    parser.add_argument('target_port', type=int)
    args = parser.parse_args()

    with Relay((str(args.listen_ip), args.listen_port), RelayHandler) as server:
        server.allowed_client = str(args.allowed_client)
        server.target = (str(args.target_ip), args.target_port)
        print(f'Listening on {args.listen_ip}:{args.listen_port}', flush=True)
        server.serve_forever()


if __name__ == '__main__':
    main()
