"""Run on the server machine: the unchanged upstream stress_server.py, served over HTTPS.

With onnxruntime-gpu installed, the emotion and face ID models run on the GPU.
With insightface installed, upstream picks it (buffalo_l) to tell people apart.

STRESS_CERT=cert.pem STRESS_KEY=key.pem STRESS_TOKEN=... python stress_server_tls.py <MIRS2601_mental-detect>
"""
import http.server
import io
import os
from pathlib import Path
import runpy
import ssl
import sys
import threading

# Scores a person until their own baseline is learned (60 samples). (mean, spread) per feature.
# ponytail: hand-picked, not validated on people; replace with medians measured on site.
FIXED_BASELINE = dict(emo=(.20, .20), brow=(.10, .15), head=(5., 8.), mouth=(.10, .15), eye=(.25, .20),
                      blink=(0., 1e9))  # a blink rate cannot be measured in 2s: ignored


def use_cuda(upstream):
    """Upstream asks for CPU only: move its ONNX sessions to the GPU for this process."""
    import onnxruntime as ort
    if 'CUDAExecutionProvider' not in ort.get_available_providers():
        print('GPUが使えないためCPUで動かします', flush=True)
        return
    providers = ['CUDAExecutionProvider', 'CPUExecutionProvider']
    base = ort.InferenceSession

    class CudaSession(base):
        def __init__(self, path_or_bytes, sess_options=None, providers_=None, **kwargs):
            kwargs['providers'] = providers
            super().__init__(path_or_bytes, sess_options, **kwargs)
            if 'CUDAExecutionProvider' not in self.get_providers():
                raise RuntimeError('GPUの初期化に失敗しました')

    ort.InferenceSession = CudaSession  # before insightface subclasses it

    def recognizer():
        from insightface.app import FaceAnalysis
        app = FaceAnalysis(name=upstream.FACE_ID_MODEL, allowed_modules=['detection', 'recognition'],
                           providers=providers)
        size = upstream.FACE_ID_DET_SIZE
        app.prepare(ctx_id=0, det_size=(size, size))  # upstream passes -1, which forces the CPU
        return app

    upstream.create_face_recognizer = recognizer
    print('感情認識と顔識別をGPU(CUDA)で動かします', flush=True)


def fixed_baseline(upstream):
    """Give new people a score at once instead of waiting for their own baseline."""
    learned = upstream.PersonStore.passive_baseline_dict
    fixed = {f'{name}_{key}': value for name, pair in FIXED_BASELINE.items() for key, value in zip(('mean', 'std'), pair)}

    def baseline(self, person_id):
        return learned(self, person_id) or dict(fixed)

    upstream.PersonStore.passive_baseline_dict = baseline


def keep_order(handler):
    """Parallel uploads can overtake each other; the detector must never see time run backwards."""
    process = handler.do_POST
    turn = threading.Lock()
    latest = {}

    def ordered(self):
        token = os.environ.get('STRESS_TOKEN')
        if token and self.headers.get('X-Token') != token:
            return process(self)  # upstream refuses without reading the body
        length = int(self.headers.get('Content-Length', 0))
        if not 0 <= length <= 1_000_000:
            return self.send_error(413)
        body = self.rfile.read(length)  # outside the lock, so uploads stay parallel
        try:
            stamp = float(self.headers['X-Timestamp'])
        except (TypeError, ValueError):
            stamp = None
        session = self.headers.get('X-Session-ID')
        with turn:
            if stamp is not None and stamp <= latest.get(session, float('-inf')):
                reply = b'{"score": null, "stale": true}'
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(reply)))
                self.end_headers()
                self.wfile.write(reply)
                return
            stream, self.rfile = self.rfile, io.BytesIO(body)
            try:
                process(self)
            finally:
                self.rfile = stream
            if stamp is not None:
                latest[session] = stamp

    handler.do_POST = ordered


def keep_alive(handler):
    """Let the robot reuse one TLS connection. Upstream sends Content-Length on every reply."""
    send_response = handler.send_response

    def close_on_error(self, code, message=None):
        send_response(self, code, message)
        if code != 200:  # upstream may reply without reading the body
            self.send_header('Connection', 'close')

    handler.send_response = close_on_error
    handler.protocol_version = 'HTTP/1.1'
    handler.disable_nagle_algorithm = True  # headers and body are written separately
    handler.timeout = 30  # drop idle or stalled connections


def main():
    repo = Path(sys.argv.pop(1)).resolve()
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(os.environ['STRESS_CERT'], os.environ['STRESS_KEY'])

    class TLSServer(http.server.ThreadingHTTPServer):
        def __init__(self, address, handler):
            keep_alive(handler)
            keep_order(handler)
            super().__init__(address, handler)
            # Handshake in the request thread, so a stalled client cannot block accept().
            self.socket = context.wrap_socket(self.socket, server_side=True, do_handshake_on_connect=False)

    http.server.ThreadingHTTPServer = TLSServer
    sys.path.insert(0, str(repo))
    import peroson_detect  # stress_server.py reuses this module
    use_cuda(peroson_detect)
    fixed_baseline(peroson_detect)
    runpy.run_path(str(repo/'stress_server.py'), run_name='__main__')


if __name__ == '__main__':
    main()
