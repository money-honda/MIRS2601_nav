"""Run on the server machine: the unchanged upstream stress_server.py, served over HTTPS.

With onnxruntime-gpu installed, the emotion and face ID models run on the GPU.
With insightface installed, upstream picks it (buffalo_l) to tell people apart.

STRESS_CERT=cert.pem STRESS_KEY=key.pem STRESS_TOKEN=... python stress_server_tls.py <MIRS2601_mental-detect>
"""
import http.server
import os
from pathlib import Path
import runpy
import ssl
import sys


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
    import peroson_detect  # stress_server.py reuses this module
    use_cuda(peroson_detect)
    runpy.run_path(str(repo/'stress_server.py'), run_name='__main__')


if __name__ == '__main__':
    main()
