import importlib.util,json,threading,unittest,urllib.request,urllib.error
from pathlib import Path
spec=importlib.util.spec_from_file_location('map_proxy',Path(__file__).with_name('serve_live_map_windows.py'))
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
calls=[]
def fake_call(path,body=None):calls.append((path,body));return 200,{'ok':True,'plan_id':'test'}
module.nav_call=fake_call
server=module.ThreadingHTTPServer(('127.0.0.1',0),module.Handler)
threading.Thread(target=server.serve_forever,daemon=True).start()
class ProxyTests(unittest.TestCase):
    def post(self,origin='http://127.0.0.1:8766',token=None):
        req=urllib.request.Request('http://127.0.0.1:'+str(server.server_port)+'/api/nav/preview',data=b'{"x":1,"y":2}',headers={'Host':'127.0.0.1:8766','Origin':origin,'Content-Type':'application/json','X-MIRS-Token':token or module.TOKEN})
        try:
            with urllib.request.urlopen(req) as response:return response.status,json.load(response)
        except urllib.error.HTTPError as error:return error.code,json.load(error)
    def test_good_preview(self):
        before=len(calls);code,body=self.post();self.assertEqual(code,200);self.assertEqual(calls[before][0],'preview')
    def test_foreign_origin(self):
        before=len(calls);self.assertEqual(self.post(origin='http://other.example')[0],403);self.assertEqual(len(calls),before)
    def test_bad_token(self):
        before=len(calls);self.assertEqual(self.post(token='wrong')[0],403);self.assertEqual(len(calls),before)
if __name__=='__main__':
    try:unittest.main()
    finally:server.shutdown()
