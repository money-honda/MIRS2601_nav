"""Read MJPEG frames into memory and report timing only; no image files."""
import json,statistics,sys,time,urllib.request

def measure(url,count=12):
    began=time.monotonic();times=[];ids=[];sizes=[]
    with urllib.request.urlopen(url,timeout=10) as response:
        assert response.headers['Content-Type'].startswith('multipart/x-mixed-replace')
        while len(times)<count:
            line=response.readline()
            if not line:raise RuntimeError('Stream ended')
            if line.strip()!=b'--frame':continue
            headers={}
            while True:
                line=response.readline()
                if line in (b'\r\n',b'\n'):break
                key,value=line.decode().split(':',1);headers[key.lower()]=value.strip()
            size=int(headers['content-length']);data=response.read(size)
            assert len(data)==size and data.startswith(b'\xff\xd8') and data.endswith(b'\xff\xd9')
            times.append(time.monotonic());ids.append(int(headers['x-frame-id']));sizes.append(size)
    assert all(b>a for a,b in zip(ids,ids[1:])),ids
    gaps=[b-a for a,b in zip(times,times[1:])]
    return dict(url=url,frames=len(times),first_frame_ms=round((times[0]-began)*1000),
                received_fps=round((len(times)-1)/(times[-1]-times[0]),2),
                median_interval_ms=round(statistics.median(gaps)*1000),frame_ids=ids,
                mean_image_bytes=round(statistics.mean(sizes)))

if __name__=='__main__':print(json.dumps(measure(sys.argv[1])),flush=True)
