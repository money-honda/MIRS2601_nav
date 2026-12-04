"""Read local camera metadata only; do not copy or store video/face vectors."""
import json
from pathlib import Path
import sys
import threading
import time
import uuid
from urllib.request import urlopen
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from protocol import packet_from_status


class Bridge(Node):
    def __init__(self):
        super().__init__('selected_camera_target_bridge')
        self.publisher=self.create_publisher(String,'/person_target',1)
        self.pending=None;self.lock=threading.Lock();self.stop=threading.Event()
        self.create_timer(.025,self.emit)
        self.worker=threading.Thread(target=self.poll,daemon=True);self.worker.start()

    def poll(self):
        source='webcam-'+uuid.uuid4().hex;seq=0;last=None
        while not self.stop.is_set():
            try:
                with urlopen('http://127.0.0.1:8770/target-status',timeout=.25) as response:
                    raw=response.read(65537)
                if len(raw)>65536:raise ValueError('Oversized metadata')
                status=json.loads(raw)
                packet=packet_from_status(status,source,seq,time.time())
                # Repeated polls of one inference must not count as new face observations.
                key=(packet['source'],packet['stamp'],packet['person_id'],packet['detected'])
                if key!=last:
                    last=key;seq+=1;packet['seq']=seq
                    with self.lock:self.pending=packet
            except (OSError,ValueError,TypeError,KeyError):
                # No fresh packet: the controller's capture-time deadline stops motion.
                pass
            self.stop.wait(.04)

    def emit(self):
        with self.lock:packet=self.pending;self.pending=None
        if packet is not None:
            message=String();message.data=json.dumps(packet,allow_nan=False);self.publisher.publish(message)


def main():
    rclpy.init();node=Bridge()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.stop.set();node.worker.join(1);node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
