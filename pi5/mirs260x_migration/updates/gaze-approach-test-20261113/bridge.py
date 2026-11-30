"""Copy camera metadata only to the isolated body-test input topic."""
import json,threading,time
from urllib.request import urlopen
import rclpy
from std_msgs.msg import String

def main():
    rclpy.init();node=rclpy.create_node('gaze_test_metadata_bridge')
    publisher=node.create_publisher(String,'/gaze_test/target',1)
    lock=threading.Lock();pending=[None];stop=threading.Event()
    def poll():
        while not stop.is_set():
            try:
                with urlopen('http://127.0.0.1:8772/status',timeout=.3) as response:raw=response.read(65537)
                if len(raw)>65536:raise ValueError('Metadata too large')
                data=json.loads(raw)
                with lock:pending[0]=data
            except (OSError,ValueError):pass
            stop.wait(.05)
    def emit():
        with lock:data=pending[0];pending[0]=None
        if data is not None:
            message=String();message.data=json.dumps(data,allow_nan=False);publisher.publish(message)
    node.create_timer(.025,emit);worker=threading.Thread(target=poll,daemon=True);worker.start()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:stop.set();worker.join(1);node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
