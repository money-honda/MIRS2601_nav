"""One explicit, reversible choice shared by map and motion gateways."""
import json
from pathlib import Path


def validate(data):
    enabled=data.get('use_encoders')
    if type(enabled) is not bool:raise ValueError('use_encoders must be boolean')
    control=data.get('motor_control')
    if control!=('pid' if enabled else 'open_loop'):
        raise ValueError('Encoder use and motor control mode disagree')
    return enabled,control


PATH=Path(__file__).with_name('encoder_runtime.json')
USE_ENCODERS,MOTOR_CONTROL=validate(json.loads(PATH.read_text(encoding='utf-8')) if PATH.exists()
                                  else {'use_encoders':True,'motor_control':'pid'})
