import copy
import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from protocol import packet_from_status
from calibration import fit,validate
from person_approach.person_target import CameraTarget,Configuration


def status():
    return dict(session_id='camera-test',detection_stamp=100.,fresh=True,detection_fresh=True,
                identity={'selected_id':'P01'},people=[dict(person_id='P01',identity_state='confirmed',
                face_bbox_xywh=[300.,130.,60.,70.],source_width=640,source_height=480,
                head_yaw_deg=3.,head_pitch_deg=-7.,bbox_xyxy=[1,2,479,359])])


def samples():
    result=[]
    for label,y in [('centre',0.),('left',.55),('right',-.55)]:
        for i in range(10):
            beta=math.atan2(y+.005,2.-.255)
            result.append(dict(label=label,source='s',person_id='P01',stamp=100+len(result)*.2,
                               x=2.,y=y,u=320-520*math.tan(beta-math.radians(4))+.25*math.sin(i),
                               yaw=3.,pitch=-7.,pose=[0.,0.,0.]))
    return result


class Tests(unittest.TestCase):
    def test_selected_raw_face_not_display_or_body_box(self):
        packet=packet_from_status(status(),'bridge',1,100.1)
        self.assertEqual(packet['bbox'],[300.,130.,60.,70.])
        CameraTarget.parse(packet).valid(100.1,Configuration())
        self.assertEqual(packet['image_width'],640)

    def test_actual_capture_stamp_does_not_follow_poll_clock(self):
        a=packet_from_status(status(),'b',1,100.1);b=packet_from_status(status(),'b',1,100.4)
        self.assertEqual(a,b)
        self.assertEqual(b['identity_stamp'],100.)

    def test_selected_id_required_and_duplicate_rejected(self):
        s=status();s['identity']['selected_id']=None
        self.assertFalse(packet_from_status(s,'b',1,100.1)['detected'])
        s=status();s['people'].append(copy.deepcopy(s['people'][0]))
        self.assertFalse(packet_from_status(s,'b',1,100.1)['detected'])

    def test_missing_pitch_face_box_or_confirmed_identity_blocks(self):
        for key,value in [('head_pitch_deg',None),('face_bbox_xywh',None),('identity_state','pending')]:
            s=status();s['people'][0][key]=value
            self.assertFalse(packet_from_status(s,'b',1,100.1)['detected'])

    def test_stale_future_and_nonfinite_captures(self):
        for now in [101.,99.5]:self.assertFalse(packet_from_status(status(),'b',1,now)['detected'])
        s=status();s['detection_stamp']=float('nan')
        with self.assertRaises(ValueError):packet_from_status(s,'b',1,100.)

    def test_camera_session_is_part_of_source_epoch(self):
        a=packet_from_status(status(),'b',1,100.1)
        s=status();s['session_id']='new';b=packet_from_status(s,'b',1,100.1)
        self.assertNotEqual(a['source'],b['source'])

    def test_known_alignment_recovered_with_forward_translation(self):
        config,report=fit(samples())
        self.assertAlmostEqual(config['fx_px'],520,delta=1)
        self.assertAlmostEqual(config['camera_yaw_deg'],4,delta=.05)
        self.assertLess(report['rms_pixels'],.3)
        self.assertEqual(config['camera_x_m'],.255)
        self.assertLess(validate(samples(),config)['validation_max_error_deg'],.1)

    def test_mixed_identity_session_replay_or_robot_movement_blocks(self):
        for key,value in [('person_id','P02'),('source','other'),('stamp',100.),('pose',[.1,0.,0.])]:
            data=samples();data[-1][key]=value
            with self.assertRaises(ValueError):fit(data)

    def test_centre_only_cannot_claim_calibration(self):
        data=samples()
        for s in data:s['y']=0.
        with self.assertRaises(ValueError):fit(data)

    def test_inconsistent_and_independent_validation_blocks(self):
        data=samples()
        for i,s in enumerate(data):s['u']+=40 if i%2 else -40
        with self.assertRaises(ValueError):fit(data)
        config,_=fit(samples());data=samples()
        for s in data:s['u']+=100
        with self.assertRaises(ValueError):validate(data,config)

if __name__=='__main__':unittest.main(verbosity=2)
