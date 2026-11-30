"""Fit three stationary positions, then require a separate validation capture."""
import argparse
import json
import math
from pathlib import Path
from calibration import fit,validate


def main():
    parser=argparse.ArgumentParser();sub=parser.add_subparsers(dest='command',required=True)
    fitting=sub.add_parser('fit');fitting.add_argument('samples',type=Path,nargs=3)
    fitting.add_argument('--config',type=Path,default=Path(__file__).with_name('config.json'))
    fitting.add_argument('--candidate',type=Path,required=True)
    checking=sub.add_parser('validate');checking.add_argument('--candidate',type=Path,required=True)
    checking.add_argument('--samples',type=Path,required=True);checking.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.command=='fit':
        data=[s for p in args.samples for s in json.loads(p.read_text())['samples']]
        config=json.loads(args.config.read_text());config.pop('_note',None)
        measured,report=fit(data,config['camera_x_m'],config['camera_y_m'],config['cx_px'])
        config.update(measured,calibrated=False)
        context=dict(source=data[0]['source'],person_id=data[0]['person_id'],pose=data[0]['pose'],last_stamp=max(s['stamp'] for s in data))
        args.candidate.write_text(json.dumps(dict(config=config,fit=report,context=context),indent=2))
        print(json.dumps(dict(config=config,fit=report)))
    else:
        candidate=json.loads(args.candidate.read_text());samples=json.loads(args.samples.read_text())['samples'];context=candidate['context']
        for s in samples:
            if (s['source'],s['person_id'])!=(context['source'],context['person_id']) or s['stamp']<=context['last_stamp']:
                raise ValueError('Validation needs new frames of the same person/session')
            if math.dist(s['pose'][:2],context['pose'][:2])>.03 or abs(s['pose'][2]-context['pose'][2])>.03:
                raise ValueError('Robot moved during calibration')
        report=validate(samples,candidate['config'])
        config=candidate['config'];config['calibrated']=True
        args.output.write_text(json.dumps(config,indent=2))
        args.output.with_suffix('.evidence.json').write_text(json.dumps(dict(fit=candidate['fit'],validation=report),indent=2))
        print(json.dumps(dict(calibrated=True,validation=report)))

if __name__=='__main__':main()
