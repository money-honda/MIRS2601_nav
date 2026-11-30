"""Optional, checked hooks for the shared mental-detect main program.

The original file is neither edited nor imported by demo/tests. This runner
executes it only when the operator explicitly selects the camera subcommand.
"""
import ast
import os
from pathlib import Path
import sys
import time
from camera_target_output import TargetOutput


class DetectorHooks:
    def __init__(self, output):
        self.output = output
        self.evidence = None

    def identity(self, state):
        tracker, embedding = state['id_tracker'], state['emb']
        best_id, similarity = tracker._best_match(embedding)
        confirmed = (state.get('id_backend') in ('deepface', 'insightface')
                     and best_id == state['fid'] and similarity >= tracker.sim_threshold
                     and tracker._pending_count == 0)
        self.evidence = (state['frame_count'], state['fid'], confirmed)

    def frame(self, state):
        width, height = state['frame_w'], state['frame_h']
        if not state['face_present']:
            self.output.lost(width, height)
            self.evidence = None
            return
        # Do not attach an old identity to a newly positioned face rectangle.
        if self.evidence is None or self.evidence[0] != state['frame_count']:
            if state['frame_count'] % state['FACE_ID_EVERY'] == 0:
                self.output.lost(width, height)
            return
        matrices = state['result'].facial_transformation_matrixes
        if not matrices:
            self.output.lost(width, height)
            return
        pitch, yaw, _ = state['matrix_to_euler'](matrices[0])
        # The hook's locals are augmented with required constants/functions.
        self.output.write(stamp=float(state['now']), identity_stamp=float(state['now']),
                          person_id=int(self.evidence[1]), bbox=list(state['last_bbox']),
                          image_width=width, image_height=height, detected=True,
                          identity_confirmed=bool(self.evidence[2]),
                          head_yaw_deg=float(yaw), head_pitch_deg=float(pitch))


def instrument(source, filename='<mental-detect>'):
    tree = ast.parse(source, filename)
    if '__mirs_camera_identity' in source or '__mirs_camera_frame' in source:
        raise ValueError('Source already contains robot hooks')
    mains = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main']
    if len(mains) != 1:
        raise ValueError('Unsupported detector: expected one main()')
    counts = {'identity': 0, 'frame': 0}

    def hook(name):
        # locals() alone omits FACE_ID_EVERY and matrix_to_euler globals.
        return ast.parse(f'{name}(dict(locals(), FACE_ID_EVERY=FACE_ID_EVERY, matrix_to_euler=matrix_to_euler))').body[0]

    def visit_block(block):
        result = []
        for statement in block:
            for field in ('body', 'orelse', 'finalbody'):
                child = getattr(statement, field, None)
                if isinstance(child, list): setattr(statement, field, visit_block(child))
            for handler in getattr(statement, 'handlers', []):
                handler.body = visit_block(handler.body)
            result.append(statement)
            if (isinstance(statement, ast.Assign) and len(statement.targets) == 1
                    and isinstance(statement.targets[0], ast.Tuple)
                    and [getattr(e, 'id', None) for e in statement.targets[0].elts] == ['last_face_id', 'last_face_sim']):
                result.append(hook('__mirs_camera_identity')); counts['identity'] += 1
            if isinstance(statement, ast.If) and isinstance(statement.test, ast.Name) and statement.test.id == 'face_present':
                # Only the main image-analysis branch has this assignment.
                if any(isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'last_bbox'
                                                         for t in n.targets) for n in ast.walk(statement)):
                    result.append(hook('__mirs_camera_frame')); counts['frame'] += 1
        return result

    mains[0].body = visit_block(mains[0].body)
    if counts != {'identity': 1, 'frame': 1}:
        raise ValueError('Detector structure changed. Integrate TargetOutput.write() in its selected-target loop instead.')
    return ast.fix_missing_locations(tree)


def run(source_path, output_path):
    path = Path(source_path).resolve()
    tree = instrument(path.read_text(encoding='utf-8-sig'), str(path))
    if not (path.parent/'config.py').exists():
        raise ValueError('The shared detector imports config.py. Use the teammate\'s complete working folder including config.py.')
    output = TargetOutput(output_path)
    hooks = DetectorHooks(output)
    namespace = {'__name__': '__main__', '__file__': str(path),
                 '__mirs_camera_identity': hooks.identity, '__mirs_camera_frame': hooks.frame}
    previous_dir = Path.cwd()
    sys.path.insert(0, str(path.parent))
    try:
        os.chdir(path.parent)
        exec(compile(tree, str(path), 'exec'), namespace)
    finally:
        output.lost()
        os.chdir(previous_dir)
        sys.path.pop(0)
