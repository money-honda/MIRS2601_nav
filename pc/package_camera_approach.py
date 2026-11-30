from pathlib import Path
import zipfile
root=Path(__file__).parent/'camera_approach_20261019'
out=root.parent/'camera-approach-20261019.zip'
with zipfile.ZipFile(out,'w',zipfile.ZIP_DEFLATED) as z:
    for p in root.rglob('*'):
        if not p.is_file() or '__pycache__' in p.parts:continue
        rel=p.relative_to(root)
        target=(Path('tools/camera_identity_approach')/rel.relative_to('camera_identity')
                if rel.parts[0]=='camera_identity' else Path('tools/camera_approach')/rel)
        z.write(p,str(target).replace('\\','/'))
print(out, out.stat().st_size)
