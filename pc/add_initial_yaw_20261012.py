import difflib,json
from pathlib import Path
root=Path('/home/mirs2601/mirs260x_migration')
path=root/'src/mirs/src/odometry_publisher.cpp'
original=path.read_text()
if '"initial_yaw"' in original:
    raise RuntimeError('initial_yaw already exists; inspect before modifying')
changed=original.replace('#include <chrono>','#include <chrono>\n#include <cmath>\n#include <stdexcept>',1)
needle='this->declare_parameter<double>("count_per_rev", 4096.0);'
if original.count(needle)!=1:
    raise RuntimeError('Parameter declaration anchor mismatch')
changed=changed.replace(needle,needle+'\n\t\tthis->declare_parameter<double>("initial_yaw", 0.0);',1)
needle='count_per_rev = this->get_parameter("count_per_rev").as_double();'
if original.count(needle)!=1:
    raise RuntimeError('Parameter read anchor mismatch')
changed=changed.replace(needle,needle+'\n\t\ttheta_ = this->get_parameter("initial_yaw").as_double();\n\t\tif (!std::isfinite(theta_)) {\n\t\t\tthrow std::invalid_argument("initial_yaw must be finite (radians)");\n\t\t}\n\t\tRCLCPP_INFO(this->get_logger(), "initial_yaw=%.9f rad", theta_);',1)
backup=path.with_name(path.name+'.bak-before-initial-yaw-20261012')
if backup.exists():
    raise RuntimeError('Backup exists; do not overwrite')
backup.write_text(original)
path.write_text(changed)
diff=''.join(difflib.unified_diff(original.splitlines(True),changed.splitlines(True),fromfile=str(backup),tofile=str(path)))
(root/'logs/initial-yaw-change-20261012.diff').write_text(diff)
print(json.dumps({'backup':str(backup),'file':str(path),'diff':diff}))
