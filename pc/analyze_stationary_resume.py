import json
from collections import Counter

path = '/home/mirs2601/mirs260x_migration/logs/stationary-resume-20261011-172104.json'
with open(path) as source:
    record = json.load(source)
rows = record['encoders']
analysis = {'source': path, 'duration_s': rows[-1][0] - rows[0][0], 'wheels': {}}
for index, name in enumerate(('left', 'right')):
    changes = [(b[0], b[1][index]-a[1][index]) for a, b in zip(rows, rows[1:]) if b[1][index] != a[1][index]]
    analysis['wheels'][name] = {
        'first': rows[0][1][index], 'last': rows[-1][1][index],
        'minimum': min(row[1][index] for row in rows),
        'maximum': max(row[1][index] for row in rows),
        'step_histogram': dict(Counter(change[1] for change in changes)),
        'positive_sum': sum(max(0, change[1]) for change in changes),
        'negative_sum': sum(min(0, change[1]) for change in changes),
        'changes': changes,
    }
print(json.dumps(analysis, ensure_ascii=False))
