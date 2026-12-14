PURPOSE = 'Edit region.py to remove import math'
exec(open('/work/scratch/head.py').read())
import pathlib, re, sys
region_path = pathlib.Path('/work/scratch/region.py')
text = region_path.read_text()
# Remove any line that imports math
lines = text.splitlines()
new_lines = []
for line in lines:
    if re.match(r'^\s*import\s+math\b', line):
        # skip this line
        continue
    new_lines.append(line)
new_text = '\n'.join(new_lines) + '\n'
region_path.write_text(new_text)
print('Edited region.py, removed import math. New content preview:')
print('\n'.join(new_lines[:20]))
print('...')
print('Total lines:', len(new_lines))
print('요약: region.py 수정, import math 제거')