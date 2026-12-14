import os, json, pathlib, hashlib, sys, textwrap

# List files in /work and /work/scratch
root = pathlib.Path('/work')
print('Root files:', list(root.iterdir()))
print('Scratch files:', list((root/'scratch').iterdir()))

# Print contents of base_carter_run.py (first 200 chars)
base_path = root/'base_carter_run.py'
print('base_carter_run.py first lines:')
print(base_path.read_text().splitlines()[:20])

# Print region.py
region_path = root/'scratch'/'region.py'
print('region.py content:')
print(region_path.read_text())

# Print assemble.py
assemble_path = root/'scratch'/'assemble.py'
print('assemble.py content:')
print(assemble_path.read_text())

# Print notes.md
notes_path = root/'scratch'/'notes.md'
print('notes.md content:')
print(notes_path.read_text())

# Print test_log.txt and final_check.txt modification times
import datetime
for fname in ['test_log.txt', 'final_check.txt', 'gpt_oss_120b_carter_run.py']:
    p = root/'scratch'/fname
    if p.exists():
        mtime = datetime.datetime.fromtimestamp(p.stat().st_mtime)
        print(fname, 'mtime', mtime.isoformat())
    else:
        print(fname, 'does NOT exist')
