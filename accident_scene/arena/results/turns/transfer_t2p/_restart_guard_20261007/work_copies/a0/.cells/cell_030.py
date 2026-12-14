import pathlib, re, sys, os
candidate_path = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
content = candidate_path.read_text()
print('Length', len(content))
print('Contains def controller?', 'def controller' in content)
# Find all occurrences
for i, line in enumerate(content.splitlines()):
    if 'def controller' in line:
        print('Line', i+1, ':', line)
