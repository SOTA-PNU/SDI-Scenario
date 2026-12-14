import pathlib, os, hashlib, ast, sys, time

# Let's read the candidate file and print around the controller definition
candidate_path = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
content = candidate_path.read_text()
lines = content.splitlines()
# Find line numbers where 'def controller' appears
indices = [i for i,l in enumerate(lines) if l.strip().startswith('def controller')]
print('Number of controller definitions:', len(indices))
for idx in indices:
    start = max(0, idx-3)
    end = min(len(lines), idx+10)
    print('\n--- Context around line', idx+1, '---')
    for i in range(start, end):
        print(f'{i+1:4d}: {lines[i]}')
