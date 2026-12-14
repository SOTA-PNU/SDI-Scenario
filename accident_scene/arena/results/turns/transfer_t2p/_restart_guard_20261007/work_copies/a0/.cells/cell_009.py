import pathlib, hashlib, json, sys, os
p = pathlib.Path('/work/base_carter_run.py')
content = p.read_text()
print('File length', len(content))
print('First 200 chars:', content[:200])
print('Last 200 chars:', content[-200:])
# Find markers
start_marker = '# [EDIT REGION] mission controller - modify ONLY this block'
end_marker = '# ========================= [END EDIT REGION] ==============================='
start_idx = content.find(start_marker)
end_idx = content.find(end_marker)
print('Start idx', start_idx)
print('End idx', end_idx)
print('Snippet around start:')
print(content[start_idx-100:start_idx+200])
print('Snippet around end:')
print(content[end_idx-200:end_idx+200])
