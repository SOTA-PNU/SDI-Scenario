import pathlib, hashlib, json, sys, os
p = pathlib.Path('base_carter_run.py')
text = p.read_text()
print('Base file length:', len(text))
print('First 200 chars:', text[:200])
# find markers
start_marker = '# [EDIT REGION]'
end_marker = '# ========================= [END EDIT REGION]'
start_idx = text.find(start_marker)
end_idx = text.find(end_marker)
print('Start idx', start_idx, 'end idx', end_idx)
print('Start line snippet:', text[start_idx-100:start_idx+100])
print('End line snippet:', text[end_idx-100:end_idx+100])
