import pathlib, sys, hashlib, ast, time, os
candidate_path = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
text = candidate_path.read_text()
# Find the controller definition
idx = text.find('def controller')
print('Index of controller:', idx)
print('Snippet:')
print(text[idx:idx+400])