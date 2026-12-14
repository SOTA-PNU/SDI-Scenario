import pathlib, sys, re, json, hashlib, textwrap, os
path = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
content = path.read_text()
print('def controller' in content)
print(content[:500])
