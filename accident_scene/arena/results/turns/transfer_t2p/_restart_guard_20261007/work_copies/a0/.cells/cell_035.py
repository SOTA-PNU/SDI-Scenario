import pathlib, sys, hashlib, textwrap
candidate_path = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
content = candidate_path.read_text()
print('File size:', len(content))
# Find controller definition
import re
match = re.search(r'def\s+controller\s*\(', content)
print('controller found?', bool(match))
if match:
    start = max(0, match.start() - 200)
    end = min(len(content), match.end() + 200)
    print(content[start:end])
else:
    # show first 500 chars
    print(content[:500])
