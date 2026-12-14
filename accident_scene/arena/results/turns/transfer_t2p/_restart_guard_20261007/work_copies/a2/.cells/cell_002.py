import pathlib, hashlib, sys, json, os
base_path = pathlib.Path('/work/base_carter_run.py')
content = base_path.read_text()
# line count
lines = content.splitlines()
line_count = len(lines)
# count non-ASCII characters
def count_non_ascii(s):
    return sum(1 for ch in s if ord(ch) > 127)
non_ascii_count = count_non_ascii(content)
# sha256 prefix
sha = hashlib.sha256(content.encode('utf-8')).hexdigest()[:12]
# python version and numpy version
import platform, numpy
py_ver = sys.version.split()[0]
np_ver = numpy.__version__
# folder listing
import os
folder_list = []
for root, dirs, files in os.walk('/work'):
    for f in files:
        folder_list.append(os.path.relpath(os.path.join(root, f), '/work'))
# output
print('Folder listing:', folder_list)
print('Python version:', py_ver)
print('NumPy version:', np_ver)
print('base_carter_run.py lines:', line_count)
print('Non-ASCII chars in base_carter_run.py:', non_ascii_count)
print('SHA256 prefix:', sha)
