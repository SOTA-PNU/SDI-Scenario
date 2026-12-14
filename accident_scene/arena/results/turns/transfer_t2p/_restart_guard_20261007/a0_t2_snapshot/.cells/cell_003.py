import pathlib, hashlib, json, sys, os
p = pathlib.Path('/work/base_carter_run.py')
text = p.read_text()
lines = text.splitlines()
print('Line count:', len(lines))
# Count non-ascii characters
non_ascii = sum(1 for c in text if ord(c) > 127)
print('Non-ASCII count:', non_ascii)
# Compute SHA256
sha = hashlib.sha256(text.encode('utf-8')).hexdigest()
print('SHA256 prefix 12:', sha[:12])
# Print first 200 characters for sanity
print('First 200 chars:', text[:200])
