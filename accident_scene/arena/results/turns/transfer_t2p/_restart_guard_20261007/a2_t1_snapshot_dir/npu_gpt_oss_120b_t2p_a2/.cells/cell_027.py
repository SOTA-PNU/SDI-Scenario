import pathlib, hashlib, difflib, sys, re, json
BASE_PATH = pathlib.Path('/work/base_carter_run.py')
CAND_PATH = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
region_path = pathlib.Path('/work/scratch/region.py')
base_text = BASE_PATH.read_text()
cand_text = CAND_PATH.read_text()
# Find markers
start_marker = '# [EDIT REGION]'
end_marker = '# ========================= [END EDIT REGION]'
start_idx = base_text.find(start_marker)
end_idx = base_text.find(end_marker)
print('Start idx', start_idx, 'End idx', end_idx)
# Determine line boundaries in base
start_line_end = base_text.find('\n', start_idx) + 1
end_line_start = base_text.rfind('\n', 0, end_idx) + 1
print('Start line end', start_line_end, 'End line start', end_line_start)
# Build expected new text using region code
region_code = region_path.read_text()
expected_text = base_text[:start_line_end] + region_code + '\n' + base_text[end_line_start:]
# Compare lengths
print('Base length', len(base_text), 'Candidate length', len(cand_text), 'Expected length', len(expected_text))
# Show diff snippet around where they differ
import itertools
for i, (a, b) in enumerate(itertools.zip_longest(cand_text, expected_text)):
    if a != b:
        print('First diff at pos', i)
        print('Candidate snippet', repr(cand_text[i:i+50]))
        print('Expected snippet', repr(expected_text[i:i+50]))
        break
# Check suffix after end marker
suffix_base = base_text[end_idx+len(end_marker):]
suffix_cand = cand_text[end_idx+len(end_marker):]
print('Suffix base repr start', repr(suffix_base[:50]))
print('Suffix cand repr start', repr(suffix_cand[:50]))
# Also print suffix lengths
print('Suffix lengths', len(suffix_base), len(suffix_cand))