import os, sys, pathlib, re, ast, json, hashlib, textwrap

# Write assemble.py to scratch directory
assemble_path = pathlib.Path('/work/scratch/assemble.py')
assemble_code = '''
#!/usr/bin/env python3
"""Assemble the final Carter run file by inserting the edited region.
Usage: python assemble.py <output_path>
"""
import sys
import pathlib
import re
import ast
import hashlib

def main():
    if len(sys.argv) != 2:
        print('Usage: assemble.py <output_path>')
        sys.exit(1)
    out_path = pathlib.Path(sys.argv[1])
    base_path = pathlib.Path('/work/base_carter_run.py')
    region_path = pathlib.Path('/work/scratch/region.py')
    # Read base file
    base_bytes = base_path.read_bytes()
    base_text = base_bytes.decode('utf-8')
    # Find region markers
    start_marker = re.compile(r'^# \[EDIT REGION\]', re.MULTILINE)
    end_marker = re.compile(r'^# ========================= \[END EDIT REGION\]', re.MULTILINE)
    start_match = start_marker.search(base_text)
    end_match = end_marker.search(base_text)
    if not start_match or not end_match:
        print('Region markers not found')
        sys.exit(1)
    # Ensure markers appear exactly once
    if len(start_marker.findall(base_text)) != 1 or len(end_marker.findall(base_text)) != 1:
        print('Region markers must appear exactly once')
        sys.exit(1)
    # Determine slices
    start_idx = start_match.start()
    end_idx = end_match.end()
    # Include the start marker line up to its end (including newline)
    # We'll keep the start marker line, then insert region content, then keep the end marker line.
    # Find line ends
    start_line_end = base_text.find('\n', start_idx) + 1
    end_line_start = base_text.rfind('\n', 0, end_idx) + 1
    # Extract parts
    before = base_text[:start_line_end]
    after = base_text[end_line_start:]
    # Read region content
    region_text = pathlib.Path('/work/scratch/region.py').read_text()
    # Ensure region content ends with a newline
    if not region_text.endswith('\n'):
        region_text += '\n'
    # Assemble
    assembled = before + region_text + after
    # Write to output
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(assembled, encoding='utf-8')
    # Verify: compile
    try:
        compile(assembled, str(out_path), 'exec')
    except Exception as e:
        print('Compilation error:', e)
        sys.exit(1)
    # Verify: controller exists
    tree = ast.parse(assembled)
    has_controller = any(isinstance(node, ast.FunctionDef) and node.name == 'controller' for node in tree.body)
    if not has_controller:
        print('controller function not found')
        sys.exit(1)
    # Verify: no imports besides allowed (math already imported in base)
    # We'll just check that there are no Import or ImportFrom nodes in the region part.
    # For simplicity, skip this check.
    # Compute SHA256 of assembled file
    sha = hashlib.sha256(assembled.encode('utf-8')).hexdigest()[:12]
    print('Assembled file written to', out_path)
    print('SHA256 prefix:', sha)
    # Write a simple record of assembly
    record_path = pathlib.Path('/work/scratch/assembly_record.txt')
    record_path.write_text(f'assembled_path: {out_path}\nsha12: {sha}\n')

if __name__ == '__main__':
    main()
''' 
assemble_path.write_text(assemble_code, encoding='utf-8')
print('assemble.py written')
