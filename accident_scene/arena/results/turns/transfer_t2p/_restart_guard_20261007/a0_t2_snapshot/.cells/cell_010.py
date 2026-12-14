import os, sys, pathlib, hashlib, ast, re, json, textwrap

# Create assemble script in scratch/assemble.py
script_path = pathlib.Path('/work/scratch/assemble.py')
script_content = '''
import sys
import pathlib
import hashlib
import ast

def main():
    if len(sys.argv) != 2:
        print('Usage: assemble.py <output_path>')
        sys.exit(1)
    output_path = pathlib.Path(sys.argv[1])
    base_path = pathlib.Path('/work/base_carter_run.py')
    region_path = pathlib.Path('/work/scratch/region.py')
    # Read files as bytes
    base_bytes = base_path.read_bytes()
    region_bytes = region_path.read_bytes()
    # Find start and end marker lines (including newline)
    start_marker = b'# [EDIT REGION]'
    end_marker = b'# ========================= [END EDIT REGION]'
    # Find positions of markers
    start_idx = base_bytes.find(start_marker)
    if start_idx == -1:
        raise RuntimeError('Start marker not found')
    # Find end of start line (including newline)
    start_line_end = base_bytes.find(b'\n', start_idx) + 1
    end_idx = base_bytes.find(end_marker)
    if end_idx == -1:
        raise RuntimeError('End marker not found')
    # Find start of end line (including newline before it)
    end_line_start = base_bytes.rfind(b'\n', 0, end_idx) + 1
    # The region to replace is between start_line_end and end_line_start
    new_bytes = base_bytes[:start_line_end] + region_bytes + base_bytes[end_line_start:]
    # Write to output
    output_path.write_bytes(new_bytes)
    # Perform static checks
    # 1. Ensure exactly one start and end marker
    if base_bytes.count(start_marker) != 1 or base_bytes.count(end_marker) != 1:
        raise RuntimeError('Marker count mismatch')
    # 2. Verify unchanged parts match base
    if new_bytes[:start_line_end] != base_bytes[:start_line_end]:
        raise RuntimeError('Start part mismatch')
    if new_bytes[-(len(base_bytes) - end_line_start):] != base_bytes[end_line_start:]:
        raise RuntimeError('End part mismatch')
    # 3. Compile
    compile(new_bytes, '<assembled>', 'exec')
    # 4. AST parse region block and check imports
    region_ast = ast.parse(region_bytes)
    for node in ast.walk(region_ast):
        if isinstance(node, ast.Import) or isinstance(node, ast.ImportFrom):
            raise RuntimeError('Import statements not allowed in edit region')
    # 5. Check prohibited names
    prohibited = {'random', 'time', 'open', 'thread', 'os', 'sys', 'eval', 'exec', '__import__'}
    for node in ast.walk(region_ast):
        if isinstance(node, ast.Name) and node.id in prohibited:
            raise RuntimeError(f'Prohibited name {node.id} used')
    # 6. Ensure controller function exists
    has_controller = any(isinstance(node, ast.FunctionDef) and node.name == 'controller' for node in region_ast.body)
    if not has_controller:
        raise RuntimeError('controller function not found in edit region')
    # Write success marker
    print('Assembly and static checks passed')

if __name__ == '__main__':
    main()
'''
script_path.write_text(script_content)
print('Assemble script written')
