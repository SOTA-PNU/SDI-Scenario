import pathlib, textwrap, os, json, sys

# Rewrite assemble.py with correct newline handling
assemble_path = pathlib.Path('/work/scratch/assemble.py')
new_content = textwrap.dedent('''
import sys
import pathlib
import hashlib
import ast
import subprocess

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
    # Markers (including the exact start marker line prefix)
    start_marker = b'# [EDIT REGION]'
    end_marker = b'# ========================= [END EDIT REGION]'
    # Find start and end marker positions
    start_idx = base_bytes.find(start_marker)
    if start_idx == -1:
        raise RuntimeError('Start marker not found')
    # Find the end of the start line (including newline)
    start_line_end = base_bytes.find(b'\n', start_idx) + 1
    end_idx = base_bytes.find(end_marker)
    if end_idx == -1:
        raise RuntimeError('End marker not found')
    # Find the start of the end line (including newline before it)
    end_line_start = base_bytes.rfind(b'\n', 0, end_idx) + 1
    # Build new file bytes: keep everything before start line end, insert region, then keep after end line start
    new_bytes = base_bytes[:start_line_end] + region_bytes + base_bytes[end_line_start:]
    # Write to output
    output_path.write_bytes(new_bytes)
    # --- Static checks ---
    # 1. Exactly one start and end marker in the original base
    if base_bytes.count(start_marker) != 1 or base_bytes.count(end_marker) != 1:
        raise RuntimeError('Marker count mismatch')
    # 2. Verify unchanged parts match base
    if new_bytes[:start_line_end] != base_bytes[:start_line_end]:
        raise RuntimeError('Start part mismatch')
    if new_bytes[-(len(base_bytes) - end_line_start):] != base_bytes[end_line_start:]:
        raise RuntimeError('End part mismatch')
    # 3. Compile the assembled file
    compile(new_bytes, '<assembled>', 'exec')
    # 4. Parse region AST and enforce no imports
    region_ast = ast.parse(region_bytes)
    for node in ast.walk(region_ast):
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            raise RuntimeError('Import statements not allowed in edit region')
    # 5. Prohibited names
    prohibited = {'random', 'time', 'open', 'thread', 'os', 'sys', 'eval', 'exec', '__import__'}
    for node in ast.walk(region_ast):
        if isinstance(node, ast.Name) and node.id in prohibited:
            raise RuntimeError(f'Prohibited name {node.id} used')
    # 6. Ensure controller function exists
    has_controller = any(isinstance(node, ast.FunctionDef) and node.name == 'controller' for node in region_ast.body)
    if not has_controller:
        raise RuntimeError('controller function not found in edit region')
    # Success marker
    print('Assembly and static checks passed')

if __name__ == '__main__':
    main()
''')
assemble_path.write_text(new_content)
print('assemble.py rewritten')
