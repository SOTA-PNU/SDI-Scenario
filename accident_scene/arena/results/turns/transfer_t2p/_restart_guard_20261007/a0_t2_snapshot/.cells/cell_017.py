import os, pathlib, textwrap, json, sys

# Rewrite assemble.py with proper newline handling
assemble_path = pathlib.Path('/work/scratch/assemble.py')
new_code = '''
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
    # Read files as text
    base_text = base_path.read_text(encoding='utf-8')
    region_text = region_path.read_text(encoding='utf-8')
    # Split into lines preserving line endings
    base_lines = base_text.splitlines(keepends=True)
    # Find marker line indices
    start_marker = '# [EDIT REGION]'
    end_marker = '# ========================= [END EDIT REGION]'
    start_idx = None
    end_idx = None
    for i, line in enumerate(base_lines):
        if line.lstrip().startswith(start_marker):
            start_idx = i
        if line.lstrip().startswith(end_marker):
            end_idx = i
    if start_idx is None or end_idx is None:
        raise RuntimeError('Marker not found')
    # Ensure exactly one occurrence each
    if base_lines.count(base_lines[start_idx]) != 1 or base_lines.count(base_lines[end_idx]) != 1:
        raise RuntimeError('Marker count mismatch')
    # Build new file lines: up to and including start marker line, then region_text, then from end marker line onward
    # Ensure region_text ends with a newline
    if not region_text.endswith('\n'):
        region_text += '\n'
    new_lines = []
    # Include lines up to start marker line inclusive
    new_lines.extend(base_lines[:start_idx+1])
    # Insert region code (as is, no extra indentation)
    new_lines.append(region_text)
    # Include lines from end marker line onward (including end marker)
    new_lines.extend(base_lines[end_idx:])
    # Write to output
    output_path.write_text(''.join(new_lines), encoding='utf-8')
    # Perform static checks
    # 1. Ensure exactly one start and end marker in the assembled file
    assembled_text = output_path.read_text(encoding='utf-8')
    if assembled_text.count(start_marker) != 1 or assembled_text.count(end_marker) != 1:
        raise RuntimeError('Marker count mismatch after assembly')
    # 2. Compile the assembled file
    compile(assembled_text, '<assembled>', 'exec')
    # 3. Parse region block AST and check imports and prohibited names
    region_ast = ast.parse(region_text)
    for node in ast.walk(region_ast):
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            raise RuntimeError('Import statements not allowed in edit region')
    prohibited = {'random', 'time', 'open', 'thread', 'os', 'sys', 'eval', 'exec', '__import__'}
    for node in ast.walk(region_ast):
        if isinstance(node, ast.Name) and node.id in prohibited:
            raise RuntimeError(f'Prohibited name {node.id} used')
    # 4. Ensure controller function exists
    has_controller = any(isinstance(node, ast.FunctionDef) and node.name == 'controller' for node in region_ast.body)
    if not has_controller:
        raise RuntimeError('controller function not found in edit region')
    # Write success marker
    print('Assembly and static checks passed')

if __name__ == '__main__':
    main()
''' 
# Write the new assemble script
assemble_path.write_text(new_code, encoding='utf-8')
print('assemble.py rewritten')
