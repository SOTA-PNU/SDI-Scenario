import pathlib, json, hashlib, ast, difflib, sys

# Paths
log_path = pathlib.Path('/work/scratch/test_log.txt')
final_path = pathlib.Path('/work/scratch/final_check.txt')
candidate_path = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
base_path = pathlib.Path('/work/base_carter_run.py')

# Gather modification times
for p in [log_path, final_path, candidate_path]:
    if p.exists():
        print(p, 'mtime:', p.stat().st_mtime, 'size:', p.stat().st_size)
    else:
        print(p, 'does not exist')

# Read final_check content
if final_path.exists():
    print('--- final_check content ---')
    print(final_path.read_text()[:500])

# Read test_log content
if log_path.exists():
    print('--- test_log content ---')
    print(log_path.read_text()[:500])

# Verify candidate file integrity
if candidate_path.exists():
    # Compute sha256 prefix
    import hashlib
    sha = hashlib.sha256(candidate_path.read_bytes()).hexdigest()[:12]
    print('Candidate SHA256 prefix:', sha)
    # Verify markers
    text = candidate_path.read_text()
    start = '# [EDIT REGION]'
    end = '# ========================= [END EDIT REGION]'
    cnt_start = text.count(start)
    cnt_end = text.count(end)
    print('Marker counts - start:', cnt_start, 'end:', cnt_end)
    # Ensure before start and after end unchanged vs base
    base_text = base_path.read_text()
    start_idx = base_text.find(start)
    end_idx = base_text.find(end)
    assert start_idx != -1 and end_idx != -1
    # bytes before start
    assert base_path.read_bytes()[:start_idx] == candidate_path.read_bytes()[:start_idx]
    # bytes after end marker
    after_end_idx = end_idx + len(end)
    assert base_path.read_bytes()[after_end_idx:] == candidate_path.read_bytes()[after_end_idx:]
    print('Prefix/suffix unchanged: OK')
    # compile candidate
    compile(text, str(candidate_path), 'exec')
    print('Compilation: OK')
    # AST import check
    tree = ast.parse(text)
    for node in ast.walk(tree):
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            for alias in node.names:
                if alias.name != 'math':
                    raise RuntimeError('Forbidden import: ' + alias.name)
    print('Import check: OK')
    # forbidden names
    forbidden = {'random','time','open','thread','os','sys','eval','exec','__import__'}
    for node in ast.walk(tree):
        if isinstance(node, ast.Name) and node.id in forbidden:
            raise RuntimeError('Forbidden name used: ' + node.id)
    print('Forbidden names: OK')
    # diff lines
    base_lines = base_text.splitlines(keepends=True)
    cand_lines = text.splitlines(keepends=True)
    diff = list(difflib.unified_diff(base_lines, cand_lines, fromfile='base', tofile='candidate'))
    changed = [l for l in diff if l.startswith('+') and not l.startswith('+++')]
    print('Changed lines count:', len(changed))
    # Write final_check summary
    summary = {
        'candidate_sha': sha,
        'marker_counts': {'start': cnt_start, 'end': cnt_end},
        'changed_lines': len(changed),
        'verdict': 'pass'
    }
    final_path.write_text('Final check summary:\n' + json.dumps(summary, indent=2))
    print('Final check written')
else:
    print('Candidate file missing')
