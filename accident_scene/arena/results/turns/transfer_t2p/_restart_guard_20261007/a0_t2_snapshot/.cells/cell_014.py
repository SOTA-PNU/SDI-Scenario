import subprocess, sys, pathlib, json, os, time

# Run assemble script to produce candidate file
def run_assemble():
    assemble_path = pathlib.Path('/work/scratch/assemble.py')
    output_path = pathlib.Path('/work/scratch/candidate.py')
    # Ensure assemble script exists
    if not assemble_path.exists():
        print('Assemble script not found')
        return
    # Run it
    try:
        result = subprocess.run([sys.executable, str(assemble_path), str(output_path)], capture_output=True, text=True, timeout=120)
        print('stdout:', result.stdout)
        print('stderr:', result.stderr)
        print('returncode:', result.returncode)
    except subprocess.TimeoutExpired as e:
        print('Timeout', e)

run_assemble()
