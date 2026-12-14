import pathlib, json, hashlib, os, sys, textwrap, re, datetime, subprocess, shlex, time, math, inspect, builtins

# Let's list the .cells directory to see the cell files
import os, json, pathlib
cells_dir = pathlib.Path('/work/.cells')
print('Cells dir exists:', cells_dir.exists())
if cells_dir.exists():
    files = sorted(cells_dir.iterdir())
    print('Cell files:', [f.name for f in files])
    # Print content of cell 1 if exists
    cell1 = cells_dir / '1.py'
    if cell1.exists():
        print('--- Cell 1 content start ---')
        print(cell1.read_text()[:2000])
        print('--- Cell 1 content end ---')
    else:
        print('Cell 1 not found')
