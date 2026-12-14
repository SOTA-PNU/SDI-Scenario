import pathlib, json, sys, os, hashlib, ast, subprocess, textwrap, time, datetime, inspect, traceback, re, math

# List recent cells files
import os, glob
cells = sorted(glob.glob('/work/.cells/cell_*.py'))
print('Cells:', cells[-5:])
# Show content of cell_021.py
path = '/work/.cells/cell_021.py'
print('--- cell_021.py start ---')
print(open(path).read())
print('--- cell_021.py end ---')
