import pathlib, json, sys, os
p = pathlib.Path('/work/scratch/notes.md')
print(p.read_text())