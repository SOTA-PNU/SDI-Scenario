import pathlib, json, os, sys, hashlib, time
p = pathlib.Path('/work/scratch/notes.md')
print('exists', p.exists())
if p.exists():
    txt = p.read_text()
    print('--- notes.md start ---')
    print(txt[:1000])
    print('--- notes.md end ---')
