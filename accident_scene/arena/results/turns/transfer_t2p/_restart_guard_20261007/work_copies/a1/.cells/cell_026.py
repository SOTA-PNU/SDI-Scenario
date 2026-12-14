import pathlib, json, sys, os

# list files in scratch
for p in pathlib.Path('/work/scratch').iterdir():
    print(p)
    if p.is_file():
        print('---', p.name, 'size', p.stat().st_size)
        print(p.read_text()[:500])
