import pathlib, os
print('Files in scratch:', [p.name for p in pathlib.Path('/work/scratch').iterdir()])