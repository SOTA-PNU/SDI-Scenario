import os, json, pathlib, sys
cells_dir = pathlib.Path('/work/.cells')
print('Cell files:', sorted([p.name for p in cells_dir.iterdir()]))
