import pathlib, sys
p = pathlib.Path('/work/gpt_oss_120b_carter_run.py')
print('parents length', len(p.parents))
print('parents list', list(p.parents))
print('parents[0]', p.parents[0])
print('parents[1]', p.parents[1])
