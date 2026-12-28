#!/usr/bin/env python3
"""보행자 모델의 옷 색을 바꿔 다섯 벌을 만든다: make_people.py <meshes/actor 폴더>"""
import sys
D = sys.argv[1]; TOP, JEAN = '0.09837106 0.254824 0.07500499 1', '0.05706184 0.09248417 0.3508265 1'
C = [('0.62 0.10 0.08 1', '0.08 0.09 0.12 1'), ('0.08 0.18 0.42 1', '0.22 0.20 0.17 1'), ('0.75 0.74 0.70 1', '0.06 0.09 0.20 1'), ('0.09 0.09 0.10 1', '0.16 0.22 0.34 1'), ('0.80 0.52 0.08 1', '0.10 0.10 0.11 1')]
for n in ('walk', 'stand'):
    s = open(f'{D}/{n}.dae', encoding='utf-8').read()
    for i, (t, j) in enumerate(C): open(f'{D}/{n}_{i}.dae', 'w', encoding='utf-8').write(s.replace(TOP, t).replace(JEAN, j))
