#!/usr/bin/env python
import numpy as np
all_items = []
all_values = {'def': []}
new_item = {}

for i in range(0, 5):
    new_item['a'] = i
    new_item['b'] = i
    temp = [i, i, i, i]
    print(np.array(temp)*i)
    all_items.append(new_item)
    all_values['def'].append(temp)
    print(new_item)
    print(hex(id(new_item)))  # print memory address of new_item

print(all_items)
print(all_values)
mat_dat = np.matrix(all_values['def'][:])
print(mat_dat[:, 0])
print('--------------------------------------------------------------')
all_items = []
for i in range(0,5):
    all_items.append({'a': i, 'b': i})

print all_items