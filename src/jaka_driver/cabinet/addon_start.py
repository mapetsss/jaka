#!/usr/bin/env python
"""Replace the launcher with the service; OFF signals reach the C++ process."""
import os

if __name__ == '__main__':
    root = os.path.dirname(os.path.realpath(__file__))
    os.chdir(root)
    os.execv(os.path.join(root, 'jaka_cabinet_executor'), [
        'jaka_cabinet_executor', os.path.join(root, 'profiles.json'),
        '127.0.0.1', '39001', os.path.join(root, 'logs'),
    ])
