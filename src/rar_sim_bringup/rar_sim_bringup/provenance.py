"""Source identity for experiments on uncommitted code: Git HEAD plus a fingerprint of the working tree.

The fingerprint is the SHA-256 over (relative path, SHA-256 of content) of every file under `src/` (tracked or not,
excluding caches), so two runs with the same fingerprint used the same sources even when nothing is committed.
"""

import hashlib
import os
import subprocess

_SKIP_DIRS = {'__pycache__', '.pytest_cache'}


def repo_root():
    here = os.path.dirname(os.path.realpath(__file__))
    out = subprocess.run(['git', '-C', here, 'rev-parse', '--show-toplevel'], capture_output=True, text=True)
    return out.stdout.strip() or None


def _file_sha(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 16), b''):
            h.update(chunk)
    return h.hexdigest()


def tree_fingerprint(root, sub='src'):
    h = hashlib.sha256()
    n = 0
    base = os.path.join(root, sub)
    for d, dirs, files in os.walk(base):
        dirs[:] = sorted(x for x in dirs if x not in _SKIP_DIRS)
        for name in sorted(files):
            if name.endswith('.pyc'):
                continue
            p = os.path.join(d, name)
            h.update(os.path.relpath(p, root).encode() + b'\0' + _file_sha(p).encode() + b'\n')
            n += 1
    return h.hexdigest(), n


def source_identity():
    root = repo_root()
    if root is None:
        return {'git_head': None, 'error': 'not a git checkout'}
    head = subprocess.run(['git', '-C', root, 'rev-parse', 'HEAD'], capture_output=True, text=True).stdout.strip()
    dirty = subprocess.run(['git', '-C', root, 'status', '--porcelain'], capture_output=True, text=True).stdout
    fp, n = tree_fingerprint(root)
    ident = {'git_head': head, 'dirty': bool(dirty.strip()), 'src_fingerprint': fp, 'src_files': n}
    try:
        from ament_index_python.packages import get_package_prefix
        so = os.path.join(get_package_prefix('rar_gz_watchdog'), 'lib', 'librar_cmd_vel_watchdog.so')
        ident['watchdog_plugin_sha256'] = _file_sha(os.path.realpath(so))
    except Exception as e:  # noqa: BLE001 - recorded, not fatal
        ident['watchdog_plugin_sha256'] = 'unavailable: %r' % e
    return ident
