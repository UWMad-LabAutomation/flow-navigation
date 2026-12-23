#!/usr/bin/env python3
# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.

"""Fetch the rolling-mill URDF and its assets into the local simulation package."""

import hashlib
import io
import json
from pathlib import Path
import subprocess
import tarfile
from tempfile import TemporaryDirectory

REPO = 'repos/UWMad-LabAutomation/lab-twin'
REVISION = '4e20b73ce0adc690e4419d728e9b3e34053fc6c9'
PREVIOUS_REVISION = '2ab0d5c2b5cf89a2654a287fc14be7c97a198efb'
PREFIX = 'scenes/rolling_mill/urdf/'
DEST = Path(__file__).resolve().parents[1] / 'worlds/lab_twin'


def github(endpoint):
    """Only read the pinned revision through the authenticated GitHub CLI."""
    return subprocess.check_output(['gh', 'api', '--method', 'GET', f'{REPO}/{endpoint}'])


def blob_id(data):
    """Return Git's content identifier for a file."""
    return hashlib.sha1(f'blob {len(data)}\0'.encode() + data).hexdigest()


def scene_files(revision):
    """Return the expected Git blob IDs for the rolling-mill scene only."""
    tree = json.loads(github(f'git/trees/{revision}?recursive=1'))
    files = {item['path']: item['sha'] for item in tree['tree']
             if item['type'] == 'blob' and item['path'].startswith(PREFIX)}
    if tree.get('truncated') or PREFIX + 'stanat_ta315_2hi.urdf' not in files:
        raise ValueError('Incomplete lab-twin tree')
    return files


def local_id(target):
    """Reject path escapes and symlinks before reading or replacing an asset."""
    if not target.is_relative_to(DEST) or target.resolve() != target:
        raise ValueError(f'Unexpected asset path {target}')
    return blob_id(target.read_bytes()) if target.exists() else None


def refresh(files, pending):
    """Verify the entire download before replacing any previous scene files."""
    archive = github(f'tarball/{REVISION}')
    DEST.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=DEST) as folder:
        staged = {}
        with tarfile.open(fileobj=io.BytesIO(archive), mode='r:gz') as tar:
            for member in tar:
                name = member.name.partition('/')[2]
                if member.isfile() and name in pending and name not in staged:
                    data = tar.extractfile(member).read()
                    if blob_id(data) != files[name]:
                        raise ValueError(f'Unexpected content for {name}')
                    staged[name] = Path(folder) / str(len(staged))
                    staged[name].write_bytes(data)
        if len(staged) != len(pending):
            raise ValueError(f'Missing {len(pending) - len(staged)} lab assets')
        for name, (target, original) in pending.items():
            if local_id(target) != original:
                raise ValueError(f'Local asset changed during download: {target}')
            target.parent.mkdir(parents=True, exist_ok=True)
            staged[name].replace(target)


def main():
    """Install missing assets and upgrade only unchanged copies of the previous pin."""
    files = scene_files(REVISION)
    previous = None
    pending = {}
    for name, digest in files.items():
        target = DEST / name.removeprefix(PREFIX)
        current = local_id(target)
        if current == digest:
            continue
        if current is not None:
            if previous is None:
                previous = scene_files(PREVIOUS_REVISION)
            if current != previous.get(name):
                raise ValueError(f'Local asset differs from both pinned sources: {target}')
        pending[name] = target, current
    if pending:
        refresh(files, pending)
    print(f'Verified {len(files)} files from {REVISION} in {DEST} ({len(pending)} updated)')


if __name__ == '__main__':
    main()
