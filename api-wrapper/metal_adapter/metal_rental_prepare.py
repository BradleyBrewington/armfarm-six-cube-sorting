"""Private rental handoff proof metadata. Callers serialize with command admission."""
import os
from pathlib import Path

from metal_rental import atomic, read_json

OPERATION = '_rental_prepare'
PROTOCOL = 1
MAX_AGE_S = 5.
SAMPLE_MAX_AGE_S = .5


def proof_path(root, arm):
    if arm not in ('left', 'right'):
        raise ValueError('Unknown preparation side')
    return Path(root) / ('rental-prepared-' + arm + '.json')


def invalidate(root, arm, worker_pid=None):
    """Invalidate only this worker's proof, or any side proof for a new Stop.

    Metadata is ephemeral, never canonical ownership/history. Malformed proof
    already fails verification; never suppress a real Stop because it is bad.
    """
    path = proof_path(root, arm)
    try:
        if not path.exists() or path.is_symlink():
            return
        if worker_pid is not None and read_json(path).get('worker_pid') != worker_pid:
            return
        path.unlink()
        descriptor = os.open(path.parent, os.O_DIRECTORY)
        try: os.fsync(descriptor)
        finally: os.close(descriptor)
    except (OSError, ValueError, TypeError):
        pass


def save(root, arm, proof):
    atomic(proof_path(root, arm), proof)
