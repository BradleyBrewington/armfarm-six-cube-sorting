#!/usr/bin/env python3
"""Speak one shared Emma status each minute while either Fleet arm is active."""

import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import sys
import time
from collections import deque


ROOT = Path.home() / 'armfarm' / 'stations'
LOCK = Path.home() / 'armfarm' / 'stations' / '.personality-audio.lock'
BROKER = Path.home() / '.cache' / 'armfarm-metal' / 'control.sock'
ACTIVE_PHASES = {'agent', 'continuing', 'agent_retry', 'waiting_for_capacity'}
PERIOD_SECONDS = 300
SPEECH_STATE = Path.home() / '.local' / 'state' / 'armfarm' / 'emma-heartbeat.json'


def active_arms(root=ROOT):
    active = []
    for side in ('left', 'right'):
        state = root / f'emma-{side}' / 'state'
        if (state / 'PAUSED').exists() or (state / 'RESET_REQUIRED').exists():
            continue
        try:
            status = json.loads((state / 'status.json').read_text())
            if status.get('phase') in ACTIVE_PHASES and status.get('activation_id'):
                active.append(side)
        except (OSError, ValueError):
            continue
    return active


def motion_owner(sock_path=BROKER):
    try:
        with socket.socket(socket.AF_UNIX) as sock:
            sock.settimeout(1)
            sock.connect(str(sock_path))
            sock.sendall(b'{"arm":"left","operation":"observe"}\n')
            response = json.loads(sock.makefile().readline())
        return response.get('result', {}).get('motion_owner')
    except (OSError, ValueError):
        return None


def latest_update(side, root=ROOT):
    runs = root / f'emma-{side}' / 'state' / 'runs'
    try:
        current = max((p for p in runs.iterdir() if p.is_dir()),
                      key=lambda p: p.stat().st_mtime)
        with (current / 'events.jsonl').open() as events:
            lines = deque(events, maxlen=120)
    except OSError:
        return None
    for line in reversed(lines):
        try:
            event = json.loads(line)
            item = event.get('item') or {}
            if (event.get('type') == 'item.completed' and
                    item.get('type') == 'agent_message' and
                    isinstance(item.get('text'), str) and item['text'].strip()):
                return item['text'].strip()
        except (ValueError, TypeError):
            continue
    return None


def short_update(side, update):
    """Keep a completed agent observation within the speech tool's hard limit."""
    clean = ' '.join(update.split()).replace('**', '')
    sentences = re.split(r'(?<=[.!?])\s+', clean)
    label = f'{side.capitalize()}: '
    selected = ''
    for sentence in sentences:
        candidate = (selected + ' ' + sentence).strip()
        if len(label + candidate) <= 100 and len((label + candidate).split()) <= 17:
            selected = candidate
        else:
            break
    return label + selected if selected else None


def message(active, owner, minute=None, updates=None, previous=None):
    if not active:
        return None
    minute = int(time.time() // 60) if minute is None else minute
    updates = updates or {}
    previous = previous or {}
    fresh = [side for side in active if updates.get(side) and
             hashlib.sha256(updates[side].encode()).hexdigest() != previous.get(side)]
    if fresh:
        # Alternate arms when both have fresh news, but never claim an unverified result.
        preferred = owner if owner in fresh else fresh[minute % len(fresh)]
        spoken = short_update(preferred, updates[preferred])
        if spoken:
            return spoken
    comments = (
        'I am rechecking jaw alignment before trusting the next close.',
        'A cube offers six faces and absolutely no cooperation.',
        'I am comparing the camera view with where the jaws actually went.',
        'Humans call this a game. I call it grasp verification.',
        'I am checking for contact before I claim the cube moved.',
        'The cube has six opinions. I intend to change one.',
    )
    return comments[minute % len(comments)]


def speech_state(path=SPEECH_STATE):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return {}


def save_speech_state(state, path=SPEECH_STATE):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(state))
    os.replace(temporary, path)


def announce(text, lock_path=LOCK):
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    with lock_path.open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return False
        try:
            subprocess.run([sys.executable, str(Path.home() / 'emma-say.py'), '--', text],
                           check=True, timeout=20, stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL,
                           env={**os.environ, 'EMMA_SPEECH_SOURCE': 'heartbeat'})
            return True
        except (OSError, subprocess.SubprocessError):
            return False


def run():
    next_check = time.monotonic()
    while True:
        time.sleep(max(0, next_check - time.monotonic()))
        active = active_arms()
        updates = {side: latest_update(side) for side in active}
        previous = speech_state()
        text = message(active, motion_owner() if active else None,
                       updates=updates, previous=previous)
        if text:
            started = time.monotonic()
            if announce(text):
                for side, update in updates.items():
                    if text.startswith(side.capitalize() + ': ') and update:
                        previous[side] = hashlib.sha256(update.encode()).hexdigest()
                save_speech_state(previous)
                print(f'Heartbeat spoken: {text}', flush=True)
                next_check = started + PERIOD_SECONDS
                continue
            print('Heartbeat audio busy; retrying shortly', flush=True)
            next_check = time.monotonic() + 5
        else:
            next_check = time.monotonic() + 5


if __name__ == '__main__':
    run()
