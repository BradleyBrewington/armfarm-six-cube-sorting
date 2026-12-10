"""Speak a brief actionable handoff through Emma's station speakers."""
import argparse
import getpass
import json
import os
import subprocess
import tempfile
import time
import wave
from pathlib import Path
import numpy as np
from eleven_speech import synthesize, spoken_text
from metal_motion_audio import MotionAudio

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--configure', action='store_true',
                    help='save the API key privately on the station')
parser.add_argument('text', nargs='*')
args = parser.parse_args()
root = Path.home()/'metal-audio'
credential = Path.home()/'.config/metal-station/elevenlabs-key'
if args.configure:
    key = getpass.getpass('ElevenLabs API key (hidden): ').strip()
    if not key or any(char.isspace() for char in key):
        raise SystemExit('Key must be nonempty and contain no whitespace')
    credential.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    fd, temporary = tempfile.mkstemp(dir=credential.parent)
    try:
        with os.fdopen(fd,'w') as stream:
            stream.write(key)
        os.replace(temporary,credential)
    finally:
        Path(temporary).unlink(missing_ok=True)
    print('Station credential saved privately.')
if not args.text:
    if args.configure:
        raise SystemExit(0)
    parser.error('Provide a short announcement')
text = ' '.join(args.text)
if spoken_text(text) != text:
    raise SystemExit('Use at most 100 characters and 17 words so the full action is spoken')
os.environ['ELEVENLABS_VOICE_ID'] = 'zzJlMViKmjtt6LEBZNOX'
if not os.environ.get('ELEVENLABS_API_KEY') and credential.is_file():
    if credential.stat().st_mode & 0o077:
        raise SystemExit('Credential permissions must be 600')
    os.environ['ELEVENLABS_API_KEY'] = credential.read_text().strip()
try:
    clip = synthesize(text,cache=root/'speech-cache')
except Exception as exc:
    raise SystemExit('Speech generation unavailable: '+str(exc)) from None
audio = MotionAudio()
if not audio.available:
    raise SystemExit('Station analog audio output unavailable')
with tempfile.TemporaryDirectory() as folder:
    output = Path(folder)/'emma.wav'
    with wave.open(str(clip),'rb') as source:
        if source.getnchannels()!=1 or source.getsampwidth()!=2:
            raise SystemExit('Expected mono 16-bit speech')
        rate=source.getframerate()
        samples=np.frombuffer(source.readframes(source.getnframes()),dtype='<i2')
    boosted=.89*np.tanh(2.8*(samples.astype(float)/32768))
    stereo=np.repeat(np.rint(boosted*32767).astype('<i2'),2)
    with wave.open(str(output),'wb') as target:
        target.setparams((2,2,rate,0,'NONE','not compressed'))
        target.writeframes(stereo.tobytes())
    subprocess.run([str(audio.player),'-q','-D',audio.device,str(output)],
                   check=True,timeout=12)
log = Path.home()/'.local/state/armfarm/emma-speech.jsonl'
log.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
record = json.dumps({'time': time.time(), 'text': text,
                     'source': os.environ.get('EMMA_SPEECH_SOURCE', 'station')}) + '\n'
fd = os.open(log, os.O_WRONLY | os.O_APPEND | os.O_CREAT, 0o600)
try:
    os.write(fd, record.encode())
    os.fsync(fd)
finally:
    os.close(fd)
print('Emma spoke the handoff.')
