"""Advisory motion sounds; the start cue completes before motor commands."""

import os
import subprocess
from pathlib import Path


def analog_card():
    try:
        for line in Path('/proc/asound/pcm').read_text().splitlines():
            if 'Analog' in line and 'playback' in line:
                return int(line.split('-', 1)[0])
    except (OSError, ValueError):
        pass
    return None


class MotionAudio:
    def __init__(self, root=None, player=None, device=None, *, announce_motion=True):
        self.root = Path(root or Path.home() / 'metal-audio' / 'cues')
        self.player = Path(player or Path.home() / 'metal-audio' / 'bin' / 'aplay')
        card = analog_card()
        self.device = device or os.environ.get('METAL_AUDIO_DEVICE',
                                               f'plughw:{card},0' if card is not None else 'default')
        self.active = False
        self.announce_motion = announce_motion
        self.process = None
        self.available = (self.player.is_file() and card is not None and
                          os.access(f'/dev/snd/pcmC{card}D0p', os.R_OK | os.W_OK))

    def _play(self, name, wait=False, voice_override=None):
        if not self.available:
            return
        path = self.root / (name + '.wav')
        if name in ('current_over_rated', 'current_timeout_soon', 'temperature_high'):
            path = self.root.parent / 'voice' / (name + '.wav')
            if not path.is_file():
                return
        try:
            if self.process is not None and self.process.poll() is None:
                self.process.terminate()
                self.process.wait(timeout=1)
            command = [str(self.player), '-q', '-D', self.device, str(path)]
            voice = voice_override or {'motion_started': getattr(self, 'start_voice', 'move'),
                                       'motion_success': 'done', 'motion_fault': 'fault'}.get(name)
            if voice:
                spoken = self.root.parent / 'voice' / (voice + '.wav')
                if spoken.is_file():
                    command.append(str(spoken))
            if wait:
                result = subprocess.run(command, stdin=subprocess.DEVNULL,
                                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                        timeout=12 if spoken.is_file() else 1.5)
                if result.returncode:
                    print(f'Audio cue {name} failed ({result.returncode}).', flush=True)
                return
            self.process = subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL, start_new_session=True)
        except (OSError, subprocess.TimeoutExpired) as exc:
            print(f'Audio cue unavailable: {exc}', flush=True)

    def begin(self):
        if not self.active:
            self.active = True
            if self.announce_motion:
                self._play('motion_started', wait=True)

    def finish(self, success=True):
        if self.active:
            self.active = False
            if self.announce_motion:
                self._play('motion_success' if success else 'motion_fault')

    def fault(self, voice=None):
        self.active = False
        self._play('motion_fault', voice_override=voice)

    def warn(self, name):
        self._play(name)
