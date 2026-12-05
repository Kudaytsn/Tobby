"""Piper text-to-speech with a phrase cache and a volume boost.

No ROS imports on purpose: tools/speak_test.py uses this file directly.

- Fixed phrases ("Stop. Obstacle ahead.") are made once and kept in memory
  and on disk, so they play instantly (Piper needs ~1.6 s on the Pi 5,
  mostly loading the voice).
- New text is streamed: audio starts playing while Piper is still working,
  and is cached afterwards so the next time is instant too.
- `gain` makes it louder with soft clipping (tanh): quiet parts get gain x
  louder, peaks are rounded off instead of cracking.
"""
import hashlib
import os
import shlex
import subprocess
import threading
import time
from collections import OrderedDict

import numpy as np


class Voice:

    def __init__(self, piper_bin, model, sample_rate=22050,
                 player_cmd='aplay -q -r {rate} -f S16_LE -t raw -',
                 gain=2.0, cache_dir='', cache_size=200, log=print):
        self.piper_bin = piper_bin
        self.model = model
        self.player_cmd = shlex.split(player_cmd.format(rate=sample_rate))
        self.gain = float(gain)
        self.cache_dir = os.path.expanduser(cache_dir) if cache_dir else ''
        self.cache_size = cache_size
        self.log = log

        self.cache = OrderedDict()          # text -> boosted raw audio (int16 LE mono)
        self.cache_lock = threading.Lock()
        self.proc_lock = threading.Lock()
        self.procs = []                     # processes of what is playing now
        self.stopping = threading.Event()
        if self.cache_dir:
            os.makedirs(self.cache_dir, exist_ok=True)

    # ------------------------------------------------------------ audio helpers
    def boost(self, raw: bytes) -> bytes:
        if self.gain == 1.0 or not raw:
            return raw
        x = np.frombuffer(raw, dtype='<i2').astype(np.float32) / 32768.0
        y = np.tanh(self.gain * x)
        return (y * 32767.0).astype('<i2').tobytes()

    def _piper(self):
        return subprocess.Popen([self.piper_bin, '--model', self.model, '--output-raw'],
                                stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                stderr=subprocess.DEVNULL)

    def synth(self, text: str) -> bytes:
        """Whole utterance at once (boosted). Used for preloading."""
        out, _ = self._piper().communicate(text.encode() + b'\n')
        return self.boost(out)

    # ------------------------------------------------------------ cache
    def _disk_path(self, text):
        key = f'{self.model}|{self.gain}|{text}'.encode()
        return os.path.join(self.cache_dir, hashlib.sha1(key).hexdigest() + '.raw')

    def cached(self, text):
        with self.cache_lock:
            audio = self.cache.get(text)
            if audio is not None:
                self.cache.move_to_end(text)
                return audio
        if self.cache_dir and os.path.exists(self._disk_path(text)):
            with open(self._disk_path(text), 'rb') as f:
                audio = f.read()
            self._remember(text, audio, write_disk=False)
            return audio
        return None

    def _remember(self, text, audio, write_disk=True):
        if not audio:
            return
        with self.cache_lock:
            self.cache[text] = audio
            self.cache.move_to_end(text)
            while len(self.cache) > self.cache_size:
                self.cache.popitem(last=False)
        if write_disk and self.cache_dir:
            tmp = self._disk_path(text) + '.tmp'
            with open(tmp, 'wb') as f:
                f.write(audio)
            os.replace(tmp, self._disk_path(text))

    def preload(self, phrases):
        """Make sure every phrase is cached. Returns how many had to be made."""
        made = 0
        for text in phrases:
            if self.cached(text) is None:
                self._remember(text, self.synth(text))
                made += 1
        return made

    # ------------------------------------------------------------ speaking
    def say(self, text: str) -> dict:
        """Speak and block until done (or stop()). Returns timing info."""
        self.stopping.clear()
        t0 = time.monotonic()
        info = {'source': 'cached', 'first_audio_s': None, 'total_s': None}
        player = subprocess.Popen(self.player_cmd, stdin=subprocess.PIPE,
                                  stderr=subprocess.DEVNULL)
        with self.proc_lock:
            self.procs = [player]
        try:
            audio = self.cached(text)
            if audio is not None:
                info['first_audio_s'] = time.monotonic() - t0
                for i in range(0, len(audio), 8192):
                    if self.stopping.is_set():
                        break
                    player.stdin.write(audio[i:i + 8192])
            else:
                info['source'] = 'live'
                piper = self._piper()
                with self.proc_lock:
                    self.procs.append(piper)
                piper.stdin.write(text.encode() + b'\n')
                piper.stdin.close()
                chunks, carry = [], b''
                while not self.stopping.is_set():
                    data = piper.stdout.read1(4096)
                    if not data:
                        break
                    data = carry + data
                    if len(data) % 2:              # keep whole 16-bit samples
                        data, carry = data[:-1], data[-1:]
                    else:
                        carry = b''
                    if info['first_audio_s'] is None:
                        info['first_audio_s'] = time.monotonic() - t0
                    loud = self.boost(data)
                    chunks.append(loud)
                    player.stdin.write(loud)
                piper.wait()
                if not self.stopping.is_set():
                    self._remember(text, b''.join(chunks))
            player.stdin.close()
            player.wait()
        except (BrokenPipeError, ValueError, OSError):
            pass  # stop() killed the processes
        finally:
            with self.proc_lock:
                self.procs = []
        info['total_s'] = time.monotonic() - t0
        return info

    def stop(self):
        """Cut off whatever is playing (used for urgent messages)."""
        self.stopping.set()
        with self.proc_lock:
            for p in self.procs:
                if p.poll() is None:
                    p.kill()
