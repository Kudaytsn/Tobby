"""Play raw mono 16-bit PCM from stdin, like `aplay -r RATE -f S16_LE -t raw -`.

Waveshare's ROS container has no aplay, so this talks to the sound system
directly through ctypes (no extra install):
  1. ALSA directly on the USB speaker (--device), if it is free;
  2. otherwise PulseAudio / PipeWire of the Pi (the container has its socket
     mounted), e.g. when the desktop's sound system holds the speaker.
ALSA comes first because after an autostart boot PipeWire may have NO real
output, only "Dummy Output": it then accepts the sound and plays it nowhere.

    piper ... --output-raw | python3 -m speaker.pcm_play --rate 22050
    python3 -m speaker.pcm_play --check     # short beep, reports which output works
"""
import argparse
import ctypes
import math
import os
import struct
import sys
import time

PULSE_SOCKETS = ['/run/user/1000/pulse/native']


class Pulse:
    def __init__(self, rate):
        if not os.environ.get('PULSE_SERVER'):
            for s in PULSE_SOCKETS:
                if os.path.exists(s):
                    os.environ['PULSE_SERVER'] = 'unix:' + s
                    break
        lib = ctypes.CDLL('libpulse-simple.so.0')

        class Spec(ctypes.Structure):
            _fields_ = [('format', ctypes.c_int), ('rate', ctypes.c_uint32),
                        ('channels', ctypes.c_uint8)]

        lib.pa_simple_new.restype = ctypes.c_void_p
        lib.pa_simple_write.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_size_t,
                                        ctypes.POINTER(ctypes.c_int)]
        lib.pa_simple_drain.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_int)]
        lib.pa_simple_free.argtypes = [ctypes.c_void_p]
        self.lib, self.err = lib, ctypes.c_int(0)
        spec = Spec(3, rate, 1)                     # 3 = PA_SAMPLE_S16LE
        self.s = lib.pa_simple_new(None, b'doggy', 1, None, b'speech',  # 1 = playback
                                   ctypes.byref(spec), None, None, ctypes.byref(self.err))
        if not self.s:
            raise OSError(f'PulseAudio connection failed (error {self.err.value})')
        self.name = 'PulseAudio/PipeWire ' + os.environ.get('PULSE_SERVER', '(default)')

    def write(self, buf):
        if self.lib.pa_simple_write(self.s, buf, len(buf), ctypes.byref(self.err)) < 0:
            raise OSError(f'PulseAudio write error {self.err.value}')

    def close(self):
        self.lib.pa_simple_drain(self.s, ctypes.byref(self.err))
        self.lib.pa_simple_free(self.s)


class Alsa:
    def __init__(self, rate, device):
        lib = ctypes.CDLL('libasound.so.2')
        lib.snd_pcm_writei.restype = ctypes.c_long
        lib.snd_pcm_writei.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_ulong]
        lib.snd_pcm_recover.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
        lib.snd_strerror.restype = ctypes.c_char_p
        self.lib, self.pcm = lib, ctypes.c_void_p()
        # NONBLOCK open: a busy speaker must fail at once, not wait forever. A player
        # that was just cut off may still be letting go of it: retry for 0.6 s.
        for _ in range(6):
            r = lib.snd_pcm_open(ctypes.byref(self.pcm), device.encode(), 0, 1)  # playback, NONBLOCK
            if r != -16:                                                        # -16 = EBUSY
                break
            time.sleep(0.1)
        if r < 0:
            raise OSError(f'ALSA {device}: {lib.snd_strerror(r).decode()}')
        lib.snd_pcm_nonblock(self.pcm, 0)                                       # writes: blocking again
        # S16_LE (2), interleaved (3), 1 channel, allow resampling, 0.3 s latency
        r = lib.snd_pcm_set_params(self.pcm, 2, 3, 1, rate, 1, 300000)
        if r < 0:
            raise OSError(f'ALSA params: {lib.snd_strerror(r).decode()}')
        self.name = 'ALSA ' + device

    def write(self, buf):
        frames = len(buf) // 2
        while frames > 0:
            n = self.lib.snd_pcm_writei(self.pcm, buf, frames)
            if n < 0:
                if self.lib.snd_pcm_recover(self.pcm, int(n), 1) < 0:
                    raise OSError('ALSA write error')
                continue
            buf, frames = buf[n * 2:], frames - n

    def close(self):
        self.lib.snd_pcm_drain(self.pcm)
        self.lib.snd_pcm_close(self.pcm)


def open_output(rate, backend, device):
    errors = []
    for name in (['alsa', 'pulse'] if backend == 'auto' else [backend]):
        try:
            return Pulse(rate) if name == 'pulse' else Alsa(rate, device)
        except OSError as e:
            errors.append(f'{name}: {e}')
    raise OSError('no sound output. ' + ' | '.join(errors))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('--rate', type=int, default=22050)
    p.add_argument('--backend', choices=['auto', 'pulse', 'alsa'], default='auto')
    p.add_argument('--device', default='plughw:CARD=Device,DEV=0',
                   help='ALSA device (USB speaker is card "Device", see aplay -l on the Pi)')
    p.add_argument('--check', action='store_true', help='play a short beep and say which output works')
    args = p.parse_args()
    try:
        out = open_output(args.rate, args.backend, args.device)
    except OSError as e:
        sys.exit(f'[pcm_play] {e}')
    if args.check:
        beep = b''.join(struct.pack('<h', int(8000 * math.sin(2 * math.pi * 660 * i / args.rate)))
                        for i in range(int(args.rate * 0.3)))
        out.write(beep)
        out.close()
        print(f'  sound via {out.name} (you should have heard a beep)')
        return
    carry = b''
    stdin = sys.stdin.buffer
    try:
        while True:
            chunk = stdin.read1(8192) if hasattr(stdin, 'read1') else stdin.read(8192)
            if not chunk:
                break
            chunk = carry + chunk
            cut = len(chunk) & ~1                     # whole 16-bit samples only
            carry = chunk[cut:]
            out.write(chunk[:cut])
        out.close()
    except (BrokenPipeError, KeyboardInterrupt):
        pass


if __name__ == '__main__':
    main()
