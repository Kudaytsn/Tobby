#!/usr/bin/env python3
"""Test the speaker's voice code on the Pi WITHOUT ROS.

    ~/doggy_venv/bin/python ~/doggy_ws/tools/speak_test.py
    ~/doggy_venv/bin/python ~/doggy_ws/tools/speak_test.py --gain 3 "Stop. Obstacle ahead."
    ~/doggy_venv/bin/python ~/doggy_ws/tools/speak_test.py --compare-gain

Says the sentence twice: first "live" (Piper makes it now), then "cached"
(already made), and prints how long the robot was silent before speaking.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'speaker'))
from speaker.tts import Voice  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('text', nargs='?', default='Stop. Obstacle ahead.')
    p.add_argument('--piper', default=os.path.expanduser('~/piper/piper'))
    p.add_argument('--voice', default=os.path.expanduser('~/voices/en_US-lessac-medium.onnx'))
    p.add_argument('--gain', type=float, default=1.0, help='volume boost (1.0 = none)')
    p.add_argument('--device', help='ALSA device, e.g. plughw:3,0 (default: system default)')
    p.add_argument('--compare-gain', action='store_true', help='say it at gain 1, 2, 3, 4')
    args = p.parse_args()

    for path in (args.piper, args.voice):
        if not os.path.exists(path):
            sys.exit(f'not found: {path}')
    player = 'aplay -q -r {rate} -f S16_LE -t raw' + (f' -D {args.device}' if args.device else '') + ' -'

    if args.compare_gain:
        for gain in (1.0, 2.0, 3.0, 4.0):
            print(f'gain {gain}: "{args.text}"')
            Voice(args.piper, args.voice, player_cmd=player, gain=gain).say(f'Gain {gain:.0f}. {args.text}')
            time.sleep(0.5)
        print('Pick the loudest one that still sounds clean, and tell Claude the number.')
        return

    voice = Voice(args.piper, args.voice, player_cmd=player, gain=args.gain)  # memory cache only
    for attempt in ('live', 'cached'):
        info = voice.say(args.text)
        print(f'{attempt:6s}: silent for {info["first_audio_s"]:.2f} s before speaking, '
              f'{info["total_s"]:.2f} s total  (source: {info["source"]})')
        time.sleep(0.5)


if __name__ == '__main__':
    main()
