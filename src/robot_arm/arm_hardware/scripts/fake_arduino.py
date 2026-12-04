#!/usr/bin/env python3
"""가짜 Arduino: 로봇팔 펌웨어(firmware/arm_servo_firmware)를 흉내 내는 가상 시리얼 포트.

실물 없이 sim_mode:=real 경로(arm_hardware)를 시험할 때 쓴다.

    ros2 run arm_hardware fake_arduino.py --link /tmp/fake_arduino
    ros2 launch arm_bringup bringup.launch.py sim_mode:=real port:=/tmp/fake_arduino

펌웨어와 같은 동작: 명령 "a90.5b...e" 수신, MAX_SPEED_DEG_S 로 따라감, 20 Hz 로 "s..." 보고.
"""

import argparse
import os
import pty
import select
import sys
import termios
import time

MAX_SPEED_DEG_S = 120.0     # 펌웨어 MAX_SPEED_DEG_S
UPDATE_PERIOD = 0.01        # 펌웨어 UPDATE_PERIOD_MS
STATE_PERIOD = 0.05         # 펌웨어 STATE_PERIOD_MS
CMD_CHARS = 'abcd'


def parse_command(text, target):
    for i, letter in enumerate(CMD_CHARS):
        pos = text.find(letter)
        if pos < 0:
            continue
        digits = ''
        for ch in text[pos + 1:]:
            if ch.isdigit() or ch == '.':
                digits += ch
            else:
                break
        if digits and digits[0].isdigit():
            try:
                target[i] = min(180.0, max(0.0, float(digits)))
            except ValueError:
                pass


def main():
    parser = argparse.ArgumentParser(description='Fake arm firmware on a virtual serial port')
    parser.add_argument('--link', default='/tmp/fake_arduino',
                        help='symlink to create for the virtual port')
    parser.add_argument('--start', default='90,90,90,90',
                        help='initial servo angles a,b,c,d [deg]')
    parser.add_argument('--verbose', action='store_true', help='print received commands')
    args = parser.parse_args()

    current = [float(v) for v in args.start.split(',')]
    if len(current) != 4:
        parser.error('--start needs 4 comma-separated angles')
    target = list(current)

    master, slave = pty.openpty()
    # 에코를 끄지 않으면 우리가 쓴 상태 메시지가 다시 읽힌다
    attrs = termios.tcgetattr(slave)
    attrs[3] &= ~(termios.ECHO | termios.ICANON)
    termios.tcsetattr(slave, termios.TCSANOW, attrs)
    slave_name = os.ttyname(slave)
    if os.path.islink(args.link):
        os.unlink(args.link)
    os.symlink(slave_name, args.link)
    print(f'fake arduino on {args.link} -> {slave_name}', flush=True)

    os.write(master, b'Robot Arm Ready. cmd: a90b90c90d90e / state: s<a>,<b>,<c>,<d>\r\n')
    rx = ''
    last_update = last_state = time.monotonic()
    try:
        while True:
            readable, _, _ = select.select([master], [], [], UPDATE_PERIOD / 2)
            if readable:
                try:
                    rx += os.read(master, 256).decode('ascii', errors='ignore')
                except OSError:
                    rx = ''         # 상대가 포트를 닫음: 다시 열릴 때까지 대기
                    time.sleep(0.05)
                while True:
                    cut = min((i for i in (rx.find('e'), rx.find('\n'), rx.find('\r')) if i >= 0),
                              default=-1)
                    if cut < 0:
                        break
                    command, rx = rx[:cut], rx[cut + 1:]
                    if command:
                        parse_command(command, target)
                        if args.verbose:
                            print(f'cmd {command}', flush=True)
                rx = rx[-48:]

            now = time.monotonic()
            if now - last_update >= UPDATE_PERIOD:
                step = MAX_SPEED_DEG_S * (now - last_update)
                last_update = now
                for i in range(4):
                    diff = target[i] - current[i]
                    current[i] += max(-step, min(step, diff))
            if now - last_state >= STATE_PERIOD:
                last_state = now
                line = 's' + ','.join(f'{v:.1f}' for v in current) + '\r\n'
                try:
                    os.write(master, line.encode('ascii'))
                except OSError:
                    pass
    except KeyboardInterrupt:
        pass
    finally:
        if os.path.islink(args.link):
            os.unlink(args.link)
    return 0


if __name__ == '__main__':
    sys.exit(main())
