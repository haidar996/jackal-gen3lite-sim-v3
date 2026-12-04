#!/usr/bin/env python3
import os
import pty
import signal
import subprocess
import sys
import time

CMD = ['ros2', 'run', 'jackal_gen3lite_teleop', 'keyboard_teleop']

UP = b'\x1b[A'
DOWN = b'\x1b[B'
LEFT = b'\x1b[D'
RIGHT = b'\x1b[C'
SPACE = b' '

ARM_UP = b'w'
ARM_DOWN = b'x'
ARM_LEFT = b'a'
ARM_RIGHT = b'd'
ARM_FORWARD = b'q'
ARM_BACK = b'e'

GRIP_OPEN = b'o'
GRIP_CLOSE = b'c'
READY = b'r'
QUIT = b'\x03'


def pause(seconds):
    time.sleep(seconds)


def tap(master, key, hold=0.05):
    os.write(master, key)
    time.sleep(hold)


def hold(master, key, seconds, repeat=0.12):
    end = time.time() + seconds
    while time.time() < end:
        os.write(master, key)
        time.sleep(repeat)


def main():
    try:
        subprocess.run(['pkill', '-9', '-f', 'keyboard_teleop'],
                       stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, timeout=5)
    except Exception:
        pass
    pause(0.5)

    master, slave = pty.openpty()
    proc = subprocess.Popen(CMD, stdin=slave, start_new_session=True)
    os.close(slave)

    try:
        print('Waiting for keyboard node startup and ready pose...', flush=True)
        pause(9.0)

        print('Start screen recording now.', flush=True)
        for i in range(5, 0, -1):
            print('Demo in %d...' % i, flush=True)
            pause(1.0)

        print('[1] base forward', flush=True)
        hold(master, UP, 5.0)
        pause(1.2)

        print('[2] base backward', flush=True)
        hold(master, DOWN, 4.5)
        pause(1.2)

        print('[3] base rotate left', flush=True)
        hold(master, LEFT, 4.5)
        pause(1.2)

        print('[4] base rotate right', flush=True)
        hold(master, RIGHT, 4.5)
        pause(1.2)

        print('[5] arm up', flush=True)
        hold(master, ARM_UP, 4.0)
        pause(1.0)

        print('[6] arm down', flush=True)
        hold(master, ARM_DOWN, 4.0)
        pause(1.0)

        print('[7] arm left', flush=True)
        hold(master, ARM_LEFT, 4.0)
        pause(1.0)

        print('[8] arm right', flush=True)
        hold(master, ARM_RIGHT, 4.0)
        pause(1.0)

        print('[9] arm forward', flush=True)
        hold(master, ARM_FORWARD, 4.0)
        pause(1.0)

        print('[10] arm backward', flush=True)
        hold(master, ARM_BACK, 4.0)
        pause(1.0)

        print('[11] ready pose', flush=True)
        tap(master, READY)
        pause(5.0)

        print('[12] gripper open', flush=True)
        tap(master, GRIP_OPEN)
        pause(3.0)

        print('[13] gripper close', flush=True)
        tap(master, GRIP_CLOSE)
        pause(3.0)

        print('[14] gripper open', flush=True)
        tap(master, GRIP_OPEN)
        pause(2.5)

        print('[15] stop', flush=True)
        tap(master, SPACE)
        pause(2.0)

        print('Demo finished. Stop screen recording.', flush=True)
        pause(2.0)

    finally:
        try:
            os.write(master, QUIT)
        except OSError:
            pass
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except Exception:
                    pass
        if proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        os.close(master)


if __name__ == '__main__':
    sys.exit(main())
