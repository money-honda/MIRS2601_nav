"""Reset the ESP32 (micro-ROS motor controller) through its USB-serial bridge.

Pulses RTS to pull EN low, the same hard-reset sequence esptool uses, with DTR
released so GPIO0 stays high and the board boots normally. Uses only the
standard library and runs on the Pi 5 (Linux). The micro-ROS agent keeps its
own file descriptor, so this does not stop it; restart it with `make agent`
if topics do not come back.

Stopping the motors: the ESP32 reboots, so the motor outputs drop. Run this
only when the robot is stopped or safe to stop.

Usage:
    python3 tools/reset_esp32.py                 # reset the default ESP32 port
    python3 tools/reset_esp32.py --pulse-ms 200  # longer EN pulse
"""
import argparse, fcntl, os, struct, termios, time

DEFAULT_PORT = '/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_44dcbf303dfbeb1193273ca4c6d924ec-if00-port0'


def set_line(fd, bit, asserted):
    # TIOCMBIS sets the bit, TIOCMBIC clears it. Only these modem lines change;
    # the serial configuration (baud rate etc.) is left alone.
    request = termios.TIOCMBIS if asserted else termios.TIOCMBIC
    fcntl.ioctl(fd, request, struct.pack('I', bit))


def reset_esp32(port=DEFAULT_PORT, pulse_ms=100):
    if not os.path.exists(port):
        raise RuntimeError(f'ESP32 USB device missing: {port}')
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        set_line(fd, termios.TIOCM_DTR, False)   # GPIO0 high: normal boot
        set_line(fd, termios.TIOCM_RTS, True)    # EN low: hold in reset
        time.sleep(pulse_ms / 1000)
        set_line(fd, termios.TIOCM_RTS, False)   # EN released: boot
    finally:
        os.close(fd)


def main():
    parser = argparse.ArgumentParser(description='Reset the ESP32 motor controller.')
    parser.add_argument('--port', default=DEFAULT_PORT)
    parser.add_argument('--pulse-ms', type=int, default=100,
                        help='how long EN stays low [ms]; raise it if the reset does not take')
    args = parser.parse_args()
    reset_esp32(args.port, args.pulse_ms)
    print(f'ESP32 reset: {args.port} (EN pulse {args.pulse_ms} ms)')


if __name__ == '__main__':
    main()
