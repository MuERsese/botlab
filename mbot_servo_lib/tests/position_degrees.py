"""Read or move an XL330-M288-T using encoder counts or motor-shaft degrees."""

import argparse
from array import array
from contextlib import contextmanager, nullcontext
import math
import sys
import time
from typing import NamedTuple

from dynamixel_sdk import (COMM_RX_CORRUPT, COMM_RX_TIMEOUT, COMM_SUCCESS,
                           PortHandler, Protocol2PacketHandler)
from mbot_servo_library import close_GPIO, gpio, initialize_GPIO
from mbot_servo_library import xseries_wrapper as dxl


DEFAULT_SERVO_ID = 2
COUNTS_PER_TURN = 4096
DEFAULT_RPM = 5.0  # motor output shaft, velocity-based profile
RPM_PER_UNIT = 0.229
BOTTOM_COUNT = 4096
DEGREES_PER_COUNT = 360 / COUNTS_PER_TURN
EXTENDED_MAX = 1_048_575  # XL330 Goal Position limit in extended position mode


class PiPacketHandler(Protocol2PacketHandler):
    """Switch the Pi's half-duplex UART to receive as the last bit leaves TX."""

    def txPacket(self, port, data):
        from fcntl import ioctl
        from termios import TIOCSERGETLSR, TIOCSER_TEMT

        fd = port.ser.fileno()
        status = array("I", [0])
        gpio.set_pin_low()
        try:
            result = super().txPacket(port, data)
            if result != COMM_SUCCESS:
                return result
            # Same as event3_lift. A Python sleep can outlast the reply delay.
            deadline = time.monotonic() + 0.020
            while True:
                ioctl(fd, TIOCSERGETLSR, status)
                if status[0] & TIOCSER_TEMT:
                    return result
                if time.monotonic() >= deadline:
                    raise RuntimeError("UART transmitter still busy after 20 ms")
        finally:
            gpio.set_pin_high()


class PositionTarget(NamedTuple):
    counts: int
    relative: bool = False


def jog_target():
    while True:
        key = input("Enter a count, -/+ for a 5° step, bottom to mark the lowest point, "
                    "or q to exit with the fork supported: ").strip().lower()
        if key == "q":
            return None
        if key == "bottom":
            return key
        if key in ("-", "+"):
            return PositionTarget(round((-5 if key == "-" else 5) / DEGREES_PER_COUNT), relative=True)
        try:
            counts = int(key)
        except ValueError:
            print("Enter a whole number of counts, -, +, bottom or q.")
            continue
        return PositionTarget(counts)


@contextmanager
def temporary_extended_mode(read, write):
    # Mode changes can reset the gains, PWM/current and motion profile registers.
    settings = [(addr, 2) for addr in (76, 78, 80, 82, 84, 88, 90, 100, 102)]
    settings += [(108, 4), (112, 4)]
    saved = [(addr, size, read(addr, size)) for addr, size in settings]

    def switch(mode):
        if read(dxl.ADDR_TORQUE_ENABLE, 1):
            raise RuntimeError("Support the fork and release torque before switching position modes.")
        write(dxl.ADDR_OPERATING_MODE, 1, mode)
        if read(dxl.ADDR_OPERATING_MODE, 1) != mode:
            raise RuntimeError(f"Could not select operating mode {mode}.")
        for addr, size, value in saved:
            if read(addr, size) != value:
                write(addr, size, value)

    try:
        switch(dxl.EXTENDED_POSITION_MODE)
        yield
    finally:
        if read(dxl.ADDR_OPERATING_MODE, 1) == dxl.EXTENDED_POSITION_MODE:
            switch(dxl.POSITION_MODE)
            # Switching back can wrap a negative reading to the single-turn coordinate.
            rest = read(dxl.ADDR_PRESENT_POSITION, 4, signed=True)
            if read(52, 4) <= rest <= read(48, 4):
                write(dxl.ADDR_GOAL_POSITION, 4, rest)


def count_label(raw, offset):
    if offset is None:
        return f"{raw} counts"
    return f"{raw - offset} calibrated counts (raw {raw})"


def position_label(raw, offset):
    if offset is None:
        return f"{raw * DEGREES_PER_COUNT:.2f}° ({raw} counts)"
    return count_label(raw, offset)


def check_voltage(voltage):
    if not 3.7 <= voltage <= 6.0:
        raise RuntimeError(f"XL330 input {voltage:.1f} V outside 3.7-6.0 V. Motion refused. "
                           "Support and unload the fork before powering off. Check the supply (5 V recommended).")


def wait_for_stop(read, start, goal, rpm, offset):
    travel_time = abs(goal - start) / COUNTS_PER_TURN * 60 / rpm
    started = time.monotonic()
    deadline = started + 2 * travel_time + 4
    next_report = started + 2
    idle_samples = 0
    while True:
        time.sleep(0.15)
        # The XL330 reports Moving while a position profile is still running.
        moving = read(dxl.ADDR_MOVING, 1)
        now = time.monotonic()
        if not moving:
            idle_samples += 1
            if idle_samples == 3:
                current = read(dxl.ADDR_PRESENT_POSITION, 4, signed=True)
                print(f"Stopped at {position_label(current, offset)}.")
                return
            continue

        idle_samples = 0
        if now >= deadline:
            raise RuntimeError(f"Servo still reports motion after {now - started:.1f} s. "
                               "Check the mechanism's travel and load before retrying.")
        if now >= next_report:
            current = read(dxl.ADDR_PRESENT_POSITION, 4, signed=True)
            print(f"Moving: {position_label(current, offset)}.", flush=True)
            next_report = now + 2


def control(port, packet, args):
    servo_id = args.servo_id

    def check(result, error, operation):
        if result != COMM_SUCCESS:
            message = f"ID {servo_id} {operation}: {packet.getTxRxResult(result)}"
            if operation == "ping" and result == COMM_RX_TIMEOUT:
                message += " Check servo power and wiring, then run check_servo_id.py and use --id with the detected ID."
            raise RuntimeError(message)
        if error:
            raise RuntimeError(f"ID {servo_id} {operation}: {packet.getRxPacketError(error)}")

    def query(operation, request, *args):
        """Only ping and read can be repeated. A lost write ACK is ambiguous."""
        for attempt in range(1, 4):
            data, result, error = request(port, servo_id, *args)
            if error or result not in (COMM_RX_TIMEOUT, COMM_RX_CORRUPT) or attempt == 3:
                check(result, error, operation)
                return data
            print(f"ID {servo_id} {operation}: {packet.getTxRxResult(result)} "
                  f"retrying {attempt + 1}/3", file=sys.stderr, flush=True)
            # Discard any late bytes before issuing the next query.
            time.sleep(0.015)
            port.ser.reset_input_buffer()

    def read(address, size, signed=False):
        data = query(f"read register {address}", packet.readTxRx, address, size)
        if len(data) != size:
            raise RuntimeError(f"Register {address} returned {len(data)} bytes; expected {size}.")
        return int.from_bytes(data, "little", signed=signed)

    def write(address, size, value):
        data = value.to_bytes(size, "little", signed=value < 0)
        result, error = packet.writeTxRx(port, servo_id, address, size, data)
        check(result, error, f"write register {address}")

    model = query("ping", packet.ping)
    if model != 1200:
        raise RuntimeError(f"ID {servo_id} reported model {model}; expected XL330-M288-T (1200).")
    voltage = read(144, 2) / 10
    position = read(dxl.ADDR_PRESENT_POSITION, 4, signed=True)
    angle = position * DEGREES_PER_COUNT
    print(f"ID {servo_id} | {voltage:.1f} V | Current position {position} counts ({angle:.2f}°)")
    if not args.jog and args.by is None and args.to is None and args.to_count is None:
        torque = read(dxl.ADDR_TORQUE_ENABLE, 1)
        moving = read(dxl.ADDR_MOVING, 1)
        print(f"Torque {'ON' if torque else 'OFF'} | Moving {moving}")
        return
    check_voltage(voltage)

    mode = read(dxl.ADDR_OPERATING_MODE, 1)
    if mode != dxl.POSITION_MODE and not (mode == dxl.EXTENDED_POSITION_MODE
                                          and (args.jog or args.to_count is not None)):
        raise RuntimeError("Use single-turn position mode, or use --jog or --to-count in extended position mode.")
    if read(10, 1) & 0x0C:
        raise RuntimeError("Use a velocity-based profile and disable Torque On by Goal Update.")
    if read(dxl.ADDR_MOVING, 1):
        raise RuntimeError("The servo is already moving. Wait for it to stop before retrying.")
    if not math.isfinite(args.rpm) or not RPM_PER_UNIT <= args.rpm <= 32767 * RPM_PER_UNIT:
        raise ValueError(f"Enter a profile speed from {RPM_PER_UNIT} to {32767 * RPM_PER_UNIT:.3f} rpm.")
    had_torque = bool(read(dxl.ADDR_TORQUE_ENABLE, 1))
    switch_mode = args.jog and mode == dxl.POSITION_MODE
    if switch_mode and had_torque:
        raise RuntimeError("The servo is holding in single-turn mode. Support the fork, "
                           "release torque in the controller holding it, then restart --jog.")
    if args.jog:
        print("Unload and support the fork. Check clearance before each step. "
              "Extended mode has no single-turn position limits.")
        print("Counts are raw until you mark bottom. The bottom reference lasts for this session.")
        target = jog_target()
        if target is None:
            return
    elif args.to_count is not None:
        target = PositionTarget(args.to_count)
    else:
        degrees = args.by if args.by is not None else args.to
        if not math.isfinite(degrees) or abs(degrees) >= 360:
            raise ValueError("Enter a finite angle smaller than one full turn in magnitude.")
        target = PositionTarget(round(degrees / DEGREES_PER_COUNT), relative=args.by is not None)

    mode_context = temporary_extended_mode(read, write) if switch_mode else nullcontext()
    with mode_context:
        move(read, write, args, target, had_torque, extended=args.jog or mode == dxl.EXTENDED_POSITION_MODE)


def position_goals(read, args, target, minimum, maximum, extended):
    offset = None
    while target is not None:
        if target == "bottom":
            if read(dxl.ADDR_MOVING, 1):
                print("Wait until the fork is stationary before marking bottom.")
            else:
                raw = read(dxl.ADDR_PRESENT_POSITION, 4, signed=True)
                offset = raw - BOTTOM_COUNT
                print(f"Bottom set: {count_label(raw, offset)}. "
                      f"Enter {BOTTOM_COUNT} to return here during this session.")
            target = jog_target()
            continue
        position = read(dxl.ADDR_PRESENT_POSITION, 4, signed=True)
        origin = position if target.relative else (offset or 0)
        goal = origin + target.counts
        if not minimum <= position <= maximum or not minimum <= goal <= maximum:
            message = (f"Start {count_label(position, offset)} or goal {count_label(goal, offset)} "
                       f"is outside the raw range of {minimum} to {maximum} counts.")
            if not args.jog:
                if args.to_count is not None and not extended:
                    message += " For signed multi-turn goals, run --jog and enter the count there."
                raise ValueError(message)
            print(message)
        elif goal == position:
            print(f"Already at {count_label(goal, offset)}.")
        else:
            delta = goal - position
            print(f"Start {count_label(position, offset)} -> goal {count_label(goal, offset)} "
                  f"({delta:+d} counts, {delta * DEGREES_PER_COUNT:+.2f}° of travel).", flush=True)
            if extended and not target.relative and abs(delta) >= COUNTS_PER_TURN // 2:
                answer = input("This move spans at least half a turn. Type move to proceed "
                               "or press Enter to cancel this target: ")
                if answer.strip().lower() != "move":
                    target = jog_target() if args.jog else None
                    continue
                if abs(read(dxl.ADDR_PRESENT_POSITION, 4, signed=True) - position) > 5:
                    print("The start position changed. Review the updated travel.")
                    continue
            yield position, goal, offset
        target = jog_target() if args.jog else None


def move(read, write, args, target, had_torque, extended):
    minimum, maximum = (-EXTENDED_MAX, EXTENDED_MAX) if extended else (read(52, 4), read(48, 4))
    previous_speed = read(dxl.ADDR_PROFILE_VELOCITY, 4)
    profile_speed = round(args.rpm / RPM_PER_UNIT)
    actual_rpm = profile_speed * RPM_PER_UNIT
    enabled_here = False
    started = False
    restore_speed = True
    try:
        for position, goal, offset in position_goals(read, args, target, minimum, maximum, extended):
            # The operator can spend an arbitrary time at the confirmation prompt.
            check_voltage(read(144, 2) / 10)
            if not started:
                started = True
                if previous_speed != profile_speed:
                    write(dxl.ADDR_PROFILE_VELOCITY, 4, profile_speed)
                if read(dxl.ADDR_PROFILE_VELOCITY, 4) != profile_speed:
                    raise RuntimeError("The servo did not retain the requested profile speed.")
                print(f"Profile speed: {actual_rpm:.2f} rpm.")
                if not had_torque:
                    # Do not enable torque at a stale position after read retries.
                    current = read(dxl.ADDR_PRESENT_POSITION, 4, signed=True)
                    if abs(current - position) > 5 or read(dxl.ADDR_MOVING, 1):
                        raise RuntimeError("Fork moved during speed setup. Support it and recheck bottom.")
                    position = current
                    write(dxl.ADDR_GOAL_POSITION, 4, position)
                    enabled_here = True
                    write(dxl.ADDR_TORQUE_ENABLE, 1, 1)
                    if abs(read(dxl.ADDR_PRESENT_POSITION, 4, signed=True) - position) > 5:
                        raise RuntimeError("The shaft position changed when torque was enabled. Recheck the start position.")
            write(dxl.ADDR_GOAL_POSITION, 4, goal)
            if read(dxl.ADDR_GOAL_POSITION, 4, signed=True) != goal:
                raise RuntimeError(f"The servo did not retain the requested goal of {count_label(goal, offset)}.")
            print(f"Goal {position_label(goal, offset)}.")
            wait_for_stop(read, position, goal, actual_rpm, offset)
        if enabled_here and not args.jog:
            input("Holding position. Support the load, then press Enter to release torque and exit.")
    except (Exception, KeyboardInterrupt):
        if started and had_torque:
            # Stop the requested trajectory while preserving an already supported load.
            restore_speed = False
            current = read(dxl.ADDR_PRESENT_POSITION, 4, signed=True)
            if minimum <= current <= maximum:
                write(dxl.ADDR_GOAL_POSITION, 4, current)
                restore_speed = True
        raise
    finally:
        if enabled_here:
            write(dxl.ADDR_TORQUE_ENABLE, 1, 0)
        if started and restore_speed and previous_speed != profile_speed:
            write(dxl.ADDR_PROFILE_VELOCITY, 4, previous_speed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--id", dest="servo_id", type=int, default=DEFAULT_SERVO_ID,
                        metavar="ID", help="DYNAMIXEL servo ID, 0 to 252 (default: %(default)s)")
    target = parser.add_mutually_exclusive_group()
    target.add_argument("--by", type=float, metavar="DEGREES", help="move relative to the current position")
    target.add_argument("--to", type=float, metavar="DEGREES", help="move to an absolute single-turn angle")
    target.add_argument("--to-count", type=int, metavar="COUNT", help="move to an absolute encoder count in the current position mode")
    target.add_argument("--jog", action="store_true", help="jog by counts or +/-5 degrees; 'bottom' assigns 4096 counts to the current position")
    parser.add_argument("--rpm", type=float, default=DEFAULT_RPM, metavar="RPM",
                        help="motor-shaft profile speed (default: %(default)s rpm)")
    args = parser.parse_args()
    if not 0 <= args.servo_id <= 252:
        parser.error("--id must be between 0 and 252.")
    port = PortHandler("/dev/ttyAMA0")
    initialize_GPIO()
    try:
        if not port.setBaudRate(dxl.BAUDRATE):
            raise RuntimeError("Could not open /dev/ttyAMA0.")
        control(port, PiPacketHandler(), args)
    finally:
        if port.is_open:
            port.closePort()
        close_GPIO()


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, ValueError, OSError, EOFError) as exc:
        sys.exit(str(exc))
    except KeyboardInterrupt:
        sys.exit("Interrupted.")
