"""Exercise jog through the installed DYNAMIXEL SDK with a simulated UART only."""

from termios import TIOCSERGETLSR, TIOCSER_TEMT
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import position_degrees as jog


class JogTest(unittest.TestCase):
    def setUp(self):
        self.packet = jog.PiPacketHandler()
        self.args = SimpleNamespace(servo_id=1, rpm=10, jog=True, by=None, to=None, to_count=None)
        self.reg = {11: 4, 112: 17, 132: 2967, 144: 50}
        self.writes = []
        self.requests = []
        self.faults = {}
        self.port = Mock(is_using=False)
        self.port.ser.fileno.return_value = 42
        self.port.writePort.side_effect = self.transmit
        self.port.readPort.side_effect = self.receive
        self.port.isPacketTimeout.return_value = True
        self.gpio = self.enterContext(patch.object(jog, "gpio"))
        self.ioctl = self.enterContext(patch("fcntl.ioctl", side_effect=self.tx_done))
        self.clock = self.enterContext(patch.object(jog, "time"))
        self.clock.monotonic.side_effect = (n * .001 for n in range(10000))
        self.enterContext(patch("builtins.input", side_effect=["bottom", "-2400", "move", "q"]))
        self.enterContext(patch("builtins.print"))

    def tx_done(self, fd, request, status):
        self.assertEqual((fd, request), (42, TIOCSERGETLSR))
        status[0] = TIOCSER_TEMT

    def transmit(self, frame):
        self.assertEqual(frame[4], 1)
        op = frame[7]
        addr = None if op == 1 else int.from_bytes(frame[8:10], "little")
        self.requests.append((op, addr))
        if op == 1:
            data = [176, 4, 1]  # model 1200 and firmware version
        elif op == 2:
            size = int.from_bytes(frame[10:12], "little")
            value = self.reg.get(addr, 0)
            data = list(value.to_bytes(size, "little", signed=value < 0))
        else:
            self.assertEqual(op, 3)
            value = int.from_bytes(frame[10:-2], "little", signed=addr == 116)
            self.writes.append((addr, value))
            self.reg[addr] = value
            if addr == 116 and self.reg.get(64):
                self.reg[132] = value
            data = []

        faults = self.faults.get((op, addr))
        fault = faults.pop(0) if faults else None
        error = 4 if fault == "device" else 0
        reply = [255, 255, 253, 0, 1, 4 + len(data), 0, 85, error] + data
        crc = self.packet.updateCRC(0, reply, len(reply))
        if fault in ("crc", "drift"):
            crc ^= 1
        if fault == "drift":
            self.reg[132] += 40
        self.reply = [] if fault == "timeout" else reply + [crc & 255, crc >> 8]
        return len(frame)

    def receive(self, count):
        data, self.reply = self.reply[:count], self.reply[count:]
        return data

    def control(self):
        jog.control(self.port, self.packet, self.args)

    def test_bad_ping_and_speed_readback_recover_without_repeating_writes(self):
        self.faults = {(1, None): ["timeout"], (2, 10): ["crc"], (2, 112): [None, "crc"]}
        self.control()
        self.assertEqual(self.port.ser.reset_input_buffer.call_count, 3)
        self.assertEqual(self.writes, [(112, 44), (116, 2967), (64, 1), (116, -3529),
                                       (64, 0), (112, 17)])
        self.assertEqual(self.gpio.set_pin_high.call_count, len(self.requests))

    def test_exhausted_speed_readback_stops_before_torque(self):
        self.faults[2, 112] = [None, "crc", "timeout", "crc"]
        with self.assertRaisesRegex(RuntimeError, "read register 112"):
            self.control()
        self.assertEqual(self.requests.count((2, 112)), 4)
        self.assertEqual(self.writes, [(112, 44), (112, 17)])

    def test_drift_during_retry_prevents_enable(self):
        self.faults[2, 112] = [None, "drift"]
        with self.assertRaisesRegex(RuntimeError, "moved during speed setup"):
            self.control()
        self.assertEqual(self.writes, [(112, 44), (112, 17)])

    def test_lost_goal_ack_is_not_retried(self):
        self.faults[3, 116] = [None, "crc"]
        with self.assertRaisesRegex(RuntimeError, "write register 116"):
            self.control()
        self.assertEqual(self.writes.count((116, -3529)), 1)
        self.port.ser.reset_input_buffer.assert_not_called()

    def test_device_error_is_not_retried(self):
        self.faults[2, 10] = ["device"]
        with self.assertRaisesRegex(RuntimeError, "read register 10"):
            self.control()
        self.assertEqual(self.requests.count((2, 10)), 1)
        self.assertFalse(self.writes)

    def test_voltage_out_of_range_blocks_jog_but_allows_inspection(self):
        for value in (36, 61, 64):
            self.reg[144] = value
            with self.assertRaisesRegex(RuntimeError, "outside"):
                self.control()
        self.args.jog = False
        self.control()
        self.assertEqual(self.requests[-2:], [(2, 64), (2, 122)])
        self.assertFalse(self.writes)

    def test_stuck_transmitter_restores_receive_and_aborts(self):
        self.ioctl.side_effect = None
        with self.assertRaisesRegex(RuntimeError, "transmitter still busy"):
            self.control()
        self.gpio.set_pin_high.assert_called_once()
        self.assertEqual(self.requests, [(1, None)])
        self.port.readPort.assert_not_called()
