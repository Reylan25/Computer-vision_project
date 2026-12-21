import unittest
from concurrent.futures import Future
from queue import Queue
from types import SimpleNamespace
from unittest.mock import Mock, patch

from arduino_link import ArduinoLink
from robot_pi import (CommandPolicy, Hit, LatestCamera, detection_status,
                      detections_from_result, run, calibrate)


GO = Hit("go_ahead", 0.65, 0.05)
LEFT = Hit("turn_left", 0.9, 0.10)
RIGHT = Hit("turn_right", 0.9, 0.10)
STOP = Hit("stop", 0.45, 0.05)
NO_ENTRY = Hit("no_entry", 0.80, 0.05)


class PolicyTests(unittest.TestCase):
    def setUp(self):
        self.policy = CommandPolicy()

    def confirm(self, sign, now=0):
        return [self.policy.update([sign], now) for _ in range(3)]

    def test_range_and_consecutive_confirmation(self):
        for sign in (GO, LEFT, RIGHT, STOP, NO_ENTRY):
            self.assertEqual(self.confirm(Hit(sign.label, 1, 0.049)), [None] * 3)
        self.policy.update([GO], 0)
        self.policy.update([GO], 0)
        self.policy.update([Hit("go_ahead", 0.64, 1)], 0)
        self.assertEqual(self.confirm(GO), [None, None, "F"])
        self.assertEqual(self.confirm(GO), [None] * 3)
        self.assertIsNone(self.policy.update([], 100))
        self.assertEqual(self.policy.state, "F")

    def test_hinto_only_released_by_go(self):
        self.confirm(GO)
        self.assertEqual(self.policy.update([STOP, GO, LEFT], 1), "S")
        for sign in (STOP, RIGHT, LEFT):
            self.assertEqual(self.confirm(sign, 2), [None] * 3)
        self.assertIsNone(self.policy.update([], 100))
        self.assertEqual(self.policy.state, "S")
        self.assertEqual(self.confirm(GO, 101), [None, None, "F"])

    def test_terminal_explains_hinto_and_confirmation_delays(self):
        policy = CommandPolicy("S")
        self.assertIn("waiting for Go Ahead", detection_status(policy, [], 0.22))
        small = Hit("go_ahead", 0.95, 0.02)
        weak = Hit("go_ahead", 0.50, 0.12)
        self.assertIn("too small", detection_status(policy, [small], 0.22))
        self.assertIn("need 65% confidence", detection_status(policy, [weak], 0.22))
        for count in (1, 2):
            self.assertIsNone(policy.update([GO], count))
            text = detection_status(policy, [GO], 0.22)
            self.assertIn(f"go_ahead {count}/3", text)
            self.assertIn("AI 220 ms", text)
        self.assertEqual(policy.update([GO], 3), "F")
        self.assertEqual(policy.progress, "")

    def test_no_entry_has_highest_priority_and_is_terminal(self):
        self.policy = CommandPolicy("S")
        for expected in (None, None, "N"):
            self.assertEqual(self.policy.update([GO, STOP, NO_ENTRY], 0), expected)
        for sign in (GO, RIGHT, LEFT, STOP, NO_ENTRY):
            self.assertEqual(self.confirm(sign), [None] * 3)
        self.assertEqual(self.policy.state, "N")

    def test_no_entry_immediate_stop_then_lock_counts_frames_not_boxes(self):
        for state in ("F", "B", "L", "R", "D"):
            policy = CommandPolicy(state)
            self.assertEqual(policy.update([NO_ENTRY, NO_ENTRY, GO, LEFT], 0), "S")
            self.assertEqual(policy.progress, "no_entry 1/3")
            self.assertIsNone(policy.update([STOP, NO_ENTRY], 1))
            self.assertEqual(policy.progress, "no_entry 2/3")
            self.assertEqual(policy.update([NO_ENTRY], 2), "N")
            self.assertEqual(policy.state, "N")

    def test_reported_false_no_entry_after_right_turn_stops_without_lock(self):
        policy = CommandPolicy("F")
        for t, command in enumerate(("B", None, "R")):
            self.assertEqual(policy.update([RIGHT], t), command)
        policy.turn_complete(4)
        self.assertEqual(policy.update([], 4.1), "F")
        samples = [(0.765, 0.114), (0.508, 0.114), (0.583, 0.113)]
        commands = [policy.update([Hit("no_entry", conf, area)], 4 + i * 0.16)
                    for i, (conf, area) in enumerate(samples)]
        self.assertEqual(commands, ["S", None, None])
        self.assertTrue(policy.no_entry_interrupted)
        self.assertEqual(policy.state, "S")
        self.assertEqual(policy.no_entry_count, 0)

    def test_weak_no_entry_stops_and_resets_strong_streak(self):
        weak = Hit("no_entry", 0.45, 0.05)
        policy = CommandPolicy("F")
        self.assertEqual(policy.update([weak, GO], 0), "S")
        self.assertIn("80%", detection_status(policy, [weak], 0.16))
        self.assertIsNone(policy.update([weak], 1))
        self.assertEqual([policy.update([NO_ENTRY], t) for t in (2, 3, 4)], [None, None, "N"])
        policy = CommandPolicy("F")
        for t, confidence in enumerate((0.99, 0.92, 0.799, 0.97, 0.97)):
            self.assertNotEqual(policy.update([Hit("no_entry", confidence, 0.1)], t), "N")
        self.assertTrue(policy.no_entry_interrupted)
        self.assertEqual(policy.state, "S")

    def test_interrupted_no_entry_requires_restart_and_keeps_hinto(self):
        for count in (1, 2):
            for miss in ([], [GO], [Hit("no_entry", 0.44, 1)], [Hit("no_entry", 1, 0.049)]):
                policy = CommandPolicy("F")
                for _ in range(count):
                    policy.update([NO_ENTRY], 0)
                self.assertIsNone(policy.update(miss, 1))
                self.assertTrue(policy.no_entry_interrupted)
                for sign in (GO, NO_ENTRY, RIGHT):
                    self.assertEqual([policy.update([sign], 2) for _ in range(3)], [None] * 3)
                self.assertEqual(policy.state, "S")
                self.policy = CommandPolicy(policy.state)
                self.assertEqual(self.confirm(GO), [None, None, "F"])

    def test_turn_lock_cooldown_and_continuous_sighting(self):
        self.assertEqual(self.confirm(LEFT), [None] * 3)
        self.assertEqual(self.confirm(GO), [None, None, "F"])
        self.assertEqual(self.confirm(LEFT), ["B", None, "L"])
        self.assertEqual(self.confirm(GO, 10), [None] * 3)
        self.assertEqual(self.policy.state, "L")
        self.policy.turn_complete(12)
        self.assertIsNone(self.policy.update([GO], 12.1, fresh=False))
        self.assertEqual(self.policy.state, "D")
        self.assertEqual(self.policy.update([], 12.2), "F")
        self.assertIsNone(self.policy.update([RIGHT, LEFT], 12.49))
        self.assertEqual(self.confirm(LEFT, 16), [None] * 3)
        for _ in range(3):
            self.policy.update([], 17)
        self.assertEqual(self.confirm(LEFT, 18), ["B", None, "L"])

    def test_cooldown_blocks_only_turns(self):
        self.confirm(GO)
        self.confirm(RIGHT)
        self.policy.turn_complete(3)
        self.assertEqual(self.policy.update([], 3.1), "F")
        self.assertEqual(self.confirm(LEFT, 3.49), [None] * 3)
        self.assertEqual(self.policy.update([STOP], 3.49), "S")
        self.assertEqual(self.confirm(NO_ENTRY, 3.49), [None, None, "N"])

    def test_course_pauses_then_confirms_and_allows_close_opposite_turn(self):
        self.policy = CommandPolicy("F")
        self.assertEqual(self.confirm(LEFT), ["B", None, "L"])
        self.policy.turn_complete(2)
        self.assertEqual(self.policy.update([], 2.2), "F")
        self.assertEqual(self.confirm(RIGHT, 2.49), [None] * 3)
        self.assertEqual(self.confirm(RIGHT, 2.5), ["B", None, "R"])
        self.policy.turn_complete(5)
        self.assertEqual(self.policy.update([], 5.2), "F")
        self.assertEqual(self.confirm(RIGHT, 6), [None] * 3)
        self.assertEqual(self.policy.update([STOP], 7), "S")

    def test_stop_during_pivot_or_before_restart(self):
        for state in ("L", "R", "D"):
            for fresh in (True, False):
                policy = CommandPolicy(state)
                self.assertEqual(policy.update([STOP, GO], 1, fresh=fresh), "S")
                self.assertIsNone(policy.update([], 2))
                self.assertEqual(policy.state, "S")

    def test_nearly_equal_false_turn_does_not_interrupt_go(self):
        policy = CommandPolicy("F")
        self.assertIsNone(policy.update([Hit("go_ahead", .679, .057),
                                         Hit("turn_left", .657, .0571)], 1))
        self.assertEqual(policy.state, "F")

    def test_lost_turn_stays_stopped_and_halts_take_priority(self):
        self.policy = CommandPolicy("F")
        self.assertIsNone(self.policy.update([Hit("turn_left", 0.64, 1)], 0))
        self.assertEqual(self.policy.update([LEFT], 0), "B")
        self.assertIsNone(self.policy.update([], 10))
        self.assertEqual(self.policy.state, "B")
        self.assertEqual(self.confirm(GO, 11), [None, None, "F"])
        self.assertEqual(self.policy.update([RIGHT, STOP], 12), "S")
        self.assertEqual(self.confirm(RIGHT, 13), [None] * 3)
        self.assertIsNone(self.policy.update([LEFT, NO_ENTRY], 14))
        self.assertEqual(self.policy.state, "S")
        self.assertEqual(self.policy.progress, "no_entry 1/3")

    def test_area_uses_original_resolution(self):
        box = SimpleNamespace(cls=[0], conf=[0.65], xyxy=[[10, 20, 210, 170]])
        result = SimpleNamespace(boxes=[box], orig_shape=(600, 1000))
        self.assertEqual(detections_from_result(result, {0: GO.label}), [GO])


class CameraTests(unittest.TestCase):
    def test_clear_discards_slot_inflight_read_and_buffered_frame(self):
        requests = Queue()
        frames = Queue()

        def read():
            requests.put(True)
            return frames.get()

        capture = Mock(read=read)
        camera = LatestCamera(capture)
        try:
            requests.get(timeout=1)
            frames.put((True, "old"))
            requests.get(timeout=1)
            camera.clear()
            self.assertIsNone(camera.take())
            for frame in ("in flight", "buffered"):
                frames.put((True, frame))
                requests.get(timeout=1)
                self.assertIsNone(camera.take())
            frames.put((True, "fresh"))
            requests.get(timeout=1)
            self.assertEqual(camera.take(), "fresh")
            self.assertIsNone(camera.take())
        finally:
            frames.put((False, None))
            camera.close()
        capture.release.assert_called_once()


class LinkTests(unittest.TestCase):
    def test_calibration_requires_current_firmware_and_idle_and_never_resumes(self):
        for action, replies, expected in (
            ("L", [b"I", b"V", b"R", b"r"], b"?VRX"),
            ("R", [b"I", b"V", b"L", b"l"], b"?VLX"),
            ("T", [b"I", b"V", b"T", b"t"], b"?VTX"),
            ("L", [b"S", b"V"], b"?VX"), ("L", [b"N"], b"?X"),
            ("L", [b"I", b"!"], b"?VX"),
        ):
            with self.subTest(replies=replies):
                robot = ArduinoLink(None)
                port = robot.serial = Mock(in_waiting=1)
                port.write.return_value = 1
                port.read.side_effect = replies
                with (patch("arduino_link.time.sleep"),
                      patch("arduino_link.time.monotonic", side_effect=[0, 0, 0, 0, 1.65, 2])):
                    if replies[0] != b"I":
                        with self.assertRaises(SystemExit):
                            calibrate(robot, action)
                    elif replies[1] != b"V":
                        with self.assertRaises(RuntimeError):
                            calibrate(robot, action)
                    else:
                        calibrate(robot, action)
                self.assertEqual(b"".join(c.args[0] for c in port.write.call_args_list), expected)
                port.close.assert_called_once()

    def test_dry_turn_includes_pivot_and_coast(self):
        link = ArduinoLink(None)
        with patch("arduino_link.time.monotonic", side_effect=[0, 0, 1.07, 1.08]):
            link.send("L")
            self.assertFalse(link.service("L"))
            self.assertTrue(link.service("L"))

    def test_stop_crosses_pivot_completion_and_still_needs_its_own_echo(self):
        for last in (b"S", b""):
            link = ArduinoLink(None)
            link.serial = Mock()
            link.serial.write.return_value = 1
            link.serial.read.side_effect = [b"R", b"r", last]
            link.send("L")
            if last:
                link.send("S")
                self.assertEqual(link.completion, "")
            else:
                with self.assertRaises(RuntimeError):
                    link.send("S")

    def test_unexpected_or_missing_response_fails_closed(self):
        link = ArduinoLink(None)
        link.serial = Mock(in_waiting=1)
        link.serial.write.return_value = 1
        link.serial.read.return_value = b""
        with self.assertRaises(RuntimeError):
            link.send("F")
        with patch("arduino_link.time.monotonic", return_value=0.3):
            link.serial.read.return_value = b"r"
            with self.assertRaisesRegex(RuntimeError, "Premature"):
                link.service("L")
        with patch("arduino_link.time.monotonic", return_value=3):
            for wrong in (b"!", b"R", b"l"):
                link.serial.read.return_value = wrong
                with self.assertRaises(RuntimeError):
                    link.service("L")
        with patch("arduino_link.time.monotonic", return_value=5):
            with self.assertRaises(TimeoutError):
                link.service("L")
        link.close()
        link.serial.write.assert_called_with(b"X")

    def test_reference_course_with_fresh_frames_and_exactly_two_turns(self):
        policy = CommandPolicy()
        commands = []
        frames = [
            (2.0, GO), (2.2, GO), (2.4, GO), (3.2, None),
            (4.6, LEFT), (4.8, LEFT), (5.0, LEFT), (5.4, RIGHT),
            (6.08, "done"), (6.3, LEFT), (6.6, LEFT), (7.0, None),
            (7.4, RIGHT), (7.6, RIGHT), (7.8, RIGHT), (8.6, GO),
            (8.88, "done"), (9.1, None), (9.6, STOP), (10.2, LEFT),
        ]
        for now, sign in frames:
            if sign == "done":
                policy.turn_complete(now)
                self.assertEqual(policy.state, "D")
                continue
            command = policy.update([sign] if sign else [], now)
            if command:
                commands.append(command)
        self.assertEqual(commands, ["F", "B", "L", "F", "B", "R", "F", "S"])
        self.assertEqual(policy.state, "S")

    def test_full_run_waits_for_matching_completion_and_clears_after_actions(self):
        for mapping, sign, wire in (("swapped", LEFT, "R"), ("swapped", RIGHT, "L"),
                                    ("direct", LEFT, "L"), ("direct", RIGHT, "R")):
            with self.subTest(mapping=mapping, sign=sign.label):
                self.run_turn(mapping, sign, wire)

    def test_run_exits_after_one_no_entry_then_go_without_restarting_motors(self):
        robot = Mock()
        robot.service.return_value = False
        camera = Mock()
        camera.take.side_effect = [[NO_ENTRY], [GO]]
        worker = Mock()
        worker.submit.side_effect = lambda fn, frame, **kw: Mock(**{"result.return_value": [frame]})
        args = SimpleNamespace(headless=True, imgsz=320)
        with (patch("builtins.print") as output,
              patch("robot_pi.detections_from_result", side_effect=lambda hits, names: hits)):
            run(robot, CommandPolicy("F"), camera, Mock(), {}, worker, args)
        robot.send.assert_called_once_with("S")
        camera.clear.assert_called_once()
        self.assertIn("No Entry not confirmed", output.call_args.args[0])
        self.assertIn("restart the controller and show Go Ahead", output.call_args.args[0])

    def run_turn(self, mapping, sign, direction):
        link = ArduinoLink(None, turn_map=mapping)
        port = link.serial = Mock(in_waiting=0)
        clock = 0
        writes = []
        contact = []
        turning = False
        in_flight = Future()
        post_turn_seen = False

        def write(byte):
            nonlocal turning
            writes.append(byte)
            contact.append(clock)
            if byte == direction.encode():
                turning = True
            if byte == b"F":
                self.assertFalse(turning)
                if direction.encode() in writes:
                    self.assertTrue(post_turn_seen)
            port.read.return_value = byte
            return 1

        def advance(seconds):
            nonlocal clock, turning
            clock += seconds
            if turning and clock >= 1.08:
                port.in_waiting = 1
                port.read.return_value = direction.lower().encode()
                turning = False
                in_flight.set_result([[]])

        def predict(fn, frame, **kwargs):
            if turning:
                return in_flight
            future = Future()
            future.set_result([frame])
            return future

        def read(size):
            port.in_waiting = 0
            return port.read.return_value

        port.write.side_effect = write
        port.read.side_effect = read
        camera = Mock()
        frames = iter([[GO]] * 4 + [[sign]] * 3 + [[], [STOP]] + [[NO_ENTRY]] * 3)

        def take():
            nonlocal post_turn_seen
            if turning:
                return [GO]
            if in_flight.done():
                post_turn_seen = True
            return next(frames)

        camera.take.side_effect = take
        args = SimpleNamespace(headless=True, imgsz=320)
        with (patch("builtins.print") as output,
              patch("robot_pi.time.monotonic", side_effect=lambda: clock),
              patch("robot_pi.time.sleep", side_effect=advance),
              patch("robot_pi.detections_from_result", side_effect=lambda hits, names: hits)):
            run(link, CommandPolicy(), camera, Mock(), {}, Mock(submit=predict), args)
        messages = [call.args[0] for call in output.call_args_list]
        self.assertIn(f"Turn {sign.label.removeprefix('turn_')} -> CMD {direction}", messages)
        self.assertIn("No Entry confirmed", messages[-1])
        self.assertIn("restart the controller and show Go Ahead", messages[-1])
        first = next(i for i, text in enumerate(messages) if "go_ahead 1/3" in text)
        self.assertLess(first, messages.index("CMD F"))
        self.assertTrue(output.call_args_list[first].kwargs["flush"])
        self.assertEqual(b"".join(writes).replace(b"H", b""), f"FB{direction}FSN".encode())
        # Check heartbeat spacing throughout each turn, regardless of its duration.
        self.assertIn(b"H", writes)
        self.assertLessEqual(max(b - a for a, b in zip(contact, contact[1:])), 0.17)
        self.assertEqual(camera.clear.call_count, 7)


if __name__ == "__main__":
    unittest.main()
