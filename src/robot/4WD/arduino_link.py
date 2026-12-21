"""Single outstanding command at a time on the Pi/Uno serial link."""

import time


BAUD_RATE = 115200
HEARTBEAT_SEC = 0.15  # Uno watchdog: 500 ms
ACK_TIMEOUT_SEC = 0.3
TURN_TIMEOUT_SEC = 5.0
DRY_TURN_SEC = 1.08  # 80 ms settling, 900 ms pivot, 100 ms coast.
TEST_FORWARD_SEC = 1.0
TURN_MAPS = {"swapped": {"L": "R", "R": "L"}, "direct": {"L": "L", "R": "R"}}
DEFAULT_TURN_MAP = "swapped"


class ArduinoLink:
    def __init__(self, port: str | None, *, turn_map: str = DEFAULT_TURN_MAP) -> None:
        self.serial = None
        self.turn_commands = TURN_MAPS[turn_map]
        self.last_contact = 0.0
        self.maneuver_started = 0.0
        self.completion = ""
        if port:
            import serial

            self.serial = serial.Serial(port, BAUD_RATE, timeout=ACK_TIMEOUT_SEC,
                                        write_timeout=0.2)

    def start(self) -> str:
        if self.serial is None:
            print("Dry run: commands printed, timed maneuvers simulated.")
            state = "I"
        else:
            time.sleep(2.0)  # Opening the port resets an Uno.
            self.serial.reset_input_buffer()
            self._write("?")
            state = self._expect("ISN")
        if state != "N":
            self.send("V")  # Older controllers cannot safely resume from a fresh frame.
        return state

    def _write(self, command: str) -> None:
        if self.serial is not None and self.serial.write(command.encode("ascii")) != 1:
            raise OSError("Incomplete Arduino write")
        self.last_contact = time.monotonic()

    def _expect(self, allowed: str) -> str:
        reply = self.serial.read(1)
        if not reply or reply not in allowed.encode("ascii"):
            raise RuntimeError(f"Expected Arduino reply from {allowed!r}, got {reply!r}")
        return reply.decode("ascii")

    def send(self, command: str) -> None:
        # Keep the policy, display and calibration in the robot's frame of reference.
        # Only translate at the serial boundary, including the expected reply.
        requested = command
        command = self.turn_commands.get(requested, requested)
        if command in ("L", "R", "T"):
            self.maneuver_started = time.monotonic()
            self.completion = command.lower()
        self._write(command)
        if self.serial is not None:
            # A pivot may complete while a stop is crossing the serial link.
            # Consume only its matching completion, and still require the stop echo.
            if command in ("S", "N") and self.completion:
                if self._expect(command + self.completion) != command:
                    self._expect(command)
            else:
                self._expect(command)
        if command in ("S", "N"):
            self.completion = ""
        if requested in self.turn_commands:
            direction = "left" if requested == "L" else "right"
            print(f"Turn {direction} -> CMD {command}", flush=True)
        else:
            print(f"CMD {command}", flush=True)

    def service(self, state: str) -> bool:
        """Feed the watchdog; require the corresponding lowercase completion byte."""
        now = time.monotonic()
        timed = state in ("L", "R", "T")
        elapsed = now - self.maneuver_started
        if timed and elapsed >= TURN_TIMEOUT_SEC:
            raise TimeoutError("Arduino maneuver timed out")
        if self.serial is None:
            duration = TEST_FORWARD_SEC if state == "T" else DRY_TURN_SEC
            if timed and elapsed >= duration:
                self.completion = ""
                return True
            return False
        if self.serial.in_waiting:
            if not timed:
                raise RuntimeError(f"Unexpected Arduino status: {self.serial.read(1)!r}")
            self._expect(self.turn_commands.get(state, state).lower())
            # Even the shortest allowed pivot contains both 220 ms ramps.
            if elapsed < (0.95 if state == "T" else 0.55):
                raise RuntimeError("Premature Arduino maneuver completion")
            self.completion = ""
            return True
        if (timed or state in ("F", "D")) and now - self.last_contact >= HEARTBEAT_SEC:
            self._write("H")
        return False

    def close(self) -> None:
        if self.serial is not None:
            try:
                self._write("X")  # Disable motion without releasing Hinto.
                self.serial.flush()
            finally:
                self.serial.close()
