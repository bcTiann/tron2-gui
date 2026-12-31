"""Official mobile dual-arm feedback and commands (LimX SDK 3.6.13–17)."""

from math import isfinite
from threading import Event, Lock, Thread
from time import monotonic, time

from websocket import WebSocketException

from .handoff import local_drive_guard, operator_token, stop_sender

LIFT = "request_get_lifter_position"
BASE = "request_chassis_state"


def unpack(title, packet, accid):
    if not isinstance(packet, dict) or packet.get("accid") != accid:
        raise ValueError("Device identity missing or mismatched")
    data = packet.get("data")
    if not isinstance(data, dict):
        raise TypeError("Missing payload")
    result = data.get("result")
    if result != "success":
        return {"status": "empty" if result == "fail_no_data" else "rejected"}
    if title == LIFT:
        values = {"mm": data.get("position")}
        for key in ("velocity", "travel"):
            if key in data:
                values[key] = data[key]
    elif title == BASE:
        if "linear_x" in data or "angular_z" in data:
            values = {"vx": data.get("linear_x"), "wz": data.get("angular_z")}
        else:
            pair = data.get("data")
            if not isinstance(pair, list) or len(pair) != 2:
                raise ValueError("Missing chassis feedback")
            values = {"vx": pair[0], "wz": pair[1]}
    else:
        raise ValueError("Unsupported request")
    stamp = data.get("timestamp")
    if not all(type(n) in (int, float) and isfinite(n) for n in (*values.values(), stamp)):
        raise ValueError("Invalid timestamp or reading")
    if title == LIFT:
        if "travel" in values and (values["travel"] <= 0 or not 0 <= values["mm"] <= values["travel"]):
            raise ValueError("Height outside reported travel")
        if data.get("at_limit") in ("lower", "upper"):
            values["limit"] = data["at_limit"]
    return {"status": "ok", "stamp": stamp, **values}


class Telemetry:
    """One worker per connection. Never block the main joint feedback loop."""

    def __init__(self):
        self.lock = Lock()
        self.latest = {}
        self.clocks = {}

    def sample(self, client, name, title):
        try:
            packet = client.request(title, {}, timeout_sec=0.4)
            row = unpack(title, packet, client.accid)
        except TimeoutError:
            row = {"status": "timeout"}
        except (TypeError, ValueError, OverflowError):
            row = {"status": "invalid"}
        except (RuntimeError, OSError, WebSocketException):
            row = {"status": "lost"}
        now = monotonic()
        with self.lock:
            if row["status"] == "ok":
                stamp = row.pop("stamp")
                previous, changed = self.clocks.get(name, (None, now))
                if previous is not None and stamp < previous:
                    row = {"status": "invalid"}
                elif stamp != previous:
                    self.clocks[name] = (stamp, now)
                else:
                    now = changed
            self.latest[name] = now, row

    def run(self, client, stop):
        while not stop.is_set():
            self.sample(client, "lift", LIFT)
            if stop.is_set():
                return
            self.sample(client, "base", BASE)
            if stop.wait(0.12):
                return

    def snapshot(self):
        with self.lock:
            now = monotonic()
            return {
                key: row if now - when < 0.75 else {"status": "stale"}
                for key, (when, row) in self.latest.items()
            }


DRIVE = "request_chassis_move"
POSITION = "request_set_lifter_position"
VELOCITY = "request_set_lifter_velocity"
ZERO = {"x": 0.0, "y": 0.0, "yaw": 0.0}
LEASE = 0.22


def number(x):
    return type(x) in (float, int) and abs(x) < 1e12


def command(kind, payload, lift):
    """SDK §3.6.13, 14, 17. Keep trajectory generation and saturation on the controller."""
    if not isinstance(payload, dict) or not all(number(x) for x in payload.values()):
        raise ValueError("invalid")
    if kind == "drive":
        if payload.keys() != ZERO.keys() or max(map(abs, payload.values())) > 1 or payload == ZERO:
            raise ValueError("invalid")
        return DRIVE, dict(payload)
    if kind not in ("position", "velocity") or payload.keys() != {kind, "duration"}:
        raise ValueError("invalid")
    duration = payload["duration"]
    if type(duration) is not int or not 0 <= duration <= 2_147_483_647:
        raise ValueError("duration")
    if kind == "position":
        if not 0 <= payload[kind] <= lift.get("travel", -1):
            raise ValueError("travel")
        return POSITION, dict(payload)
    if duration == 0:
        raise ValueError("duration")
    return VELOCITY, dict(payload)


def mount_retraction(readings):
    """Update the scene when height is known, independently of arm feedback."""
    lift = readings.get("lift", {})
    if lift.get("status") != "ok" or "travel" not in lift or "mm" not in lift:
        return None
    mm = round(lift["travel"] - lift["mm"])
    return mm if 0 <= mm <= 611 else None


class MobileControl:
    """One operator in High Level Dev. Queued commands are discarded on disconnect."""

    def __init__(self, args, telemetry, present, stop):
        self.args, self.telemetry, self.present, self.stop = args, telemetry, present, stop
        self.lock, self.wake = Lock(), Event()
        self.mode, self.checked = "checking", None
        self.driving = self.lifting = False
        self.held = self.pending = None
        self.zero_requested = False
        self.result = ""
        self.serial = 0
        self.drive_guard = None
        self.can_pair = bool(operator_token(getattr(args, "robot_id", None)))
        self.paired = self.can_pair
        self.sender_status = ""
        self.waiting = False

    def check_mode(self):
        from .trial import controller_info

        while not self.stop.is_set():
            try:
                info = controller_info(self.args)
                ok = (
                    info.get("sn") == self.args.robot_id
                    and info.get("working_mode") == "developer_mode"
                    and info.get("working_mode_valid") is True
                    and info.get("robot_state") in ("ST_DEVED", "ST_HOLDING")
                )
                mode = "dev" if ok else "not_dev"
            except (OSError, ValueError, TypeError, AttributeError):
                mode = "unknown"
            with self.lock:
                self.mode, self.checked = mode, monotonic()
                if mode != "dev":
                    self._clear_commands()
            self.stop.wait(0.6)

    def ready(self):
        return (
            not self.stop.is_set()
            and self.present()
            and self.mode == "dev"
            and self.checked is not None
            and monotonic() - self.checked < 1.6
        )

    def arm_ready(self):
        """Do not hand the transport to an arm job while a platform request is in flight."""
        with self.lock:
            return bool(
                self.ready() and not self.held and not self.pending
                and not self.driving and not self.lifting and not self.zero_requested and not self.waiting
            )

    def state(self):
        with self.lock:
            return {
                "mode": self.mode,
                "ready": self.ready(),
                "driving": self.driving,
                "lifting": self.lifting,
                "result": self.result,
                "serial": self.serial,
                "canPair": self.can_pair,
                "paired": self.paired,
                "sender": self.sender_status,
                "taking": self.waiting,
                "stopping": self.zero_requested,
            }

    def _clear_commands(self):
        self.held = self.pending = None
        self.wake.set()

    def cancel_input(self):
        with self.lock:
            self._clear_commands()

    def _interrupt(self):
        # Called under self.lock. A slow or missing bridge never delays SDK zero.
        if not self.paired or self.waiting:
            return
        self.waiting = self.zero_requested = True
        self.sender_status = "waiting"

        def request():
            confirmed = stop_sender(self.args.robot_id)
            guard = None
            if confirmed is not False:
                try:
                    guard = local_drive_guard(self.args.robot_id)
                    confirmed = confirmed or guard is not None
                except OSError:
                    confirmed = False
            with self.lock:
                if guard is not None:
                    if self.held and self.ready():
                        self.drive_guard = guard
                    else:
                        guard.close()
                        self.held = None
                self.waiting = False
                self.sender_status = "idle" if confirmed else "unconfirmed"
                if not confirmed:
                    self.held = None
                # Also stop after any automatic packet already in flight.
                if self.ready():
                    self.zero_requested = True
                self.wake.set()

        Thread(target=request, name="chassis-stop", daemon=True).start()

    def handle(self, message):
        if not isinstance(message, dict):
            return
        op = message.get("op")
        with self.lock:
            if op == "stop":
                self.held = self.pending = None
                if self.ready():
                    self.zero_requested = True
                    self._interrupt()
                elif self.paired:
                    self._interrupt()
                    self.zero_requested = self.driving
                    self.result = "localStop"
                self.wake.set()
                return
            if op == "cancel" or not self.ready():
                self._clear_commands()
                return
            if op == "release":
                self.held = None
                self.wake.set()
                return
            # The GUI is loopback-only. Discard delayed or replayed browser events.
            stamp = message.get("sent")
            if type(stamp) is not int or abs(int(time() * 1000) - stamp) > LEASE * 1000:
                self._clear_commands()
                return
            if ((self.zero_requested or self.waiting) and op != "renew") or self.lifting or self.pending:
                return
            if op not in ("drive", "position", "velocity", "renew"):
                return
            token = message.get("serial")
            if type(token) is not int:
                return
            if op == "renew":
                if self.held and token == self.serial and monotonic() < self.held[1]:
                    self.held = (self.held[0], monotonic() + LEASE)
                return
            if self.driving or self.held or token != self.serial + 1:
                return
            self.serial = token
            row = self.telemetry.snapshot().get("base" if op == "drive" else "lift", {})
            if row.get("status") != "ok":
                self.result = "stale"
                return
            try:
                title, data = command(op, message.get("data"), row)
            except ValueError as exc:
                self.result = str(exc)
                return
            self.result = ""
            if title == DRIVE:
                self._interrupt()
                self.held = (data, monotonic() + LEASE)
            else:
                self.pending = (title, data, monotonic() + LEASE)
            self.wake.set()

    @staticmethod
    def call(client, title, data, timeout):
        reply = client.request(title, data, timeout_sec=timeout)
        if reply.get("accid") != client.accid:
            raise ValueError("identity")
        result = reply["data"]["result"]
        if result != "success":
            raise ValueError(str(result)[:80])

    def run(self, client):
        Thread(target=self.check_mode, name="mobile-mode", daemon=True).start()
        timeout = 0.1
        try:
            while not self.stop.is_set():
                self.wake.wait(timeout)
                timeout = 0.1
                self.wake.clear()
                started = monotonic()
                with self.lock:
                    if not self.ready():
                        self._clear_commands()
                        self.wake.clear()
                    readings = self.telemetry.snapshot()
                    if self.held and (
                        started >= self.held[1] or readings.get("base", {}).get("status") != "ok"
                    ):
                        self._clear_commands()
                        self.result = "stale"
                    if self.drive_guard is not None and not self.held and not self.driving and not self.zero_requested:
                        self.drive_guard.close()
                        self.drive_guard = None
                    if self.waiting and not self.zero_requested:
                        continue
                    if self.zero_requested:
                        title, data = DRIVE, ZERO
                    elif self.held:
                        title, data = DRIVE, self.held[0]
                        self.driving = True
                    elif self.driving:
                        self.zero_requested = True
                        title, data = DRIVE, ZERO
                    elif self.pending:
                        title, data, until = self.pending
                        self.pending = None
                        if started > until or readings.get("lift", {}).get("status") != "ok":
                            self.result = "stale"
                            continue
                        self.lifting = True
                    else:
                        continue
                try:
                    reply_timeout = 0.16 if title == DRIVE else max(15.0, data["duration"] / 1000 + 5)
                    self.call(client, title, data, reply_timeout)
                    with self.lock:
                        if title != DRIVE:
                            self.result = "accepted"
                        elif data is ZERO:
                            self.driving = self.zero_requested = False
                            if not self.held and self.drive_guard is not None:
                                self.drive_guard.close()
                                self.drive_guard = None
                            if self.result in ("stopUnknown", "localStop"):
                                self.result = ""
                            if self.waiting or self.held:
                                self.wake.set()
                except (
                    RuntimeError,
                    OSError,
                    ValueError,
                    KeyError,
                    TypeError,
                    AttributeError,
                    WebSocketException,
                ) as exc:
                    with self.lock:
                        self._clear_commands()
                        self.result = (
                            "stopUnknown"
                            if data is ZERO
                            else (str(exc)[:80] if isinstance(exc, ValueError) else "unknown")
                        )
                        if data is ZERO:
                            self.driving = self.zero_requested = False
                finally:
                    if title != DRIVE:
                        with self.lock:
                            self.lifting = False
                if self.driving:
                    timeout = max(0.0, started + 0.025 - monotonic())
        finally:
            if self.driving or self.zero_requested:
                try:
                    self.call(client, DRIVE, ZERO, 0.2)
                except (
                    RuntimeError,
                    OSError,
                    ValueError,
                    KeyError,
                    TypeError,
                    AttributeError,
                    WebSocketException,
                ):
                    self.result = "stopUnknown"
                finally:
                    self.driving = False
            self.cancel_input()
            if self.drive_guard is not None:
                self.drive_guard.close()
                self.drive_guard = None
