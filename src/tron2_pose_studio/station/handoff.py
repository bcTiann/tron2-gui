"""Optional stop-only HTTP hook. Never send SDK credentials to a bridge."""

import json
import os
from http.client import HTTPConnection, HTTPException


def local_drive_guard(robot_id):
    """A local owner holds this descriptor until its last velocity packet."""
    import fcntl
    import re
    from pathlib import Path

    if os.environ.get("TRON2_STOP_TOKEN") or not re.fullmatch(r"DACH_TRON2B_[A-Za-z0-9_-]+", robot_id):
        return None
    path = Path.home() / ".config/tron2-stop" / (robot_id + ".drive")
    guard = path.open("a")
    try:
        fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        guard.close()
        raise
    return guard


def operator_token(robot_id):
    """Optional private, per-device pairing on the operator workstation."""
    import re
    from pathlib import Path

    if token := os.environ.get("TRON2_STOP_TOKEN"):
        return token
    if not isinstance(robot_id, str) or not re.fullmatch(r"DACH_TRON2B_[A-Za-z0-9_-]+", robot_id):
        return None
    path = Path.home() / ".config/tron2-stop" / (robot_id + ".token")
    try:
        if path.is_symlink() or path.stat().st_mode & 0o077:
            raise PermissionError("Expected a private operator token file (0600)")
        token = path.read_text().strip()
    except FileNotFoundError:
        return None
    if not re.fullmatch(r"[0-9a-f]{64}", token):
        raise ValueError("Invalid operator token file")
    return token


def stop_sender(robot_id):
    """Only acknowledge the matching robot after its automatic sender has exited."""
    conn = None
    try:
        port = int(os.environ.get("TRON2_STOP_PORT", "48736"))
        if not 1 <= port <= 65535:
            return False
        conn = HTTPConnection("127.0.0.1", port, timeout=1.0)
        token = operator_token(robot_id)
        if not token:
            return False
        conn.request("POST", "/drive/stop", json.dumps({"robot_id": robot_id}),
                     {"Authorization": f"Bearer {token}", "Content-Type": "application/json"})
        response = conn.getresponse()
        if response.status != 200:
            return False
        data = json.loads(response.read(4096))
        return isinstance(data, dict) and data.get("robot_id") == robot_id and data.get("sending") is False
    except ConnectionRefusedError:
        # Only local file pairing can establish absence via the ownership lock.
        return False if os.environ.get("TRON2_STOP_TOKEN") else None
    except (OSError, ValueError, HTTPException, KeyError):
        return False
    finally:
        if conn:
            conn.close()
