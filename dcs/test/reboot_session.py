"""Test reboot and late heater startup on a private Linux pseudo-terminal."""
import os
from pathlib import Path
import select
import subprocess
import tempfile
import time


def basic(first, second):
    return packet(1, bytes([first, second]))


def packet(kind, payload):
    data = bytes([8, kind, 0, len(payload)]) + payload
    a, b = 170, 0
    for value in data:
        a = (a + value) % 255
        b = (b + a) % 255
    x = 255 - (a + b) % 255
    return data + bytes([x, 255 - (a + x) % 255])


def exercise(proc, port):
    serial = bytearray()
    console = bytearray()
    probes = prompts = 0
    corrupt = [1, 3]
    inbound_ack = outbound = False
    deadline = time.monotonic() + 40
    while proc.poll() is None:
        assert time.monotonic() < deadline, (probes, prompts, console[-500:])
        ready, _, _ = select.select([port, proc.stdout], [], [], 0.2)
        if port in ready:
            serial.extend(os.read(port, 4096))
        while len(serial) >= 4:
            size = 6 + int.from_bytes(serial[2:4], "big")
            if serial[0] in (6, 21):
                size = 2
            if len(serial) < size:
                break
            frame = bytes(serial[:size])
            del serial[:size]
            if size == 2:
                continue
            if frame == basic(3, 26):
                inbound_ack = True
                os.write(port, b"\x06\x00")
            elif frame == basic(26, 0):
                outbound = True
                os.write(port, b"\x06\x00" + basic(3, 26))
            else:
                if frame[:4] == b"\x08\x03\x00\x00":
                    if corrupt:
                        os.write(port, bytes([21, corrupt.pop(0)]))
                        continue
                    probes += 1
                # Simulate a Basic-only SGD during each discovery.
                os.write(port, b"\x15\x06")
        if proc.stdout in ready:
            console.extend(os.read(proc.stdout.fileno(), 4096))
            if b"enter choice: " in console:
                console.clear()
                prompts += 1
                assert probes == prompts, (probes, prompts)
                if prompts == 1:
                    os.write(port, basic(26, 0))
                elif prompts == 2:
                    proc.stdin.write(b"B\nSOFT\n")
                    proc.stdin.flush()
                else:
                    proc.stdin.write(b"q\n")
                    proc.stdin.flush()
    assert proc.returncode == 0 and inbound_ack and outbound and prompts == 3, console[-500:]


def exercise_discovery(proc, port, late):
    """Simulate a late SGD or one corrupted startup Device Information request."""
    serial = bytearray()
    online = not late
    offline = []
    seen = []
    deadline = time.monotonic() + 45
    while proc.poll() is None:
        assert time.monotonic() < deadline, seen
        ready, _, _ = select.select([port, proc.stdout], [], [], 0.2)
        if proc.stdout in ready:
            os.read(proc.stdout.fileno(), 4096)
        if port not in ready:
            continue
        serial.extend(os.read(port, 4096))
        while len(serial) >= 2:
            if serial[0] in (6, 21):
                del serial[:2]
                continue
            if len(serial) < 4:
                break
            size = 6 + int.from_bytes(serial[2:4], "big")
            if len(serial) < size:
                break
            kind, payload = serial[1], bytes(serial[4:size-2])
            del serial[:size]
            if kind == 1 and payload[0] == 18:
                online = True
            if not online:
                offline.append((kind, payload))
                continue
            seen.append((kind, payload[:2]))
            reply = b""
            if kind == 1:
                assert payload[0] == 18, seen
                reply = basic(19, 1)
            elif kind == 3 and payload:
                assert payload == bytes([24, 0])
                reply = packet(3, bytes([25, 5]))
            elif kind == 2 and payload:
                if payload == bytes([1, 1]):
                    if not late and seen.count((2, payload)) == 1:
                        os.write(port, bytes([21, 3]))
                        continue
                    reply = packet(2, bytes([1, 129]) + bytes(14))
                else:
                    reply = packet(2, bytes([payload[0], payload[1] | 128, 1]))
            os.write(port, bytes([6, 0]) + reply)
            if (2, bytes([3, 3])) in seen and (2, bytes([2, 0])) in seen:
                proc.stdin.write(b"q\n")
                proc.stdin.flush()
    assert proc.returncode == 0
    if late:
        assert offline == ([(3, b"")] * 4 + [(3, bytes([24, 0]))] * 4 +
                           [(2, b"")] * 4), offline
    assert seen.count((2, bytes([1, 1]))) == (1 if late else 2), seen
    for expected in [(3, b""), (3, bytes([24, 0])), (2, b""), (2, bytes([2, 0]))]:
        assert seen.count(expected) == 1, seen


def main():
    root = Path(__file__).resolve().parents[1]
    master, slave = os.openpty()
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        # Only the temporary build uses this private port. Never open a real adapter.
        source = (root / "controller/main.cpp").read_text()
        assert 'sp("/dev/ttyUSB0")' in source
        main_cpp = work / "main.cpp"
        main_cpp.write_text(source.replace("/dev/ttyUSB0", os.ttyname(slave)))
        files = list((root / "cta2045").rglob("*.cpp"))
        files.extend(p for p in (root / "controller").glob("*.cpp") if p.name != "main.cpp")
        subprocess.run(["g++", "-std=c++11", "-pthread", "-Wno-deprecated-declarations",
                        "-I", root, "-I", root / "third_party", "-I", root / "controller",
                        main_cpp, *files, "-o", work / "controller"], cwd=work, check=True)
        env = {k: v for k, v in os.environ.items() if not k.startswith("CTA_")}
        env["CTA_EVENT_LOG_PATH"] = str(work / "events.csv")
        with subprocess.Popen([work / "controller"], cwd=work, env=env, stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as proc:
            try:
                exercise(proc, master)
            finally:
                if proc.poll() is None:
                    proc.kill()
        startup = (work / "events.csv").read_text()
        assert startup.count(",session_reset,") == 2
        assert startup.count(",discovery_retry,") == 2
        assert (work / "events.csv").read_text().count(",communication_summary,") == 3
        schedule = work / "schedule.csv"
        original = "time,command,argument,event_id,value,units,efficiency\n4102444800,s,1,future,,,\n"
        schedule.write_text(original)
        for late in (False, True):
            path = work / ("late.csv" if late else "information.csv")
            env["CTA_EVENT_LOG_PATH"] = str(path)
            with subprocess.Popen([work / "controller", "--schedule", "--outside-comm=manual",
                                   "--simple-time-sync=manual"], cwd=work, env=env, stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as proc:
                try:
                    exercise_discovery(proc, master, late)
                finally:
                    if proc.poll() is None:
                        proc.kill()
            assert schedule.read_text() == original
            if not late:
                assert path.read_text().count(",discovery_retry,internal,device_information,") == 1
                print("PASS: Device Information retry without UTC replay")
        events = (work / "late.csv").read_text()
        retries = [line for line in events.splitlines() if ",discovery_retry," in line]
        assert len(retries) == 9, retries
        for line in retries:
            delay = int(line.split("delay_ms=")[1].split(",")[0].strip('"'))
            assert 100 <= delay <= 2000, line
        assert ",rediscovery_completed,internal,rediscovery,success," in events
        assert ",session_reset," not in events and schedule.read_text() == original
        print("PASS: automatic rediscovery and schedule preservation")
    os.close(master)
    os.close(slave)
    print("PASS: reboot session recovery")


if __name__ == "__main__":
    main()
