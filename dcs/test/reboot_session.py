"""Run both reboot directions against a private Linux pseudo-terminal."""
import os
from pathlib import Path
import select
import subprocess
import tempfile
import time


def basic(first, second):
    data = bytes([8, 1, 0, 2, first, second])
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
        assert (work / "events.csv").read_text().count(",session_reset,") == 2
    os.close(master)
    os.close(slave)
    print("PASS: reboot session recovery")


if __name__ == "__main__":
    main()
