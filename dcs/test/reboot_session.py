"""Test reboot and late heater startup on a private Linux pseudo-terminal."""
import csv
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


def exercise_discovery(proc, port, late, schedule):
    """Simulate a late SGD or one corrupted startup Device Information request."""
    serial = bytearray()
    online = not late
    offline = []
    seen = []
    advanced = []
    deadline = time.monotonic() + (110 if late else 45)
    state_query = (1, bytes([18, 0]))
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
            # Stay silent through all four attempts of the first state poll.
            if (kind, payload) == state_query and offline.count(state_query) == 4:
                online = True
            if not online:
                offline.append((kind, payload))
                continue
            seen.append((kind, payload[:2]))
            if not late and seen.count(seen[-1]) == 1:
                if seen[-1] == (2, bytes([6, 0])):
                    # Make Shed due during the first Commodity Read. Even a
                    # missing ACK must yield to it before the temperature poll.
                    with schedule.open("a") as rows:
                        rows.write("1,s,0,between_polls,,,\n")
                    continue  # Lost ACK, no measurement yet.
                if seen[-1] in [(2, bytes([3, 4])), (1, bytes([18, 0]))]:
                    os.write(port, bytes([21, 3]))
                    continue
            reply = b""
            if kind == 1 and payload == bytes([1, 0]) and not late:
                assert seen[-2] == (2, bytes([6, 0])), seen
                reply = basic(3, 1)
            elif late and kind == 1 and payload == bytes([14, 1]):
                reply = basic(3, 14)
            elif kind == 1:
                assert payload[0] == 18, seen
                reply = basic(19, 1)
            elif kind == 3 and payload:
                assert payload == bytes([24, 0])
                reply = packet(3, bytes([25, 5]))
            elif kind == 2 and payload:
                if late and payload[:2] == bytes([2, 0]):
                    # UTC refresh follows rediscovery. Submit a fresh schedule row.
                    with schedule.open("a") as rows:
                        rows.write("1,a,10,blocked_advanced,20,0,\n1,o,0,after_start,,,\n")
                if payload[:2] == bytes([12, 0]):
                    assert not late, "Advanced Load Up sent with clear bit 6"
                    advanced.append("GET" if len(payload) == 2 else "SET")
                    assert advanced in (["SET"], ["SET", "GET"]), advanced
                    reply = packet(2, bytes([12, 128, 0]) if len(payload) > 2 else
                                   bytes([12, 128, 0, 0, 10, 0, 20, 0]))
                elif payload[:2] == bytes([6, 0]):
                    reply = packet(2, bytes([6, 128, 0, 0]) + bytes(12))
                    # A repeated reply must not publish another CSV row.
                    reply += reply
                elif payload[:2] == bytes([3, 4]):
                    reply = packet(2, bytes([3, 132, 0, 0, 1, 0, 0, 20]))
                elif payload == bytes([1, 1]):
                    if not late and seen.count((2, payload)) == 1:
                        os.write(port, bytes([21, 3]))
                        continue
                    info = bytearray(16)
                    info[:2] = bytes([1, 129])
                    if not late:
                        info[14] = 0x40
                    reply = packet(2, bytes(info))
                else:
                    reply = packet(2, bytes([payload[0], payload[1] | 128, 1]))
            os.write(port, bytes([6, 0]) + reply)
            if (late and seen.count(state_query) >= 2 and (2, bytes([3, 4])) in seen) or (
                not late and advanced == ["SET", "GET"] and seen.count((1, bytes([18, 0]))) == 2
                and seen.count((2, bytes([3, 4]))) == 2
            ):
                proc.stdin.write(b"q\n")
                proc.stdin.flush()
    assert proc.returncode == 0
    if not late:
        first_poll = seen.index((2, bytes([6, 0])))
        assert seen[first_poll + 1] == (1, bytes([1, 0])), seen
        assert seen.count((1, bytes([1, 0]))) == 1
    if late:
        assert offline == ([(3, b"")] * 4 + [(3, bytes([24, 0]))] * 4 +
                           [(2, b"")] * 4 + [(1, bytes([1, 0]))] + [state_query] * 4), offline
        assert seen[:5] == [state_query, (3, b""), (3, bytes([24, 0])),
                            (2, b""), (2, bytes([1, 1]))], seen
        for expected in [(2, bytes([3, 3])), (1, bytes([14, 1])),
                         (2, bytes([6, 0])), (2, bytes([3, 4]))]:
            assert seen.count(expected) == 1, seen
    assert seen.count((2, bytes([1, 1]))) == (1 if late else 2), seen
    for expected in [(3, b""), (3, bytes([24, 0])), (2, b""), (2, bytes([2, 0]))]:
        assert seen.count(expected) == 1, seen


def check_interactive_commands(work, port, env):
    start = bytes.fromhex("04 00 00 00 00 2A 00 00 00 00 00 3C 4B")
    cycling = [
        ("42 60 75", "automatic", b""),
        ("1\n42 60 75 5", "automatic", bytes([5])),
        ("1\n42 60 75 0 2", "automatic", bytes([0, 2])),
        ("42 60 75 0 0 30", "automatic", bytes([0, 0, 255, 30])),
        ("2\n42 60 75", "legacy", bytes([0, 0, 255])),
        ("2\n42 60 75 4 5", "legacy", bytes([4, 5, 255])),
        ("3\n42 60 75", "full", bytes([0, 0, 255, 60])),
        ("3\n42 60 75 2 3 30", "full", bytes([2, 3, 255, 30])),
    ]
    starts = 0
    # Each tuple is one manual action, bit number, SET status, observed value and verification.
    # None withholds the SET reply or truncates the Device Information bitmap.
    cases = [(action, bit, 0, int(action == "v"), "match")
             for bit in range(9) for action in ("v", "x")]
    cases += [("v", 8, 0, 0, "mismatch"), ("x", 3, 2, 1, "mismatch"),
              ("v", 6, None, 1, "match"), ("x", 6, 0, None, "unavailable")]
    # Deliberately vary the pre-write bitmap independently of previous readbacks.
    snapshots = [(0, 1 << bit) if action == "v" else (1 << bit, 0)
                 for action, bit, *_ in cases[:18]]
    snapshots[0] = (0x80000102, 0x05)  # Match plus unrelated and reserved changes.
    snapshots += [(0, 8), (8, 8), (None, 64), (64, None)]
    path = work / "capability.csv"
    serial = bytearray()
    writes = reads = 0
    with (work / "capability.log").open("wb") as log, subprocess.Popen(
            [work / "controller", "--outside-comm=manual", "--simple-time-sync=manual"],
            cwd=work, env=dict(env, CTA_EVENT_LOG_PATH=str(path)),
            stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT) as proc:
        try:
            invalid = "version\nxray\nv 6\nx\n\nv\n9\nx\n31\nv\n-1\nx\n1 2\nv\nabc\nx\n06\n"
            commands = "".join(f"{action}\n{bit}\n" for action, bit, *_ in cases)
            invalid_cycling = "y\n\ny\n4\ny\n2\n42 60 75 0 0 30\ny\n3\n42 60 75 0 0 0\n"
            cycle_commands = "".join(f"y\n{entry}\n" for entry, _, _ in cycling)
            proc.stdin.write((invalid_cycling + cycle_commands + invalid + commands + "a\nv\n6").encode())
            proc.stdin.flush()
            proc.stdin.close()  # An incomplete final selection must not write.
            deadline = time.monotonic() + 40
            while proc.poll() is None:
                assert time.monotonic() < deadline, (writes, reads)
                if not select.select([port], [], [], 0.2)[0]:
                    continue
                serial.extend(os.read(port, 4096))
                while len(serial) >= 4:
                    if serial[0] in (6, 21):
                        del serial[:2]
                        continue
                    size = 6 + int.from_bytes(serial[2:4], "big")
                    if len(serial) < size:
                        break
                    kind, payload = serial[1], bytes(serial[4:size-2])
                    if kind == 2 and payload[:2] == bytes([4, 0]):
                        assert serial[:size] == packet(2, start + cycling[starts][2]), payload
                        starts += 1
                    del serial[:size]
                    reply = b""
                    if kind == 3 and payload:
                        reply = packet(3, bytes([25, 5]))
                    elif kind == 2 and payload[:2] == bytes([4, 0]):
                        reply = packet(2, bytes([4, 128, 6]))
                    elif kind == 1:
                        reply = basic(19, 1) if payload[0] == 18 else basic(3, payload[0])
                    elif kind == 2 and payload[:2] == bytes([1, 3]):
                        assert reads == 2 * writes + 2  # Startup, then baseline before every write.
                        action, bit, status, _, _ = cases[writes]
                        assert payload == bytes([1, 3, bit, int(action == "v")])
                        writes += 1
                        if status is not None:
                            reply = packet(2, bytes([1, 131, status]))
                    elif kind == 2 and payload == bytes([1, 1]):
                        assert reads in (2 * writes, 2 * writes + 1)
                        bitmap = snapshots[(reads - 1) // 2][(reads - 1) % 2] if reads else 0
                        info = bytes([1, 129]) + bytes(9)
                        if bitmap is None:
                            info += bytes(3)
                        else:
                            info += bitmap.to_bytes(4, "big")
                        reply = packet(2, info)
                        reads += 1
                    elif kind == 2 and payload:
                        assert payload[:2] != bytes([12, 0]), "stale Advanced Load Up permission"
                        reply = packet(2, bytes([payload[0], payload[1] | 128, 1]))
                    os.write(port, bytes([6, 0]) + reply)
        finally:
            if proc.poll() is None:
                proc.kill()
    assert proc.returncode == 0 and writes == len(cases) and reads == 2 * writes + 1
    with path.open(newline="") as source:
        rows = list(csv.DictReader(source))
    assert starts == len(cycling)
    for event in ("command_sent", "command_completed"):
        commands = [r for r in rows if r["event"] == event and r["command"] == "start_cycling"]
        assert len(commands) == len(cycling)
        for row, (_, mode, suffix) in zip(commands, cycling):
            assert f"format={mode}, payload_length={len(start + suffix)}" in row["details"]
            if event == "command_completed":
                assert row["result"] == "other_error"
    print("PASS: automatic, legacy 16 and full 17 cycling frames, input validation and no replay")
    sets = [r for r in rows if r["event"] == "command_completed"
            and r["command"] == "set_capability_bit"]
    assert len(sets) == len(cases)
    baselines = [r for r in rows if r["event"] == "query_completed"
                 and r["source"] == "capability_baseline"]
    assert len(baselines) == len(cases)
    for row, (action, bit, status, _, _) in zip(sets, cases):
        assert row["result"] == {0: "success", 2: "bad_value", None: "timeout"}[status], row
        assert row["argument"] == f"bit={bit}, action=" + ("enable" if action == "v" else "disable")
    checks = [r for r in rows if r["event"] == "verification_completed"
              and r["source"] == "capability_readback"]
    assert [r["result"] for r in checks] == [case[4] for case in cases], checks
    for row, (action, bit, _, observed, _) in zip(checks, cases):
        assert row["argument"] == f"bit={bit} requested=" + str(int(action == "v"))
        assert ("observed=" + str(observed) if observed is not None else
                "readback=invalid_response") in row["details"]
    for row, baseline, (before, after), (_, bit, *_) in zip(checks, baselines, snapshots, cases):
        details = row["details"]
        assert baseline["details"] in details
        if before is None or after is None:
            assert "other_bits=unavailable" in details and "other_mask=" not in details
            continue
        assert f"before=0x{before:08X} after=0x{after:08X}" in details
        changed = (before ^ after) & ~(1 << bit)
        assert f"other_mask=0x{changed:08X}" in details
        assert ("other_bits=changed" if changed else "other_bits=unchanged") in details
        assert f" bit{bit}=" not in details
    assert "bit1=1->0 bit2=0->1 bit8=1->0 bit31=1->0" in checks[0]["details"]
    console = (work / "capability.log").read_bytes()
    assert console.count(b"WARNING: Other bitmap bits changed") == 2
    assert b"Bit 8 (SGD Efficiency Level) 1->0" in console
    assert b"Advanced Load Up: capability_unknown" in console
    print("PASS: fresh bitmap comparisons, reserved changes, missing snapshots and independent SET outcomes")
    print("PASS: set/clear bits 0-8, invalid input cancellation, independent verification and no replay")


def check_scheduled_outcomes(work, port, env):
    ack = bytes([6, 0])
    damaged = bytearray(basic(3, 1))
    damaged[-1] ^= 1
    corrected = False
    replies = [ack + damaged, bytes([21, 3]), ack + basic(4, 5),
               b"", ack, bytes([21, 254])]
    expected = [
        ("ok", "application_acknowledged", "", ""),
        ("nak", "link_rejected", "3", "Checksum error"),
        ("application_nak", "application_rejected", "5", "Customer override is in effect"),
        ("no_ack_received", "unknown", "", ""),
        ("timeout", "unknown link_ack=received", "", ""),
        ("nak", "link_rejected", "254", "Reserved"),
        ("message_type_unsupported", "not_sent", "", ""),
    ]
    header = "time,command,argument,event_id,value,units,efficiency\n"
    (work / "schedule.csv").write_text(header + "".join(
        f"1,s,{i},case{i},,,\n" for i in range(1, 7)) + "1,a,10,case7,20,0,\n")
    path = work / "outcomes.csv"
    serial, seen = bytearray(), []
    with (work / "console.log").open("wb") as log, subprocess.Popen(
            [work / "controller", "--schedule", "--outside-comm=manual", "--simple-time-sync=manual"],
            cwd=work, env=dict(env, CTA_EVENT_LOG_PATH=str(path),
                               CTA_SERIAL_FRAME_LOG_PATH=str(work / "missing" / "frames.csv")),
            stdin=subprocess.PIPE,
            stdout=log, stderr=subprocess.STDOUT) as proc:
        try:
            deadline = time.monotonic() + 30
            while proc.poll() is None:
                assert time.monotonic() < deadline, seen
                if not select.select([port], [], [], 0.2)[0]:
                    continue
                serial.extend(os.read(port, 4096))
                while len(serial) >= 2:
                    if serial[0] in (6, 21):
                        if serial[:2] == bytes([21, 3]):
                            assert seen == [1] and not corrected
                            corrected = True
                            # The SGD retransmits only its damaged response.
                            os.write(port, basic(3, 1))
                        del serial[:2]
                        continue
                    if len(serial) < 4:
                        break
                    size = 6 + int.from_bytes(serial[2:4], "big")
                    if len(serial) < size:
                        break
                    kind, payload = serial[1], bytes(serial[4:size-2])
                    del serial[:size]
                    if kind != 1:
                        assert not payload  # Reject both probes. No Advanced Load Up on wire.
                        os.write(port, bytes([21, 6]))
                    elif payload[0] == 1:
                        seen.append(payload[1])
                        reply = replies[payload[1] - 1]
                        if reply:
                            os.write(port, reply)
                    else:
                        assert payload[0] == 18
                        os.write(port, ack + basic(19, 1))
                        proc.stdin.write(b"q\n")
                        proc.stdin.flush()
        finally:
            if proc.poll() is None:
                proc.kill()
    assert proc.returncode == 0 and corrected and seen == list(range(1, 7)), seen
    console = (work / "console.log").read_bytes()
    assert b"PASSED!" not in console and b"DISPATCHING" in console
    assert b"Cannot start serial frame recording" in console
    assert path.read_text().count(",serial_recording_failed,internal,serial_frames,open_failed,") == 1
    print("PASS: trace open failure reported once while scheduled controls continue")
    with path.open(newline="") as source:
        rows = [r for r in csv.DictReader(source)
                if r["source"] == "schedule" and r["event"] == "command_completed"]
    assert len(rows) == len(expected), rows
    for i, (r, (result, assessment, code, reason)) in enumerate(zip(rows, expected), 1):
        assert r["event_id"] == f"case{i}" and r["result"] == result, r
        assert r["details"] == "execution=" + assessment, r
        assert (r["nak_code"], r["nak_reason"]) == (code, reason), r
    print("PASS: scheduled outcomes, corrected reply after checksum NAK and no control retries")


def check_uncertain_wake(work, port, env):
    """A lost Run Normal reply must not revive the preceding indefinite Shed."""
    (work / "schedule.csv").write_text(
        "time,command,argument,event_id,value,units,efficiency\n"
        "1,s,0,shed1,,,\n1,e,0,normal1,,,\n"
    )
    path = work / "wake.csv"
    ack = bytes([6, 0])
    serial = bytearray()
    loads = []
    awake = refreshed_connection = refreshed_time = False
    with (work / "wake.log").open("wb") as log, subprocess.Popen(
            [work / "controller", "--schedule", "--outside-comm=auto", "--simple-time-sync=manual"],
            cwd=work, env=dict(env, CTA_EVENT_LOG_PATH=str(path)), stdin=subprocess.PIPE,
            stdout=log, stderr=subprocess.STDOUT) as proc:
        try:
            deadline = time.monotonic() + 30
            while proc.poll() is None:
                assert time.monotonic() < deadline, (loads, awake, refreshed_connection, refreshed_time)
                if not select.select([port], [], [], 0.2)[0]:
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
                    reply = b""
                    if kind == 1:
                        op = payload[0]
                        if op in (1, 2):
                            loads.append(op)
                            assert loads in ([1], [1, 2]), loads
                            if op == 1:
                                reply = basic(3, 1)
                            # Run Normal receives only a Link ACK.
                        elif op == 18:
                            reply = basic(19, 1) + basic(20, 0)
                        elif payload == bytes([3, 20]):
                            reply = basic(21, 0)
                        elif payload == bytes([3, 21]):
                            awake = True
                        elif op == 14:
                            refreshed_connection |= awake and payload[1] == 1
                            reply = basic(3, 14)
                    elif kind == 3 and payload:
                        reply = packet(3, bytes([25, 5]))
                    elif kind == 2 and payload:
                        if payload == bytes([1, 1]):
                            reply = packet(2, bytes([1, 129]) + bytes(14))
                        else:
                            refreshed_time |= awake and payload[:2] == bytes([2, 0])
                            reply = packet(2, bytes([payload[0], payload[1] | 128, 1]))
                    os.write(port, ack + reply)
                    if refreshed_time:
                        proc.stdin.write(b"q\n")
                        proc.stdin.flush()
        finally:
            if proc.poll() is None:
                proc.kill()
    assert proc.returncode == 0 and loads == [1, 2] and refreshed_connection and refreshed_time
    with path.open(newline="") as source:
        rows = list(csv.DictReader(source))
    assert any(r["event_id"] == "normal1" and r["event"] == "command_completed"
               and r["result"] == "timeout" for r in rows)
    skipped = [r for r in rows if r["source"] == "wake_refresh" and r["command"] == "load_control"]
    assert len(skipped) == 1 and skipped[0]["event_id"] == "normal1", skipped
    assert skipped[0]["event"] == "command_skipped" and skipped[0]["result"] == "load_state_unknown"
    print("PASS: Wake withheld stale Shed and preserved connection and UTC refresh")


def check_schedule_recovery(work, port, env):
    schedule = work / "schedule.csv"
    blocked = work / "block-schedule"
    header = b"# time,command,argument,event_id,value,units,efficiency\r\n"
    retained = b"# keep this comment\r\nbad,row\r\n4102444800,s,4,future,,,\r\n"
    original = header + b"1,s,1,first,,,\r\n1,s,2\r\n1,s,3,last,,,\r\n" + retained
    schedule.write_bytes(original)
    blocked.touch()
    path = work / "dispatch.csv"
    seen = []
    for run in range(2):
        serial = bytearray()
        deadline = time.monotonic() + 30
        with (work / "dispatch.log").open("ab") as log, subprocess.Popen(
                [work / "controller", "--schedule", "--outside-comm=manual", "--simple-time-sync=manual"],
                cwd=work, env=dict(env, CTA_EVENT_LOG_PATH=str(path)), stdin=subprocess.PIPE,
                stdout=log, stderr=subprocess.STDOUT) as proc:
            try:
                while proc.poll() is None:
                    assert time.monotonic() < deadline, (run, seen, schedule.read_bytes())
                    if run and blocked.exists() and path.read_text().count(",schedule_error,") >= 2:
                        assert b"# cta-dispatch-pending 1,s,2\n" in schedule.read_bytes()
                        blocked.unlink()
                    if not select.select([port], [], [], 0.1)[0]:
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
                        if kind != 1:
                            os.write(port, bytes([21, 6]))
                        elif payload[0] == 18:
                            if not run:
                                assert not seen and schedule.read_bytes() == original
                                assert ",schedule_error," in path.read_text()
                                blocked.unlink()
                            os.write(port, bytes([6, 0]) + basic(19, 1))
                        else:
                            assert payload[0] == 1
                            seen.append(payload[1])
                            assert seen == list(range(1, len(seen) + 1)), seen
                            if not run:
                                assert b"# cta-dispatch-pending 1,s,1,first" in schedule.read_bytes()
                                proc.kill()  # Simulate interruption before the ACK.
                                proc.wait()
                                break
                            if payload[1] == 2:
                                blocked.touch()  # Fail cleanup after a legacy row was sent.
                            os.write(port, bytes([6, 0]) + basic(3, 1))
                            if payload[1] == 3:
                                proc.stdin.write(b"q\n")
                                proc.stdin.flush()
            finally:
                if proc.poll() is None:
                    proc.kill()
        if run:
            assert proc.returncode == 0
    assert seen == [1, 2, 3] and schedule.read_bytes() == header + retained
    with path.open(newline="") as source:
        skipped = [r["event_id"] for r in csv.DictReader(source) if r["event"] == "schedule_interrupted"]
    assert skipped == ["first", ""], skipped
    assert not list(work.glob(".schedule.csv.*"))
    print("PASS: schedule write failures, interrupted dispatch, legacy rows and future events")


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
        # Fault injection is linked only into the private pseudo-terminal test.
        fault = work / "schedule_fault.cpp"
        fault.write_text("""
#include <cerrno>
#include <cstring>
#include <unistd.h>
extern "C" int __real_rename(const char*, const char*);
extern "C" int __wrap_rename(const char* from, const char* to) {
    if (!std::strcmp(to, "schedule.csv") && access("block-schedule", F_OK) == 0) {
        errno = ENOSPC;
        return -1;
    }
    return __real_rename(from, to);
}
""")
        files.extend(p for p in (root / "controller").glob("*.cpp") if p.name != "main.cpp")
        subprocess.run(["g++", "-std=c++11", "-pthread",
                        "-I", root, "-I", root / "third_party", "-I", root / "controller",
                        main_cpp, *files, fault, "-Wl,--wrap=rename", "-o", work / "controller"], cwd=work, check=True)
        env = {k: v for k, v in os.environ.items() if not k.startswith("CTA_")}
        check_schedule_recovery(work, master, env)
        check_scheduled_outcomes(work, master, env)
        check_uncertain_wake(work, master, env)
        check_interactive_commands(work, master, env)
        env["CTA_EVENT_LOG_PATH"] = str(work / "events.csv")
        with subprocess.Popen([work / "controller"], cwd=work, env=env, stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as proc:
            try:
                exercise(proc, master)
            finally:
                if proc.poll() is None:
                    proc.kill()
        startup = (work / "events.csv").read_text()
        assert startup.count(",link_ack,inbound,reboot,ack,,link_layer,26,") == 1
        assert startup.count(",session_reset,") == 2
        assert startup.count(",discovery_retry,") == 2
        assert (work / "events.csv").read_text().count(",communication_summary,") == 3
        schedule = work / "schedule.csv"
        original = "time,command,argument,event_id,value,units,efficiency\n4102444800,s,1,future,,,\n"
        schedule.write_text(original + "1,a,10,advanced1,20,0,\n")
        for late in (False, True):
            if late:
                schedule.write_text(original + "1,s,0,offline_shed,,,\n")
            env["CTA_COMMODITY_LOG_PATH"] = str(work / ("late_samples.csv" if late else "measurements.csv"))
            path = work / ("late.csv" if late else "information.csv")
            env["CTA_EVENT_LOG_PATH"] = str(path)
            with subprocess.Popen([work / "controller", "--schedule", "--outside-comm=manual",
                                   "--simple-time-sync=manual"], cwd=work, env=env, stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as proc:
                try:
                    exercise_discovery(proc, master, late, schedule)
                finally:
                    if proc.poll() is None:
                        proc.kill()
            assert schedule.read_text() == original
            if not late:
                events = path.read_text()
                assert events.count(",between_polls,command_completed,outbound,shed,ok,") == 1
                print("PASS: due Shed dispatched once between periodic poll attempts")
                assert events.count(",advanced1,command_completed,outbound,advanced_load_up,ok,") == 1
                assert events.count(",advanced1,verification_completed,outbound,get_advanced_load_up,ok,") == 1
                print("PASS: Advanced Load Up SET replaced by its same-ID delayed GET")
                assert events.count(",discovery_retry,internal,device_information,") == 1
                for command in ("get_commodity", "get_present_temperature", "query_operational_state"):
                    assert events.count(",poll_retry,internal," + command + ",") == 1
                    assert events.count(",query_completed,outbound," + command + ",") == 1
                assert ",query_completed,outbound,query_operational_state,ok," in events
                rows = (work / "measurements.csv").read_text().splitlines()
                assert len(rows) == 2 and rows[1].endswith(",1"), rows
                print("PASS: periodic retries, one state completion and one commodity row")
                print("PASS: Device Information retry without UTC replay")
        events = (work / "late.csv").read_text()
        assert events.count(",blocked_advanced,command_completed,outbound,advanced_load_up,capability_unsupported,") == 1
        assert ",blocked_advanced,verification_" not in events
        print("PASS: clear bit 6 blocked scheduled Advanced Load Up without a delayed GET")
        retries = [line for line in events.splitlines() if ",discovery_retry," in line]
        assert len(retries) == 9, retries
        for line in retries:
            delay = int(line.split("delay_ms=")[1].split(",")[0].strip('"'))
            assert 100 <= delay <= 2000, line
        assert events.count(",rediscovery_completed,internal,rediscovery,success,") == 1
        assert events.count(",offline_shed,command_completed,outbound,shed,no_ack_received,") == 1
        with (work / "late.csv").open(newline="") as log:
            results = [row["result"] for row in csv.DictReader(log)
                       if row["event_id"] == "after_start" and row["event"] == "command_completed"]
        assert results == ["ok"], results
        rows = (work / "late_samples.csv").read_text().splitlines()
        assert len(rows) == 2 and rows[1].endswith(",1"), rows
        print("PASS: delayed startup, no Shed replay, fresh scheduled command and resumed measurement")
        assert ",session_reset," not in events and schedule.read_text() == original
        print("PASS: automatic rediscovery and schedule preservation")
    os.close(master)
    os.close(slave)
    print("PASS: reboot session recovery")


if __name__ == "__main__":
    main()
