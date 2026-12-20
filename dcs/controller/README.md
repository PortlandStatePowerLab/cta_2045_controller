# CTA-2045 Controller

This directory contains the executable application that communicates with a
CTA-2045 device over the serial port configured in `main.cpp` (currently
`/dev/ttyUSB0`).

- `main.cpp` opens the serial connection, runs the command loop, and processes
  scheduled commands. The service loop checks the schedule before periodic
  work and normally waits one second between passes. It can wake earlier
  for a pending retry. Commodity and temperature reads run every 60 seconds
  and operational state every 30 seconds.
- `UCMImpl.cpp` and `UCMImpl.h` handle responses received from the water heater.
- `logs/cta_events.csv` records Pacific timestamps for command dispatch and
  completion, link/application ACK or NAK callbacks, operational states, and
  controller lifecycle events. Its normalized columns separate source,
  Opcode1/Opcode2, NAK code/reason, and operational-state code/name from
  free-form details. It is separate from the commodity `logs/log.csv`.
  Set `CTA_EVENT_LOG_PATH` and `CTA_COMMODITY_LOG_PATH` to place both files in
  a per-run results directory.
  Operational-state rows include both the numeric code and its human-readable
  state name.
- Serial trace privacy is automatic. See [Serial frame recording](../README.md#serial-frame-recording)
  for the commissioning and pass-through masking rules. This applies to new
  rows only. The optional private device information file remains restricted.
- `logs/cta_raw_messages.csv` records the raw application payload of Advanced
  Load Up GET replies for byte-level auditing without adding noise to
  `cta_events.csv`. Set `CTA_RAW_MESSAGE_LOG_PATH` to place it in a per-run
  results directory.
- Ten seconds after a successful Advanced Load Up SET, the controller requests
  one GET readback. The associated verification rows in `cta_events.csv`
  include `delay_seconds=10` so the reply can be correlated with its SET
  command.
- Only a reply matched to an active Operational State Query can fill the
  state field of an open commodity row. Valid state reports received during
  another request or while idle still receive a Link ACK and appear in
  `cta_events.csv`. A state query by itself never opens a commodity row.
  The primary CSV contains electricity consumption (0)
  and regular and Advanced Load Up storage (6, 7, 10, 11). Rated levels
  (8 and 9) stay out of this file. Blank measurements indicate an absent
  commodity or an unsupported field (all six bytes set to FF). A measured
  zero stays numeric. Use the serial frames to inspect the original bytes.
- `schedule.csv` is the live command schedule. Rows use
  `time,command,argument,event_id,value,units`. Basic DR commands use the
  one-byte `argument`. Advanced Load Up uses `argument` as its duration in
  minutes plus the 16-bit `value` and unit code in `units`. Trailing fields are
  optional for compatibility with older schedules.
- `create_schedule.sh` creates a new schedule and archives the original entries.

## Schedule interruption recovery

Use a regular `schedule.csv` with a header in a writable controller
directory. The Linux controller locks the directory during a schedule pass
and checks the file identity, size and modification time before replacing
it. Generate the schedule before starting the controller. External writers
that ignore the lock can still race with a replacement.

For each due row the controller writes a temporary file in the same directory,
syncs it, renames it over the live schedule and syncs the directory. A
`# cta-dispatch-pending ` comment temporarily replaces the row before the
serial request. After dispatch the controller removes the marker or replaces
it with the scheduled Advanced Load Up GET. The GET keeps the SET event ID.
Rows without IDs have the same protection. Separate rows remain separate
even when their text or IDs match. Other rows and comments retain their bytes.

Check `cta_events.csv` for these events after an interruption.

- `schedule_error` records the stage and error. A read or claim failure
  stops the current pass before sending that row. The service loop checks
  again on later passes. A row still present without a marker can run late.
  A failure during `complete` or `save_readback` occurs after dispatch.
  The delayed GET may be missing if saving the readback failed.
- `schedule_interrupted` means a pending marker survived. The controller
  removes it without sending that row. Compare the event ID, command
  outcome, serial trace and heater observations. The marker alone cannot
  establish whether transmission or execution occurred.

The original schedule archives remain unchanged. Loading an archive into
the live schedule makes its rows eligible again.

The controller reads the schedule into memory for each pass and dispatches
due rows in file order, waiting for each result. A burst of overdue rows
can delay later commands and periodic polls while earlier exchanges time
out. Each row stays in the live schedule until claimed. Separate due rows
are eligible even if an earlier command failed. Compare the scheduled
times and event IDs with `cta_events.csv` when investigating delays.

## Scheduled command outcomes

`DISPATCHING` in the console log means a schedule row is due. Follow its
`event_id` to the `command_completed` row in `cta_events.csv`. The existing
`result` remains the protocol outcome. The `details` field adds an
`execution=` assessment for scheduled commands.

| Assessment | Meaning |
| --- | --- |
| `application_acknowledged` | Matching Application ACK or successful Intermediate reply. Check state and measurements for physical effect. |
| `link_rejected` | Link NAK. See `nak_code` and `nak_reason` on this row. |
| `application_rejected` | Basic Application NAK. See the application reason on this row. |
| `application_error` | Nonzero Intermediate status. See the Intermediate response fields. |
| `not_sent` | Local validation or negotiation prevented dispatch. |
| `unknown` | The controller could not establish the outcome. A missing ACK does not prove the heater ignored the command. |

An application timeout includes `link_ack=received`. A failed or partial
write includes `transmission=failed_or_incomplete`. Neither causes the
controller to retry a scheduled control command.

## Wake after an uncertain load command

If Run Normal times out after a successful Shed, a later Wake sends
neither command. In `cta_events.csv` look for `command_skipped` with
source `wake_refresh`, command `load_control` and result `load_state_unknown`.
The event ID identifies the scheduled command involved when available.
The skip describes a refresh decision and leaves the original outcome intact.

An explicit Link or Application NAK preserves the previous load and its
original expiry. For Advanced Load Up, missing status, response length
error (04), other error (06) and reserved statuses leave execution uncertain.
A successfully acknowledged explicit load replaces the cached state.
Acknowledged Run Normal clears it. A status poll alone cannot determine
which command was applied. Verify actual operation independently on the SGD.

## Communication health

Filter `cta_events.csv` on command `communication_health`. Monitoring is
passive. It sends no probes and changes no schedules. The serial worker
uses the monitor's prolonged silence signal to reset local protocol settings.
Each protocol session starts with a fresh monitor.

| Event | Meaning |
| --- | --- |
| `communication_established` | First contact without a preceding warning |
| `communication_degraded` | First missed Link ACK or failed request write since contact |
| `communication_lost` | More than 15 minutes of silence since contact or session start |
| `protocol_reset` | Local protocol defaults applied, or a baud restoration error |
| `communication_restored` | First link traffic after a warning or prolonged silence |
| `response_missing` | First application reply timeout since a successful reply |
| `response_restored` | Successful matched application reply after a timeout |

A warning alone does not prove a disconnect. Contact means a correctly
encoded Link ACK, a recognized Link NAK, or a complete checksum-valid
frame. Application rejection still demonstrates link activity. Bad checksums,
incomplete frames and outbound messages do not establish contact. Silence
can also occur while a device sleeps. Check the surrounding events before
drawing conclusions about the test.

Details use elapsed milliseconds from a monotonic clock. `silence_ms` measures
the gap since the previous contact (session start if `prior_contact=no`).
`trouble_ms` counts from the first warning, or the last contact if there was
no warning. `link_failures` counts failed request writes and missing ACKs
once per attempt since contact. `reply_timeouts` counts application timeouts
since the last successful application reply. Restoration events include the
counts before clearing them. `restorations` counts observed returns of traffic,
including first contact after startup trouble. It does not count retries.
The time of actual equipment power loss cannot be inferred from silence.

A failed or partial request write yields `send_error` immediately and counts
as one link failure. The controller skips the ACK wait for that attempt.
`no_ack_received` applies when the port accepted the full request and the
controller did not receive the expected acknowledgment.

In `cta_serial_frames.csv`, an incoming `06` followed by a nonzero byte
has status `invalid_ack`. It does not generate a successful Link ACK event.
If a probe receives only malformed ACKs, it reports `no_ack_received` and
retains the previous support state.

Link ACK/NAK waits use a monotonic clock so setting the Pi's date or time
cannot extend or shorten those waits. The controller still compares
`schedule.csv` timestamps with the system clock and records wall-clock
timestamps in the CSV logs. Verify physical timing separately on the
station's USB-to-RS-485 adapter.

For a bench check of Table 6-3, identify the adapter and driver with
`lsusb -t` and `readlink -f /sys/class/tty/ttyUSB0/device/driver` on the Pi.
Capture the RS-485 traffic during discovery and normal polling. Measure
from the final stop bit of each request to the first start bit of its
Link ACK or NAK (40–200 ms). Compare the controller outcome for each
exchange with the capture. Use the serial CSV to match frames by order
and bytes. Its host timestamps cannot establish those wire boundaries.

Basic and Intermediate DR requests allow up to 3,100 ms after the observed
Link ACK for the reply to start and up to 500 ms from its first observed
bytes to finish. Prompt replies complete immediately after processing.
Slow or missing replies can delay the next queued command or poll. The
poll intervals, schedule timestamps and CSV formats are unchanged.
For bench verification, compare both the reply start and frame duration
against the bus capture, especially for long commodity replies.

The 500 ms frame limit also applies to unsolicited messages and Data Link
replies. A checksum-valid frame observed over more than 500 ms is logged
as `incomplete` in `cta_serial_frames.csv` and skipped before dispatch.
The UCM returns Message Timeout (`15 05`) for a timed-out message, including
when the last read contained all remaining bytes. A following frame is
processed separately. Invalid length and checksum errors take precedence
under Table 8-2. Expired Link ACK/NAK packets receive no reply.

## Reviewing interruptions after a run

After the serial worker stops, the controller writes a `communication_summary`
row to `cta_events.csv` for that session. Open link and application issues
retain their elapsed times and counts. An abrupt process exit may leave no
summary. The CSV headers have not changed.

The Python conformance report adds a **Communication Health** worksheet when
the event log includes monitoring records. Older logs retain the original
four sheets. Start with the following checks.

1. Filter by status for unresolved issues and scheduled actions with no
   outcome. A serial reopen alone does not confirm communication. A Link NAK
   confirms contact but can still indicate rejection of a command.
2. Compare the first and last observed Pacific timestamps with Event Timeline.
   `elapsed_s` measures time from the warning or first missing reply to recovery
   or session end. `silence_s` measures time since the preceding valid contact
   or session start. If prolonged silence was the first warning, only the
   silence duration is shown. Blank durations mean no reliable measurement.
   Link and application periods can overlap. Do not add their durations.
3. Match scheduled actions by `event_id` and command against Master Schedule.
   The sheet includes recorded failures, missing outcomes and successful
   actions overlapping warnings. Timing alone cannot establish why a command
   failed. Actions never logged by the controller require separate review.
4. Check Event Timeline for protocol resets, serial retries and rediscovery.
   The health sheet shows the latest serial status and reopen attempt count.
   The report does not automatically change a run's pass or fail result.

## Local reset after prolonged silence

Under CTA-2045-B section 9.1.3 the serial worker resets local negotiation
state once after **more than 15 minutes** without valid incoming traffic.
At exactly 15 minutes no reset occurs. Valid contact starts a new interval.
The same rule applies before first contact, measured from session startup.

The worker checks the open serial port for 19,200 baud and restores it if
needed. It leaves interface power at the default. The `protocol_reset` event
reports `defaults_restored` or `baud_restore_failed`. In both cases the worker
clears the peer payload limit, message support and cached capabilities.
Intermediate requests require fresh payload negotiation. A pending commodity
row ends with an empty operational state. Use `H` to refresh the diagnostic
commodity list after recovery.

This local reset sends no Reboot, Factory Reset or load command. It preserves
the open port, Sleep handling, outage history, log files and schedule. The
existing Wake behavior and scheduler still apply. The reset itself never
replays previous commands. Serial-port recovery is described below.

## Startup discovery

During startup, each support probe, maximum payload query and Device
Information GET can make up to four attempts. For a missing Link ACK or
an Invalid Byte or Checksum Error Link NAK, look for `discovery_retry` in
`cta_events.csv`. The argument gives the next attempt number and the
details give the selected delay in milliseconds (100–2,000). Each attempt
still has its own query events. An explicit unsupported response ends
that query immediately. Silence alone does not establish lack of support.

Allow up to six seconds of additional randomized waits per affected query,
plus the exchanges themselves, before scheduled processing begins. Existing
schedule timestamps stay fixed. Check for overdue commands after slow startup.
The four-minute heartbeat, hourly Simple Time Sync, Wake refresh and
one-minute Set UTC Time failure handling are separate from these retries.

## Periodic read retries

For periodic Commodity Read, Present Temperature and Operational State,
each missing Link ACK, Invalid Byte NAK (01) or Checksum Error NAK (03)
can schedule a retry after 100–2,000 ms, up to three retries per poll.
`poll_retry` in `cta_events.csv` gives the next attempt number and selected
delay. The poll has one `query_sent` and one final completion or exception.
Python therefore sees a failed state query only after the poll ends.
Individual link failures remain visible in communication health reporting.

With `--schedule`, the service loop checks for due rows after each Commodity
Read, Present Temperature or Operational State attempt, including failed
attempts. It also rechecks before polling and before sleeping if the wall
clock has crossed a schedule second since the last scan. These checks use
the existing claim and completion records. They never interrupt an active
exchange. An exchange already in progress can delay transmission past
the scheduled timestamp.

When commodity and state polls coincide, the state query waits for the
commodity attempts to finish so it can close the measurement row. This
can delay a state reading. A retry does not move the next regular deadline.
Pending retries end on shutdown, an observed pause, a peer reset or the
next poll boundary. No application error or missing application response
triggers a periodic retry.

## Automatic rediscovery

The service loop retries temporary startup failures in maximum payload
negotiation or Device Information after one minute. A return of valid traffic
after two or more link failures, a failure with a gap of at least 30 seconds,
or over 15 minutes of silence also triggers rediscovery. The first such
return can start an attempt immediately. Further attempts wait at least
one minute after completion. A single brief missed ACK does not by itself
trigger rediscovery.

On a qualifying return of contact, the controller stops using the previous
bitmap before the next gated command, even during a retry delay. Starting
either support probe, maximum payload negotiation or a Device Information
refresh also invalidates the bitmap. An unanswered or rejected first probe
cannot leave Tier, Efficiency or Advanced Load Up enabled. A single brief
missed ACK on an ordinary command preserves existing capability decisions.

Automatic Temperature Offset checks stop using the old discovery result
during recovery. SetPoint observations can still proceed. When Intermediate
service returns, a clear bit 3 suppresses automatic Offset reads, while an
unavailable Device Information reply permits the legacy current-offset
probe. Manual offset requests remain available subject to normal protocol
negotiation. Device Information CSVs record observations and are never
used to restore transmission permissions.

While awake, the loop queues one request at a time after scheduled work
and normal polling. It checks Data Link support, negotiates maximum
payload, checks Intermediate DR support and requests Device Information.
An explicit unsupported response stops the corresponding retry cycle.
The two-byte fallback and unnegotiated Intermediate DR restriction remain
in force if payload negotiation fails. The shared serial queue can delay
other traffic while an individual request is outstanding.

Once Intermediate service is available, the controller refreshes UTC,
setpoint and applicable offset observations, and the Outside Communication
heartbeat in automatic mode. The next normal polling cycle tries present
temperature again. A qualifying return of traffic invalidates the manual
commodity discovery list. Use `H` again to refresh it.

Filter `cta_events.csv` on source `rediscovery` to see attempts and results.
No heater reboot, port reopening, schedule rewriting or replay of earlier
commands is performed by rediscovery. The normal scheduler still dispatches
due rows. Check the event log for missed or unsuccessful test commands.

For a slow-starting heater, check for `rediscovery_completed` in
`cta_events.csv` and then confirm a fresh commodity row with an operational
state. A successful discovery does not confirm earlier commands. The
delayed-start regression in `test/reboot_session.py` checks that an
unacknowledged Shed is sent once, a new scheduled Outside Communication
command succeeds after rediscovery, and a future row remains scheduled.

## Checking serial recording

The conformance runner captures recorder diagnostics in `cta_controller.log`.
Search for `Cannot start serial frame recording`, `Serial frame recording failed`
or `Serial frame recording stopped`. A command can complete successfully
after recording stops. Compare the last recorded traffic with the final
expected exchanges in `cta_events.csv`. A normal exit alone cannot confirm
trace coverage.

The `serial_recording_failed` event in `cta_events.csv` has command
`serial_frames` and details `trace=incomplete`. The result is `open_failed`
with an empty argument, `write_failed` with the failed sequence number,
or `queue_full` with the last queued sequence number. The warning does
not change command results, stop the test or retry the recording.

## Receiver shutdown

During shutdown or session reset, the controller signals the receiver
through an atomic flag and waits for its thread to exit. The receiver
checks the flag between receive cycles, so an active serial exchange can
still take its normal timeout to finish.

## USB serial-port recovery

At startup the controller still opens `/dev/ttyUSB0`. Verify the physical
station assignment before starting the test. A failed initial open exits
with a nonzero status. In `cta_events.csv`, inspect the `serial_open` details.

- `recovery=identity_verified` means Linux provided a USB serial number,
  vendor, product, interface and physical USB path for the initial adapter.
  Keep that adapter on the same physical USB port. The controller uses its
  initial `/dev/serial/by-id/` alias when available so a changed tty number
  can be followed. Without an alias it retries only the original tty path.
- `recovery=identity_unavailable` means the initial connection can be used,
  but automatic reopening is disabled. After disconnection, verify the
  adapter and station assignment before restarting the controller.

A hangup or hard serial I/O failure closes the descriptor. A normal read
timeout leaves it open. On disconnect, the controller discards incomplete
frames, clears negotiated peer information and closes any unfinished
commodity row. Queued and newly submitted requests fail with `send_error`
while offline. The existing scheduler continues to consume due rows.
Review the test timeline for commands that failed during the outage.

Port loss while awaiting a Link ACK or subsequent reply produces
`serial_disconnected` with unknown execution. The controller skips
read retries for this result and never replays the interrupted command.
Ordinary silence still produces `no_ack_received` or `timeout`.

With a verified identity the controller retries every five seconds. It
checks identity before opening and again before configuring the descriptor.
A mismatched adapter receives no controller commands. Matching relies on
the USB identifiers supplied by Linux. It cannot distinguish cloned serial
numbers on the same USB port or identify a heater swapped behind an adapter.
No USB serial number is written to the event log.

Filter on `serial_recovery` for `disconnected`, `identity_unavailable`,
`retry_failed`, `identity_mismatch` and `reopened`. Details include the
attempt count. Repeated failures are summarized every twelve attempts.
Reopening restores 19,200 baud and requests rediscovery subject to the
normal cooldown and Sleep handling. Check `communication_restored` and
`rediscovery_completed` to confirm the heater actually responded.

## Running the controller

From the `dcs` directory, use `make run` for interactive operation without a
schedule, or `make test` to create and process the standalone test schedule.
Use `make controller` to compile without opening the serial port. For a
clean build with warnings treated as errors, see the
[build instructions](../README.md#build-instructions).

Menu option `p` sends Basic Request for Power Level (`0x06`). Enter
`absorb 50` or `produce 50`, using a whole percentage from 0 to 100.
The controller rounds to the nearest 7-bit setting and sets bit 7 for
production. It displays the encoded byte and logs the request and result in
`cta_events.csv`. The command carries no duration. Use `e` to request
Run Normal when the test calls for clearing the power-level request.

`r` sends the present relative price (`0x07`). Enter a ratio such as
`1.0` for the baseline price, `0` for zero price, or `unknown` for an
unknown price. `R` sends the complete price group (`0x07`, `0x08`,
`0x09`). Enter the present ratio, next ratio, and positive seconds
remaining, such as `1.0 2.0 300`. Any field can be `unknown`. The menu
shows the wire bytes and the represented values before sending.

The group occupies one queue entry and advances on each Link ACK. A
Link NAK, missing Link ACK, or missed one-second deadline stops the
group. A successful group completion in `cta_events.csv` records
`completion=link_ack` in the details. Application ACK/NAK messages are
logged separately as received.

Enter `v` alone to set or `x` alone to clear one capability bit. At the
selection prompt enter one digit and press Enter. The selection starts
the read/write sequence without another prompt. Press Enter on a blank line to cancel. Invalid input,
reserved bits 9–31 and incomplete selections send no write.

| Bit | Capability |
| --- | --- |
| 0 | Cycling |
| 1 | Tier Mode |
| 2 | Price Mode |
| 3 | Temperature Offset |
| 4 | Continuously Variable Power |
| 5 | Discretely Variable Power |
| 6 | Advanced Load Up |
| 7 | Price Stream |
| 8 | SGD Efficiency Level |

For the previous Advanced Load Up operation, enter `v` or `x`, then `6`
on the next line. Scheduled `v` remains a read-only Advanced Load Up GET.
Only request authorized configuration changes. A heater may reject a
change even when it advertises the feature. The menu reports the status
from the matching three-byte
`01 83` reply. Requests, replies, and completion are recorded in
`cta_events.csv`. A Link ACK alone does not confirm the setting changed.

Advanced Load Up GET and SET require a matched, successful Device Information
reply advertising bit 6 (payload byte 15, mask `0x40`). A clear bit returns
`capability_unsupported`. Missing or invalid information returns
`capability_unknown`. Both results prevent transmission, including Wake
refreshes and delayed GETs. A blocked scheduled SET creates no follow-up GET.
Basic Load Up is independent of this check.

For each valid selection the controller requests a fresh GetInformation
baseline (`capability_baseline`) instead of comparing against startup data.
If the heater does not provide a valid baseline, the requested write can
still proceed and the selected bit can still be verified. A detected reset,
recovery, disconnect, pending reboot or transmission error during the
baseline stops the sequence before the write.

Sending a bitmap write invalidates the targeted bit. After an interactive
`v` or `x` exchange, the controller queues one GetInformation (`01 01`),
including after rejection, missing acknowledgment, timeout or malformed
reply. Local blocks, write errors, detected disconnects and pending reboots
skip verification. The controller never repeats the SET.

Check `command_completed` for the original SET status. The separate
`verification_completed` event with source `capability_readback` compares
the requested bit to the matched `01 81` response. The full reply refreshes
the capability cache.

| Result | Meaning |
| --- | --- |
| `match` | The reported value matches the request. It may already have been set. |
| `mismatch` | The heater reports the opposite value. The reported bitmap governs subsequent commands. |
| `unavailable` | The readback was invalid, missing or separated from the write by a reset or recovery. |

The same event's `details` field records `before` and `after` as 32-bit hex
values. `other_bits=changed` produces a console warning even if the selected
bit matches. `other_mask` is the XOR of the two readings with the selected
bit excluded. Each other change includes its direction, for example
`bit8=1->0`. Bits 9–31 are labeled reserved. A zero mask gives
`other_bits=unchanged`. A missing reading or intervening reset or recovery
gives `other_bits=unavailable` and no mask. These observations cannot establish
what caused a change. The controller makes no corrective writes.

An unsuccessful Device Information refresh leaves bitmap-dependent commands
blocked until a valid refresh. A successful readback also updates bit 3 for
future automatic offset checks without scheduling additional temperature polls.
Verification reads the setting only. It does not issue a load command or
establish that equipment and consent requirements for enablement are met.

When the heater sends Get UTC Time (`02 00`), the controller replies with
`02 80`, using the synchronized Linux clock and the current
`/usr/share/zoneinfo/leap-seconds.list` from the station's `tzdata` package.
The time zone comes from the controller process. The wire reply carries the
standard offset and DST adjustment separately. If the clock or leap-second
table cannot supply reliable time, the reply reports Other Error
(`0x06`). The prepared status and clock values or error reason are logged in
`cta_events.csv` and the controller text log.

The controller also requests Set UTC Time at startup after the maximum
payload query, then every 23 hours after a successful application reply.
The 23-hour interval leaves time to retry before the Level 2 24-hour
interval. It retries unsuccessful attempts after one minute. A device reply
of `command_not_implemented` stops refresh attempts for that session.
An unavailable clock skips transmission and logs the reason. Only a
three-byte `02 80 00` reply counts as a successful SET.

The controller defaults to `--outside-comm=manual`. In this mode it sends
Outside Communication Connection Status (`0x0E`) on interactive or scheduled
`o` commands, and `z` still reports disconnected at shutdown.

To enable the controller-owned heartbeat, build with `make controller` and run
the following from `dcs/controller`:

```sh
../build/debug/cta2045_controller --outside-comm=auto
```

Selecting auto declares outside communication available for the session. The
controller sends `Found` (`0x01`) when its service loop starts and refreshes it
every four minutes. It stops the service before reporting `No` (`0x00`) on
normal exit. Heartbeat attempts and results use the
`outside_communication_heartbeat` source in the event log.

Both modes accept `--schedule`. Use manual mode when the schedule already
contains generated `o` rows. In auto mode, keep `o` rows out of the schedule
for a run that should use only the controller heartbeat.

Basic request completion uses a matching Application ACK or, for an
operational-state query, its state reply. A Basic Application NAK completes
the active Basic exchange with `application_nak` and its raw reason byte.
Scheduled command results include that byte in `nak_code`.
On receive, a complete, checksum-valid Basic command gets a Link ACK
before the application handles it. Unsupported Basic opcodes, invalid
Customer Override values, and incorrect Basic command payload lengths
receive Application NAK reason `0x01`, `0x02`, or `0x04`, respectively.
The event CSV records these outbound responses as `application_nak_sent`,
with the reason in `nak_code` and `nak_reason` and the rejected Opcode1
in `details`. A failed or short write is logged as
`application_nak_send_failed`.

The controller advertises a maximum payload of 4,096 bytes and reserves
4,102 bytes for the full receive frame. At startup it queries the SGD's
maximum payload. If the SGD supplies a valid limit, any queued request
above it completes with `payload_too_large` before transmission. If the
query fails, startup continues with the peer limit unknown. The query and
reply are recorded in `cta_events.csv`.

Startup probes Data Link support before Query Max Payload Length and probes
Intermediate DR support before the first Intermediate request. The probe
rows in `cta_events.csv` identify the target message type in `argument`
and distinguish `supported`, `unsupported_message_type`, and
`no_ack_received`. Other Link NAKs retain their numeric reason. An explicit unsupported message type prevents requests of that type.
A missing probe acknowledgment alone does not block startup negotiation.

Intermediate response handlers validate the fields they decode. A malformed
reply that passed link checks can receive a Link ACK and still complete the
request as `invalid_response`. A valid Commodity Read error reply retains
its application status in `cta_events.csv`. Only successful replies with
complete commodity records contribute measurements to the commodity CSV.

### Get Commodity Subscription (CTA-2045-B section 11.3.2)

After payload negotiation, press uppercase `H` to send `06 01`. This reads
supported commodity types and the fastest update interval for each type.
It does not list active subscriptions, start reporting or change polling.
An interval of zero means less than one second. 65535 means unknown or
unpredictable. Values need not change on every update.

The console and controller log show each result. In `cta_events.csv`, filter
on `get_commodity_subscription` and look for `commodity_update_frequency`
rows. The argument is the commodity code. Details include the source and
interval. No measurement row is written. The last successful list is kept
until the controller session ends. A failed refresh leaves it intact.
If a code was absent from that list, `J` warns and still sends the request.

### Diagnosing Intermediate replies

A Link ACK confirms receipt. Check the application result before using
a reading. If a reply appears in the serial trace without a corresponding
measurement, check the outstanding command, GET or SET format and echoed
identifier. Late or duplicate replies outside a matching exchange do not
produce fresh readings.

Device Information needs the complete capability bitmap through byte 15
for a successful result. The controller accepts peers that omit reserved
byte 16. A shorter zero-status reply with a response code is retained for
diagnostics, reports invalid_response and clears cached capability decisions.

### Get Commodity Read (CTA-2045-B section 11.3.1)

Use `C` to request all commodities. Automatic polling continues every 60 seconds.
Use `J` for a diagnostic read and enter a decimal code from 0 through 11.
Choose a code known to be supported when possible. The three-byte request
requires a negotiated payload limit of at least three bytes. The console,
controller log and `get_individual_commodity` events report the result without
starting or closing a primary CSV row.

A successful individual reply must contain exactly one matching record.
The high bit describes measured or estimated data and is excluded from code
matching. A status-only success cannot complete a GET. Application errors
produce no measurements. A delayed reply with the same code and record
shape as the current request cannot be distinguished on the wire.

The serial receive path keeps partial frames across reads and processes
multiple frames received together. A bad checksum rejects that frame while
preserving later buffered frames. During a response wait, the controller
sends `15 03` and keeps the original deadline. A subsequent matching reply
determines the outcome, including an explicit application rejection. A
`bad_checksum` serial entry can therefore accompany a successful command.
If no matching reply arrives, `bad_crc` indicates corruption during the
exchange and leaves execution uncertain. Check the serial trace before
attributing a damaged frame to a specific command.

If the header declares an oversized payload,
the receiver sends an Invalid Length Link NAK and discards the rest of the
serial burst until a quiet read of up to 100 ms. Traffic received in that
burst can be lost because the stream has no start-of-frame marker.

Temperature setpoints are supported by the bundled library as intermediate
GET/SET messages (Opcode1 `0x03`, Opcode2 `0x03`). In the interactive menu,
`j` requests setpoints and `w` sends a SET. Enter the decimal device type
(`2` for electric water heater or `3` for heat pump water heater), then units
(`0` for Fahrenheit or `1` for Celsius), then the two setpoint fields.

- `3 0 120 125` sends independent values for the top and bottom elements.
- `3 0 120 unchanged` sends `0x8000` for the bottom element.
- `3 0 both 120` sends the same value for both elements.

Numeric setpoints are signed protocol integers from `-32767` through
`32767`. The controller displays the two encoded words before sending and
applies no scaling or unit conversion.

GET responses with either one or two setpoints and SET response codes are
reported through the controller logger and `cta_events.csv`. The SET menu
prints the device's intermediate status when present. Use `j` to request a readback. These
commands are interactive only; the schedule format is unchanged.

`t` requests present temperature. Successful replies are decoded only
with the known eight-byte payload and units 0 or 1. Error responses are logged
without reading temperature fields; malformed or unknown layouts are logged as
`malformed_or_unrecognized`. `command_not_implemented` is an explicit device
response; malformed replies and timeouts do not prove lack of support or identify
a CEA/CTA revision. Device-information version data remains the revision evidence.
Present temperature is a signed 16-bit value in hundredths of a degree. Events
include the signed raw value in `present_temperature_raw`, decoded degrees
in `present_temperature`, and F/C units in `present_temperature_unit`. For water heaters this is average tank temperature.

Startup requests setpoints immediately after device information. The public
`cta_device_information.csv` row includes `setpoint_status`,
`setpoint_device_type`, `setpoint_units`, `setpoint1_raw`, and `setpoint2_raw`.
Setpoints retain device-reported numeric values without scaling or offset
corrections; see [setpoint observations](setpoint_observations.md) for the
verified WH-3 display relationship and WH-4 scale discrepancy. Unsupported or
failed requests leave value columns blank; later interactive requests do not
change the startup snapshot. Both present temperature and setpoints are requested
in each 60-second commodity polling cycle, independently of commodity success.
Each query has independent error handling and unsupported-command tracking. Dispatch, completion,
and decoded response events go to `cta_events.csv`. An explicit
`command_not_implemented` disables further automatic requests for that particular
query for the session. Other errors and timeouts remain retryable.

`cta_events.csv` has dedicated `present_temperature` (numeric degrees) and
`present_temperature_unit` (`F` or `C`) columns. They are populated only on valid
present-temperature response rows. Error and missing-data rows leave both blank;
response codes and names use the existing intermediate-response columns. Payload
length remains diagnostic text in `details`. New test logs use this format.
Existing CSVs are never rewritten or converted. If the configured event log has
an older header, the writer reports the mismatch and leaves that file untouched;
start a new test log to collect events in the updated format.

`make run` creates a fresh `controller/logs/read_check_<timestamp>_<suffix>/`
directory for each interactive run, containing events, raw messages, device
information, commodity data, and console output. It does not enable scheduling.
Existing logs remain untouched. Raw `get_set_setpoints_reply` records contain
application payload bytes beginning with the two opcodes, excluding framing and
checksum; the shared GET/SET reply opcode does not identify which request caused
it. Short and unrecognized setpoint replies are captured before decoding.

For a five-minute read check, note the heater display setpoint, run `make run`,
enter `j` and `t`, repeat after two minutes, then exit with `q`. Do not select
`w` or DR commands during this check. Save the printed log directory with the
heater identity and displayed setpoint for comparison.

The November 4 WH-3 check showed reported top-element setpoints of 143 F at a
125 F display setting, 148 F at 130 F, and 143 F after restoring 125 F. Logging
preserves those reported values without subtracting the observed 18 F
difference. Evidence and interpretation limits are recorded in
[setpoint observations](setpoint_observations.md).

`f` requests Temperature Offset (the old hidden uppercase `O` shortcut is
replaced). Leave the prompt blank for the current offset, or enter a decimal
Basic DR opcode (0-255), such as `1` for Shed or `10` for Critical Peak. The
request is read-only. Capability bitmap bit 3 advertises support, but manual
queries are allowed even when it is clear so device behavior can be checked.
The value is unsigned 8-bit whole degrees, with units 0 = F and 1 = C.

Uppercase `F` sends a Set Temperature Offset request. Enter a whole-degree
offset from 0 to 255, a unit (`0` for F or `1` for C), and optionally a
decimal Basic DR curtailment opcode. For example, `4 0` requests an immediate
4 °F offset, while `4 0 1` requests a 4 °F offset to use when Shed is received.
The menu reports the device status from a three-byte `03 82` reply.
The command and its result are logged in `cta_events.csv`. Use lowercase
`f` with the matching opcode, or a blank input for the current offset, to
check what the heater reports.

Menu option `y` starts Autonomous Cycling at receipt, subject to any start
randomization you request. Choose the payload format first.

| Choice | Format | Payload for `42 60 75` |
| --- | --- | --- |
| `1` | Automatic, 13, 14, 15 or 17 bytes depending on optional values | 13 bytes |
| `2` | Legacy, both randomization fields and reserved Criticality (`FF`) | 16 bytes |
| `3` | Full CTA-2045-B, including cycle period (default 60 minutes) | 17 bytes |

Enter event ID, duration in minutes, and
percent **load reduction**. For example, `42 60 75` requests a 60-minute
event with 75% reduction using the default 60-minute cycle period. To use
a 30-minute cycle with no randomization, enter `42 60 75 0 0 30`.
The three optional fields are start randomization, end randomization,
and cycle period, all in minutes. A supplied cycle period must be positive.
Legacy rejects a supplied period. Entering the event fields directly at
the format prompt preserves automatic encoding. A blank format cancels.

To test the 16-byte format on WH-1, enter each line at its prompt.

```text
y
2
42 60 75
```

This sends `04 00 00 00 00 2A 00 00 00 00 00 3C 4B 00 00 FF`.
Choice `3` with the same input appends `3C`. Check the application reply
alongside `format` and `payload_length` in the command details in
`cta_events.csv`. The controller never switches formats automatically
after rejection. Neither choice sets the appliance clock.

Use uppercase `Y` with the same event ID to terminate, for example `42`
to stop without randomization or `42 5` to request up to five minutes of
end randomization. The controller reports the matching application reply
and records the cycling event ID in the command details in `cta_events.csv`.

New event logs have numeric `cta_temperature_offset`, `cta_temperature_offset_unit`
(`F`/`C`), and optional `cta_temperature_offset_basic_dr_opcode` columns. Error,
short status-only, and malformed replies leave these blank and retain response
codes/names in the existing intermediate-response columns. Reply lengths of 5
and 6 bytes are accepted only with success status and recognized units. Raw
payloads use `get_set_temperature_offset_reply` in `cta_raw_messages.csv`.
GET and SET share a reply opcode, so a three-byte success reply is logged as
`status_only`, not as a zero offset. Existing CSVs are never rewritten; use a
new test log. Offset polling is manual only. This protocol offset is separate
from the observed WH-3 display-to-top-element difference; no correction is
applied to setpoint values.


Temperature and setpoint event columns (new runs only):

| Column | Meaning |
| --- | --- |
| `present_temperature_raw` | Signed device-reported integer, before dividing by 100 |
| `present_temperature` | Present temperature decoded as raw / 100 |
| `present_temperature_unit` | F or C for the decoded present temperature |
| `present_temperature_units_raw` | Present-temperature unit byte: 0 = F, 1 = C |
| `setpoint_device_type` | Device type from the setpoint response |
| `setpoint1_raw`, `setpoint2_raw` | Unscaled device-reported setpoints; second is blank when absent |
| `setpoint_unit` | F or C from the setpoint unit byte; not an assertion of scale |
| `setpoint_units_raw` | Setpoint unit byte: 0 = F, 1 = C |
| `cta_temperature_offset` | Separate CTA Temperature Offset response, unsigned whole degrees |
| `cta_temperature_offset_unit` | F or C for that protocol offset |
| `cta_temperature_offset_basic_dr_opcode` | Optional Basic DR command opcode associated with that offset |

The renamed columns replace `temperature_unit`, `temperature_offset`,
`temperature_offset_unit`, and `temperature_offset_basic_dr_code` in new logs.
Historical CSVs are not rewritten. Temperature and setpoint raw values are now
stored in their own columns, not embedded in `details`. Error responses leave
measurement columns blank. The observed WH-3 display difference (+18 F in its
reported setpoint) and WH-4 setpoint scaling (C / 100) are not applied to raw
logging; the separate CTA Temperature Offset fields do not represent those
station-specific corrections.

Hardware-independent build and logging regressions can be run on Linux with
`python3 test/run_temperature_regressions.py` from `dcs/`. This compiles the
controller without starting it and runs both regression executables in temporary
folders.
