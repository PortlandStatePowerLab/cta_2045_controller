# CTA2045 UCM C++ Library v.1.00
Copyright (c) 2016, Electric Power Research Institute (EPRI)
All rights reserved.

## License
This software is released by EPRI under the BSD 3 Clause license. See LICENSE
for details.

## Overview
This software implements the CTA2045 UCM protocol as defined by the Consumer
Electronics Association in the R7.8 Modular Communication Interface for Energy
Management subcommittee.

This project includes these components:

* **cea2045**: Core CTA2045 Library
* **controller**: CTA-2045 controller application and command scheduler
* **third_party**: Bundled external dependencies used by the controller
* **test**: Unit test sources for the core library

The library is written in C++ and uses some features of C++11.

## Dependencies
This project was developed and tested on Ubuntu 16.04, and is running in production
on OpenWRT Linux for EPRI's UCM (MIPS) as well as Raspbian and OpenWRT on mulitple
revisions of Raspberry pi (ARM).

This project does not rely on any 3rd party libraries, but requires the following
 build dependencies:
* cmake, make, g++

These dependencies can bin installed on Ubuntu with the following command:
```
sudo apt-get install g++ cmake make
```

## Build instructions
Run the following commands depending on the type of build required. The commands
assume starting from the root of the source tree.

Building the library generates `libcea2045.so`. Building the controller generates
an executable named `cta2045_controller`.

To check a fresh build without starting a heater session, run these commands
from `dcs`. The separate build directory leaves the normal debug build alone.
The project enables `-Wall` and `WERROR` treats warnings as errors. Also check
for compiler notes, which do not fail the build.

```sh
cmake -S . -B build/check -DCMAKE_BUILD_TYPE=Debug -DCONTROLLER=ON -DWERROR=ON
cmake --build build/check --target cta2045_controller --clean-first
```

* **Debug**
  ```
  mkdir -p build/debug
  cd build/debug
  cmake -DCMAKE_BUILD_TYPE=Debug ../../
  make
  ```

* **Debug with controller**
  ```
  mkdir -p build/debug
  cd build/debug
  cmake -DCMAKE_BUILD_TYPE=Debug -DCONTROLLER=ON ../../
  make
  ```

* **Release** (for production builds)
  ```
  mkdir -p build/release
  cd build/release
  cmake -DCMAKE_BUILD_TYPE=Release -DCONTROLLER=ON ../../
  make
  ```

## Notes on the testcea2045 program
The test program is a set of unit tests. To run the program, navigate to the 
build/release or build/debug folder and execute:
  ```
  ./testcea2045
  ```

If the tests are successful, the following should be output:
  ```
  ===============================================================================
  All tests passed (164 assertions in 11 test cases)
  ```

The following options are of special interest:
-? or -h displays the help information
-l lists all the tests
-s runs and provides a verbose results output of each test

## Notes on using the controller

Use `y` to start Autonomous Cycling. Choose `1` for automatic length,
`2` for a fixed 16-byte legacy payload, or `3` for a 17-byte CTA-2045-B
payload. Entering the event fields directly still selects automatic length.
The controller logs the selected format and payload length in `cta_events.csv`.
See [controller instructions](controller/README.md) for examples and termination.
The controller communicates with an SGD device through a serial
port. The best approach is to run it with the EPRI CTA-2045 simulator and test 
cables. This section describes running the controller on
a Raspberry Pi single board computer combined with the CTA-2045 simulator 
application.

1) Load the files on a Raspberry Pi 2 or 3.
2) Load the dependencies as described in the Dependencies section above.
3) Build the application per the instructions in the Build instructions section. 
   Use the Release instructions.
4) Run `make test` to create a schedule and launch the controller with schedule
   processing enabled. Plain `make run` launches the interactive controller
   without processing `schedule.csv`.

The controller attempts to open `/dev/ttyUSB0`. Adjust the serial-port setting
in `controller/main.cpp` when necessary.

On startup, the program will send a few commands to the SGD to determine
what features are supported. Next, the program runs in a loop waiting for user
input to send commands to an SGD. The commands are a single character followed by 
enter. The supported commands are as follows:
B:	Reboot SGD (explicit confirmation required)
c:	basic Critical Peak Event with param = 5
e:	basic End Shed Event with param = 0
g:	Grid Emergency (duration byte 0, unknown duration)
G:	Grid Guidance (prompts for 0, 1 or 2)
h:	Request one Simple Time Sync at the next available hour boundary
d:	Get Activation Status
D:	Set Activation Status (authorized use only)
m:	Get User Preference Level
M:	Set User Preference Level
i:	Get SGD Efficiency Level
I:	Set SGD Efficiency Level (prompts for 0 through 10)
k:	Get Tier
K:	Set Tier (prompts for current tier and optional transition)
l:	basic Load Up Event with param = 5
n:	Pending Event Time (seconds until event)
N:	Pending Event Type or cancel pending notice
o:	basic Outside CommConnection Status with param = 1
p:	basic Power Level with param = 63 (approx 50%)
q:	shutdown
r:	basic Present Relative Price with param = 101 (approx 2x)
s:	basic Shed Event with param = 5
C:	intermediate Get Commodity (all)
H:	discover commodity types and update intervals (read-only)
J:	individual commodity diagnostic (decimal 0-11, no measurement CSV row)
O:	intermediate Get TemperatureOffset
S:	intermediate Get SetPoint
T:	intermediate Get Present Temperature

## Creating a UCM with the library
The best way to learn how to use the library is to look at `controller`, but here
are a few tips.

The library uses callbacks to notify user code when responses and unsolicited
messages are received from the SGD. The programmer passes a `IUCM`
implementation (which contains the callbacks) to the `DeviceFactory::createUCM()`
function when creating a device.

### Communicating with an SGD
The device won't start processing messages until the device's `start` function
is called. To stop communication, call `shutDown` on the device. Calling the 
`start` creates a thread which processes incoming and outgoing messages from the 
serial port.

Functions called on the device are non-blocking: messages are queued and processed
in order; each function call returns a future. To force your program to block 
until the command is complete, call `get()` on the returned future.

The device request queue has no fixed capacity. Callers using the library
directly should limit the number of outstanding futures. The supplied
controller waits for each scheduled operation before submitting the next
one. Rediscovery tracks a single pending future separately.

Each function call returns a `ResponseCode` object which indicates the success
or failure of the function call.

### Additional Testing Notes

### Scheduled command reporting

The schedule log marks dispatch separately from acknowledgment. For the
execution assessment, NAK reason and original event ID, see
[Scheduled command outcomes](controller/README.md#scheduled-command-outcomes).
The CSV header and protocol result codes are unchanged.

### Schedule interruption recovery

With `--schedule`, the controller marks one due row in the live
`schedule.csv` as pending and durably replaces the file before dispatch.
If interrupted, the next pass skips that marked row. This favors at-most-once
dispatch for each row of the same live file. A crash between saving the marker
and sending the frame can leave an unsent command. Check the
[recovery events](controller/README.md#schedule-interruption-recovery)
before deciding whether further action is needed. Restoring an original
schedule or starting a newly compiled run creates new dispatchable rows.

### Startup discovery retries

The controller applies the randomized retry recommendation in §6.1.5.2
only to the Data Link and Intermediate support probes, maximum payload
query and Device Information GET during session startup. Each query has
one initial attempt and up to three retries. A missing Link ACK, Invalid
Byte NAK (01) or Checksum Error NAK (03) triggers a random 100–2,000 ms
wait before another attempt. The receiver stays active during the wait.
Maximum payload negotiation retains its existing retry on a missing
Data Link reply after attempts one and two within the same four-attempt cap.

No generic retry runs in the serial queue. Scheduled commands, SETs,
grouped pricing and Wake refresh keep their existing behavior.
The Linux pseudo-terminal test in `test/reboot_session.py` covers discovery
failures, session restart and schedule preservation. The delayed-start case
keeps the simulated heater silent through startup and the first complete
Operational State poll. It uses the regular polling intervals and waits for
the next commodity sample after recovery.

### Periodic read retries

Only the periodic all-commodity, present-temperature and operational-state
reads use the same four-attempt cap and randomized Link retry rules.
Application timeouts, Application NAKs, malformed replies and write failures
end the poll. Interactive reads and event-driven readbacks are unchanged.
The service loop checks the schedule after each periodic attempt, including
one that defers a retry. A command that becomes due during a poll can run
before the next poll starts. Each poll keeps its
original 60 or 30 second cadence. A retry never carries into the next poll.
Actual send times depend on serial traffic and service-loop availability.

### Operational State and commodity samples

The controller logs valid state reports even when no state query is pending.
Only a State Query Response matched to an active Operational State Query
can complete an open commodity row. The response has no transaction ID,
so a late reply arriving during another state query cannot be distinguished
from that query's reply by opcode alone.

### Request write failures

The controller waits for a Link ACK/NAK only when the serial port accepts
the full request. A failed, zero-byte or short write returns `SEND_ERROR`
immediately. An ACK already waiting at the port cannot complete that
request or establish support for a failed discovery probe.

### Link ACK validation

Only `06 00` is a Link ACK (ANSI/CTA-2045-B §8.1, Table 8-1). The receiver
consumes a malformed `06 xx` pair without sending a reply, reporting contact
or changing discovery results. A pending request keeps its original ACK
deadline. A following ACK or NAK can still complete the link exchange.

### Link ACK/NAK timing

The 200 ms receive wait and 40 ms outgoing ACK/NAK delay use
`std::chrono::steady_clock`. Partial reads share the original wait budget.
The receive wait starts after the request write returns and the outgoing
delay starts during reply preparation. Neither timestamp measures the
physical end of a frame on a USB-to-RS-485 adapter.

### Application response timing

For Basic and Intermediate DR, the controller allows 3,100 ms from the
read containing the end of the Link ACK to the first read containing the
reply (100 ms tAR plus 3,000 ms tAAR, Tables 6-3 and 6-4). A frame that
starts in time has up to 500 ms from its first read to finish (tML).
Unrelated frames do not restart the response window. Late starts go
through ordinary unsolicited processing. Maximum payload negotiation
retains its separate 3,000 ms wait for a complete reply.

The outgoing 100 ms application delay and receive deadlines use
`steady_clock`. The receiver measures frame duration from the first
serial read containing the frame to the read that completes it. The same
500 ms maximum applies during idle reception, discovery and active
exchanges. Completion at exactly 500 ms is allowed. Intermediate reads
do not restart the clock. A subsequent frame in the final read gets its
own start time. Host observations include USB buffering and scheduling
effects and cannot establish physical wire timing.

### Checksum recovery during an exchange

When a complete frame fails checksum validation, the controller records
`bad_checksum`, sends a Checksum Error Link NAK (`15 03`) and continues
matching frames within the original response deadline. The controller
does not resend the request or restart its timer. Only the SGD can
retransmit its damaged reply. A valid response already buffered behind
the damaged frame remains eligible.

If the wait expires after a checksum failure, the request returns
`bad_crc` unless a more specific result applies. This describes the
exchange. The damaged frame might have been unrelated to the request.

If the serial driver detects a hangup or hard I/O failure during either
response wait, the request returns `serial_disconnected`. The receive loop
handles recovery between exchanges. The interrupted request is never replayed.

### Intermediate reply matching

For Intermediate requests the controller checks both opcode bytes against
the transmitted request, including the reply bit in Opcode2. Shared GET and
SET opcodes also use reply length and any echoed identifier. A recognized
unmatched reply receives a Link ACK and remains visible in the serial trace
when enabled. It cannot publish a new measurement or update capabilities.
Inbound requests such as Get UTC Time are handled separately.

A matching application error retains its response code. A malformed matching
reply can return INVALID_RESPONSE. Unrelated replies alone lead to TIMEOUT.
Where a status-only success could be a delayed SET acknowledgment, the GET
continues waiting for data and reports INVALID_RESPONSE if none arrives.
A delayed reply identical in opcode, shape and identifiers to the expected
reply cannot be distinguished because there is no transaction ID.

### Public device information

`CTA_DEVICE_INFO_LOG_PATH` selects the filtered public device-information CSV.
It retains protocol/version, device type and capability information, with a separate
`equipment_id` supplied through `CTA_EQUIPMENT_ID` (blank if not supplied).
Vendor ID, device revision, model and serial fields/support flags, and firmware
fields are omitted. To retain the previous diagnostic columns locally, set
`CTA_PRIVATE_DEVICE_INFO_LOG_PATH` to a path in a private directory that already
exists; this file must not be published. The conformance runner supplies both
paths and the anonymous equipment ID. Rebuild the controller to use this schema.
Raw message logs are separate from this CSV filtering.

### Grid Guidance

Use uppercase `G` for a one-time Basic DR Grid Guidance command (`0x0C`).
Lowercase `g` sends Grid Emergency (`0x0B`).

| Input | Energy use guidance |
| --- | --- |
| 0 | Bad time to use energy |
| 1 | Neutral |
| 2 | Good or preferred time to use energy |

The controller waits for a Basic Application ACK referencing `0x0C`.
An ACK confirms receipt and support. The heater decides whether to change
its operation. Check operational state and commodity readings for its
response. The event log uses `grid_guidance` and records the indicator
in `opcode2` on command rows. This advisory has no event duration.

### Pending event notices

Use `n` to report time until a future event and `N` to report its type.
Each notice is a separate Basic DR exchange. Neither starts the event.
Send the actual event command separately at its intended start time.

For `n`, enter whole seconds or `unknown`. Zero also means unknown.
The controller rounds up to the next representable interval using
2 × code² seconds. For example, 600 seconds becomes code 18 (648 seconds).
Values above 129032 seconds use code 255. Command logs include the requested
input, encoded byte and represented interval.

For `N`, enter a decimal Basic DR opcode from this table.

| Input | Notice |
| --- | --- |
| 1 | Shed |
| 6 | Request for Power Level |
| 10 | Critical Peak |
| 11 | Grid Emergency |
| 23 | Load Up |
| 2 or `cancel` | Withdraw the pending notice with payload `19 02` |

Cancelling a notice leaves an active event and any scheduled commands intact.
Use `e` to request End Shed / Run Normal.

The controller also accepts explicit notice rows in its own `schedule.csv`.
Use the same arguments as the interactive commands and leave the final
three fields empty. These example rows announce a Shed 200 seconds ahead.
The first column is the Unix time for sending each notice.

```csv
# time,command,argument,event_id,value,units,efficiency
1900000000,n,200,shed1,,,
1900000000,N,1,shed1,,,
```

The Python master schedule and its generated rows are unchanged. The
controller does not automatically announce future events.

### Reboot

Enter `B` on its own line. The next line must be exactly `SOFT` to request
a heater reboot (`1A 00`) or `FACTORY RESET` to restore heater defaults and
reboot (`1A 01`). **Factory reset can erase the heater's configuration.**
Any other answer cancels. Reboot is interactive only in this controller.
The device API accepts `basicReboot(0)` and `basicReboot(1)`.

The SGD can also request either type of UCM reset. Reserved types get
an application NAK. After sending an application ACK to the SGD or
receiving a matching application ACK for its own request, the controller
discards the old protocol session and starts discovery again. A link ACK
alone, a NAK, timeout or failed application ACK write does not trigger
the restart. Check `reboot` and `session_reset` in `cta_events.csv`.

Both inbound modes create a fresh UCM with default protocol state. This
implementation has no persistent UCM configuration store. Host launch
options, logs and the external schedule survive both modes. The controller
does not reboot the host or send shutdown commands during a session reset.
Pending readbacks and cached load and price information are cleared.
Startup repeats support probes, payload negotiation, clock setup and
baseline queries. An SGD still booting may require another discovery
attempt if it misses the normal startup retries.

Run `python3 test/reboot_session.py` on Linux to exercise both directions
on a private pseudo-terminal. The test builds in a temporary directory.

The device API uses an atomic stop flag for the receive thread. The session
owner calls `shutDown()` and waits for it to return before restarting or
destroying the device. A subsequent `start()` clears the flag before creating
the next receiver. Keep lifecycle calls on one owner thread.

### Sleep and Wake / Refresh

The SGD sends Basic DR `14 00` (Sleep) or `15 00` (Wake / Refresh). Neither
requires an operator command. The UCM acknowledges both, keeps the serial
receiver running and pauses routine polls, temperature follow-ups, clock
updates and the automatic Outside Communication heartbeat during Sleep.
Startup, in-flight transactions, manual commands, scheduled events and
shutdown recovery can still run.

Wake also works without a preceding Sleep. A worker immediately requests
a refresh of known grid information. It reports Found in automatic mode
or after an accepted manual or scheduled Found, refreshes the last accepted
active load command and relative price when available, then requests Set
UTC Time subject to the usual clock and protocol checks. It does not force
an off-hour Simple Time Sync. The cache lasts for this controller session.

Finite durations count down during Sleep. Refresh rounds down to a
representable duration, omits expired loads and promotes the next price
when the current period ends. Durations without a known end retain their
wire codes. Acknowledged Run Normal clears the cached load. A new Sleep cancels unsent
refresh work. Routine service resumes after refresh.

If a load command or load refresh has an uncertain outcome, the controller
discards the previous load and withholds load control on subsequent Wake
requests. This includes a missing acknowledgment, a failed write or an
unusable reply. Explicit rejection or a local block leaves the prior state
unchanged. Only an accepted explicit load command or Run Normal resolves
uncertainty in that session. Connection, price and time refresh still run
when applicable within the original ten-second budget.

Check `sleep` and `wake_refresh` in `cta_events.csv` and individual command
results. The 10-second budget begins when the Basic message is processed.
A blocked serial transaction can still delay transmission. The worker
logs `deadline_exceeded` if it runs out of time. A `finished` entry means
the worker finished its attempts, not that every request was accepted.

### Simple Time Sync

By default the controller sends Basic DR `0x16` once per local hour, on the
first service pass during minute zero. The `h` command requests a single
transmission at the next available boundary. Repeated requests for the same
boundary are combined. Use `--simple-time-sync=manual` for one-shot requests
only or `--simple-time-sync=auto` for the default behavior.

The weekday occupies bits 7–5 (Sunday 0 through Saturday 6), and bits 4–0
contain the local hour (0–23). Configure the station time zone correctly.
The conformance runner uses America/Los_Angeles. Both occurrences of the
repeated fall-back hour are eligible. The skipped spring hour is omitted.
The controller skips a boundary if the system clock is unsynchronized or
the service loop misses minute zero. It never sends a stale hour to catch up.

An explicit unsupported-command or unsupported-message-type rejection stops
automatic Simple Time Sync for the session. Manual requests remain available.
Check `simple_time_sync` entries in `cta_events.csv`. The separate Intermediate
Set UTC Time startup and refresh schedule is unchanged.

### User Preference Level

Use `m` and enter a decimal preference type to read its level. Use `M`
and enter the type and level separated by a space to request a change.
For example, `1 7` requests energy reduction level 7. Both commands are
manual and use the Intermediate DR message format in section 11.5.1.

| Type | Meaning | Allowed levels |
| --- | --- | --- |
| 0 | Demand reduction | 0 (low) through 10 (high) |
| 1 | Energy reduction | 0 (low) through 10 (high) |
| 2–127 | Reserved | Rejected |
| 128–255 | Manufacturer-specific | 0–255, preserved as supplied |

The reply must match the operation and preference type. The fourth byte
contains the returned level for both GET and SET. If a valid SET reply
reports a different level, the controller records `level_mismatch` with
both values. Use `m` to check the current value again. The event names are
`get_user_preference_level` and `set_user_preference_level`.

### Activation Status

Section 11.4 describes a potentially restricted operation. Only use SET
when authorized to change the selected device function. Index 0 concerns
demand response enrollment and may change how the heater operates. These
commands are manual. No startup polling, schedule action or automatic
retry is enabled.

- Enter `d`, then the decimal activation index. Enter `0` for enrollment.
- Enter `D`, then the index and status separated by a space. Status 0
  requests deactivation and 1 requests activation.
- Indexes 128–255 and statuses 128–255 are manufacturer-specific. The
  controller preserves those numbers. It rejects reserved indexes 1–127
  and reserved statuses 2–127.

If the device requires an activation key, set `CTA_ACTIVATION_KEY_FILE`
to a private file outside the run directory before starting the controller.
Use 1–32 raw binary bytes. Every byte counts, including a trailing newline.
Append the literal word `key` after the two numbers at the SET prompt.
Never type key material into the prompt. Omitting `key` sends no key.
The serial CSV masks key and checksum bytes. The key is transmitted to the
device, so protect any external serial captures.

GET and SET replies must match both operation and index. In `cta_events.csv`
look for `get_activation_status` or `set_activation_status`. Reply byte 3 is
the index. Byte 4 is the GET status or SET activation response. SET code
0 means activation accepted, 4 means deactivation accepted, and 3 indicates
temporary lockout. A link ACK alone does not indicate acceptance.

### SGD efficiency level

Use `i` to read the current level. Use uppercase `I` to set it, then enter
a decimal integer from 0 through 10 at the prompt. Use `i` again to check
the reported level after a change. Both commands are manual.

| Level | Meaning |
| --- | --- |
| 0 | Off, if supported |
| 1–9 | Least to most efficient. Manufacturers define the operating modes. |
| 10 | Vacation, if supported |

These commands affect the device's operating mode independently of the
efficiency suggestion in an Advanced Load Up event. The controller requires
a successful Device Information reply with capability bit 8 set before
transmitting either command. A clear bit produces `capability_unsupported`.
A missing bitmap produces `capability_unknown`. Support for GET alone is
valid. A SET may return `command_not_implemented` while GET remains available.

Advanced Load Up GET and SET require bit 6 (CTA-2045-B 22.4.1.1.19).
The same local results apply when bit 6 is clear or unknown. The library
checks the matched Device Information bitmap at dispatch for interactive,
scheduled, verification and Wake requests. Basic Load Up remains available
independently of bit 6. See controller/README.md for bitmap write behavior.

Capability decisions expire on a qualifying return of communication, even
while the scheduler is waiting to retry discovery. A new discovery probe,
payload negotiation or Device Information request also clears the old
bitmap. A failed refresh leaves support unknown. Only a matched successful
Device Information reply can restore the Tier, Efficiency and Advanced
Load Up permissions.

Enter `v` to set or `x` to clear one capability bit. At the next prompt,
enter a single digit from 0 through 8 or press Enter to cancel. For Advanced
Load Up select 6. The controller requests Device Information before and
after the write (11.1.1.2 and 11.1.1.3). Check the SET result and the
separate `capability_readback` events for the selected bit and any
other bits that changed between the two readings. A matching
value may already have been present before the request. The controller
never retries the write or starts an Advanced Load Up event to test it.

Look for `get_sgd_efficiency_level` and `set_sgd_efficiency_level` in
`cta_events.csv`. The argument column contains the returned GET level or
requested SET level. The raw reply label is `sgd_efficiency_level_reply`.

### Get and Set Tier

Enter `k` to read the current tier, optional expiration and next tier.
Enter `K` and then one of the following decimal inputs at the prompt.

| Example | Effect |
| --- | --- |
| `2` | Set tier 2 without an expiration |
| `255` | Clear the active tier |
| `2 900000000` | Set tier 2 with an expiration |
| `2 900000000 3` | Set tier 2, then switch to tier 3 at expiration |

Tiers range from 0 through 6, with 255 meaning no tier. The expiration
is an absolute unsigned 32-bit count of UTC seconds since 2000-01-01.
Supply an expiration when specifying a next tier. The controller sends
these fields to the SGD, which handles the transition.

Both commands are manual. The controller requires a Device Information
reply advertising Tier Mode (capability bit 1). The event names are
`get_tier` and `set_tier`. Look for `get_set_tier_reply` in the raw log.
Section 11.1.4 specifies two-byte tiers in SET and one-byte tiers in GET
replies. A status-only success cannot complete a GET.

### Temperature observations

Get SetPoint and Get Temperature Offset run at startup and on events. The
60-second loop still reads commodity and present temperature. The 30-second
loop still reads operational state.

- At startup the controller reads SetPoint and checks capability bit 3 for
  Temperature Offset. A set bit enables current, Shed and Critical Peak
  offset discovery. A clear bit skips automatic offset reads. An unavailable
  bitmap permits one current-offset probe and success enables future reads.
- An accepted Shed, Critical Peak, Grid Emergency, Load Up, Advanced Load Up,
  power level, cycling, Run Normal or temperature SET schedules a paired
  observation after 30 seconds. A targeted offset SET reads back that same
  Basic DR code. The manual command `b` requests both current values.
- Finite events also schedule a pair 30 seconds after predicted expiration.
  Basic DR uses twice the square of the transmitted duration byte in seconds.
  Basic values 0 and 255 and Advanced Load Up values 0 and 65535 have no
  predicted end. Cycling uses nominal minutes and cannot predict random delays.
  Replacement commands supersede pending event observations. Run Normal
  replaces the pending expiration with one recovery observation.
- The scheduler checks due work after scheduled commands. Serial traffic can
  delay a read. Expiration is an observation and does not send Run Normal.
  On `z`, the controller sends Run Normal and waits for its final readback
  when accepted and at least one query is enabled. Plain `q` exits immediately
  without this recovery sequence.

In `cta_events.csv`, use `query_completed` and the event ID to follow a pair.
The source identifies startup, post-command, predicted expiration or recovery.
Temperature SET verification compares raw values and units. A change in the
reported offset alone cannot establish whether a DR event was effective.

### Serial frame recording

Reconfigure CMake and rebuild the controller to include the new library source.
The controller writes `cta_serial_frames.csv` beside `CTA_EVENT_LOG_PATH`
(default `logs/cta_serial_frames.csv`). Set `CTA_SERIAL_FRAME_LOG_PATH` to
override the filename. Use a fresh test directory for each run. Existing files
are appended to and sequence numbers restart at 1 when the controller starts.

The sequence follows controller processing order. TX timestamps follow the
serial write and RX timestamps mark frame recognition or discard. Multiple
frames can arrive in one read. Timestamps use the same local time and UTC
offset as the event log. Configure the station for Pacific time.

- `frame_hex` contains the entire observed frame. `payload_hex` excludes the
  four-byte header and checksum. Hexadecimal bytes are separated by spaces.
  Lengths and sequence numbers are decimal. Blank fields are unavailable.
- Link ACKs and NAKs occupy two bytes and have no checksum. For complete
  packets, checksum validation uses the original bytes before redaction.
- `short_write` and `write_error` show the bytes accepted by the serial port
  and the requested length. A successful write does not confirm delivery.
- `bad_checksum`, `invalid_length`, `incomplete` and `discarded` record receive
  errors. Recovery rows may contain a chunk of data with no reliable boundary.
- The recorder copies only the public prefix to its background queue.
  Hidden bytes appear as `XX` in the hex columns, including the checksum of
  sensitive frames. The `redacted` flag indicates whether any bytes were
  withheld. A valid checksum can still be reported on a masked frame.
- Device Information replies retain the opcodes and status. Set Activation
  Status retains its public fields and masks any key.
- Commissioning (`08 04`) retains the opcode and valid network or mode
  selector. Network IDs, user IDs, passwords and unexpected trailing data
  are masked. Defined two-byte control commands remain visible.
- Pass-through (`09 xx`) retains the protocol identifier and length.
  The entire encapsulated payload is masked and opcode columns are blank.
  Valid zero-payload support queries remain visible. The controller still
  rejects these unsupported message families.
- Discarded fragments are fully masked. After a damaged sensitive RX frame,
  unverified follow-on bytes can also be hidden until a complete frame
  verifies. This can hide diagnostic bytes, including incoming link replies.
  Unrecognizable or corrupted headers can prevent classification. Review
  traces before sharing. This change does not sanitize older recordings.

The recording thread flushes each row and drains on normal shutdown.
An abrupt exit can lose queued records. File errors or queue exhaustion are
reported on standard error and stop frame recording while control continues.
Check the controller log for recording errors before relying on a trace.
If the 4,096-frame queue fills, the writer stops accepting frames and
drains queued records while writes still succeed. A write failure drops
the remaining queue. Recording does not restart automatically during the
run. Consecutive sequence numbers can therefore end before the run ends.
The controller registers a failure callback with the recorder and writes
`serial_recording_failed` to the existing event log. On queue overflow the
writer reports the event when it can resume. The standard error diagnostic
is available immediately if the controller log is writable.
The existing event, commodity, device information and selected raw payload
files remain separate.
