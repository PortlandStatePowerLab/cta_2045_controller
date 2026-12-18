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
c:	basic Critical Peak Event with param = 5
e:	basic End Shed Event with param = 0
g:	basic Grid Emergency Event with param = 5
i:	Get SGD Efficiency Level
I:	Set SGD Efficiency Level (prompts for 0 through 10)
k:	Get Tier
K:	Set Tier (prompts for current tier and optional transition)
l:	basic Load Up Event with param = 5
n:	basic Next Relative Price Event with param = 153 (approx 4x)
o:	basic Outside CommConnection Status with param = 1
p:	basic Power Level with param = 63 (approx 50%)
q:	shutdown
r:	basic Present Relative Price with param = 101 (approx 2x)
s:	basic Shed Event with param = 5
C:	intermediate Get Commodity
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

Each function call returns a `ResponseCode` object which indicates the success
or failure of the function call.

### Additional Testing Notes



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
- Device-information replies retain the opcodes and status. The remaining
  payload bytes are masked as `XX` in both hex fields. Recovery fragments
  following a possible oversized device-information reply are also masked.
  Treat unrecognized traffic as potentially sensitive before sharing.

The recording thread flushes each row and drains on normal shutdown.
An abrupt exit can lose queued records. File errors or queue exhaustion are
reported on standard error and stop frame recording while control continues.
Check the controller log for recording errors before relying on a trace.
The existing event, commodity, device information and selected raw payload
files remain separate.
