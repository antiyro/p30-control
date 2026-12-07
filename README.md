# p30-control

control a p30 chassis from your own machine

the p30 is the 20 slot box that runs phone motherboards with no screen and no battery. there's a small controller inside it. you can turn each slot off, switch it to usb or otg, reboot it, and it sends voltage, temperature and current per slot every second

the only way to talk to it was a closed windows app. this is a small python client that does the same over the serial port or the network, on mac or linux. no dependencies, python 3.9+

## warning

use it at your own risk. the protocol was worked out from the windows app, it may not be up to date with the firmware on your p30. a wrong command can leave slots off or put the controller in a state you can't get it out of. start with `listen` and `read`, they don't change anything

## read the box

```
python3 p30ctl.py listen --device /dev/cu.usbserial-XXXX --evidence log.jsonl
python3 p30ctl.py read   --device /dev/cu.usbserial-XXXX --evidence log.jsonl
```

`listen` opens the port and only reads. `read` asks the box for its info (firmware version, network, which slots have a board) then reads the live data for a few seconds

on linux the port is usually `/dev/ttyUSB0`. on mac use `/dev/cu.*`, not `/dev/tty.*`

over the network use `--host 192.168.1.50` instead of `--device` (port 3202 by default, `--host ip:port` to change it). don't put the box on the internet

every byte sent and received ends up in the `--evidence` file as json lines

## commands

| command | what it does |
|---|---|
| `channel-reboot --channel N` | reboot one slot |
| `channel-power-cycle --channel N --off-seconds S` | turn one slot off, wait, back to usb |
| `channel-mode --channel N --mode off\|usb\|otg` | set one slot |
| `all-mode --mode off\|usb\|otg` | set every slot |
| `all-reboot` | reboot every slot |
| `boot-mode --mode usb\|otg` | mode the slots start in at power on |
| `fan --speed 1\|2\|3` | fan speed |
| `send --sub SUB --data HEX` | send any command with any data |

all of them take `--device` or `--host`, and `--evidence`

```
python3 p30ctl.py channel-mode --device /dev/cu.usbserial-XXXX --evidence log.jsonl --channel 4 --mode otg
python3 p30ctl.py fan --host 192.168.1.50 --evidence log.jsonl --speed 1
python3 p30ctl.py send --device /dev/cu.usbserial-XXXX --evidence log.jsonl --sub SetDCDC --data 01
```

slots are 0 to 19. the box's label 01 is slot 0

`send` takes the sub-command as a number (`0x0A`) or a name (`SetDCDC`). the commands with no known data layout (firmware update, bootloader, controller reboot, power rail, network and name settings) only go through `send`, see [docs/protocol.md](docs/protocol.md)

`--dry-run` prints the exact bytes without opening anything

optional for the slot commands: `--allowed-channels allowed.json` and `--protected-channels protected.json` to limit which slots can be touched, `--confirm-channel N` to type the slot twice. examples in the repo

## how it behaves

one command at a time, no retry. if the box says it's in firmware mode the client stops writing right away

`channel-reboot` won't touch an empty or off slot, like the windows app. `channel-power-cycle` only runs on a slot in usb mode and always turns it back on, even if it gets interrupted. only exception is the firmware mode stop above. then it exits with code 7 and tells you which slot may still be off

## exit codes

| code | meaning |
|---|---|
| 0 | done |
| 1 | internal error |
| 2 | refused before opening anything |
| 3 | no reply, outcome unknown |
| 4 | the box said no |
| 5 | port error |
| 6 | refused after reading the box, or firmware mode stop |
| 7 | firmware mode stop during a power cycle, slot may be off |
| 130 | interrupted |

## tests

```
make test
```

runs the client against a fake box (`p30sim.py`) on a pseudo terminal and a local socket. no hardware needed

## protocol

everything about the frames and commands is in [docs/protocol.md](docs/protocol.md)

if you have a p30 and can check one of the open questions at the bottom, open an issue with your log

## license

mit
