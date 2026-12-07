# ucontrol

control a p30 chassis from your own machine

the p30 is the 20 slot box that runs phone motherboards with no screen and no battery. there's a small controller inside it. you can turn each slot off, switch it to usb or otg, reboot it, and it sends voltage, temperature and current per slot every second

the only way to talk to it was a closed windows app. this is a small python client that does the same over the serial port, on mac or linux. no dependencies, python 3.9+

not tested on a real box yet. start with `listen` and `read`, they don't change anything

## read the box

```
python3 p30ctl.py listen --device /dev/cu.usbserial-XXXX --evidence log.jsonl
python3 p30ctl.py read   --device /dev/cu.usbserial-XXXX --evidence log.jsonl
```

`listen` opens the port and only reads. `read` asks the box for its info (firmware version, network, which slots have a board) then reads the live data for a few seconds

on linux the port is usually `/dev/ttyUSB0`. on mac use `/dev/cu.*`, not `/dev/tty.*`

every byte sent and received ends up in the `--evidence` file as json lines

## change a slot

```
python3 p30ctl.py channel-reboot --device /dev/cu.usbserial-XXXX --evidence log.jsonl \
  --channel 4 --confirm-channel 4 \
  --allowed-channels allowed.json --protected-channels protected.json

python3 p30ctl.py channel-power-cycle ...same flags... --off-seconds 5
```

slots are 0 to 19. the box's label 01 is slot 0

a slot is only touched if it's in `allowed.json` and not in `protected.json`. the two example files in the repo block everything, copy them and edit

`--dry-run` prints the exact bytes without opening anything

## what it won't do

it can only build 5 commands: open session, close session, read info, reboot a slot, set a slot mode. firmware update, bootloader, power rail and controller reboot can't be sent at all

one command at a time, no retry. if the box says it's in firmware mode the client stops writing right away

`channel-power-cycle` always turns the slot back on, even if it gets interrupted. only exception is the firmware mode stop above. then it exits with code 7 and tells you which slot may still be off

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

runs the client against a fake box (`p30sim.py`) on a pseudo terminal. no hardware needed

## protocol

everything about the frames and commands is in [docs/protocol.md](docs/protocol.md)

if you have a p30 and can check one of the open questions at the bottom, open an issue with your log

## license

mit
