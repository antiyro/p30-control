# p30 controller protocol

worked out from the windows app. your box may run another firmware and behave differently, see open questions at the bottom

## connection

serial over usb (ch340, usb id `1a86:7523`), 115200 8N1

or tcp to the box ip on port 3202, the pc connects to the box. don't put the box on the internet

serial session: send RunUART, wait for the reply, send ReadSys. close with ExitUART

tcp session: connect, send IntoNET, then ReadSys

during a session the box sends a frame about every second. the app calls it disconnected after 5s of silence

one command at a time, wait for the reply before the next

name and network settings can only be changed over serial

## frame

```
DC AC | len(2) | parent(1) | sub(1) | data... | crc16(2)
```

- `len` is the body size (sub + data). total frame = len + 7
- the app sends `len` big endian but reads replies little endian, one of them is a bug. send big endian, accept both
- parent `0x01` = requests and replies, `0x00` = frames the box sends on its own
- crc is CRC-16/CCITT-FALSE (poly `0x1021`, init `0xFFFF`, no reflection, no final xor), over everything from `DC AC` to the end of the body, low byte first. `"123456789"` gives `0x29B1`
- bad crc: drop the frame, skip bytes until the next `DC`

reply body is `[sub][response code][result]...`

| code | meaning |
|---|---|
| 0 | ok |
| 1 | bad parent |
| 2 | bad sub |
| 3 | bad crc |
| 4 | in bootloader |
| 5 | boot failed |
| 6 | switched to uart |
| 7 | switched to net |
| 8 | setting failed |
| 9 | firmware error |

## commands

slots are 0 to 19, label 01 on the box is slot 0

slot modes: 0 off, 1 usb, 2 otg

| sub | name | data | notes |
|---|---|---|---|
| 0x02 | RunUART | | open serial session |
| 0x03 | ExitUART | | close it |
| 0x04 | IntoNET | | open tcp session |
| 0x07 | ReadSys | | box info, layout below |
| 0x09 | SetCHMode | [1 or 2] | mode at power on, probably 1 usb, 2 otg |
| 0x0B | SetFANMode | [1, 2 or 3] | fan speed |
| 0x0E | SetOneCHMode | [slot][mode] | result: 0 changed, 2 already in that mode, 3 no board, 4 busy, 100 suspended, 101 button held |
| 0x0F | SetAllCHMode | [mode] + 20 × `00` | |
| 0x10 | SetOneCHReboot | [slot] | result: 0 rebooted, 100 cancelled, 101 button held. the app won't send it to an empty or off slot |
| 0x11 | SetAllCHReboot | 20 × `00` | |

these exist but their data layout isn't known. `p30ctl.py send` can send them with whatever data you give it:

| sub | name | notes |
|---|---|---|
| 0x00 | RunBoot | puts the controller in its bootloader |
| 0x01 | FirmwareUpdate | firmware chunks |
| 0x06 | Reboot | reboots the controller |
| 0x08 | GetCHMode | |
| 0x0A | SetDCDC | power rail |
| 0x0C | GetNetMsg | |
| 0x0D | SetNetMsg | saved network settings, serial only |
| 0x12 | SetDevName | saved name, serial only |
| 0x64 | SetOpenVbus | |

## test vectors

| | frame |
|---|---|
| RunUART | `DC AC 00 01 01 02 4B 24` |
| ReadSys | `DC AC 00 01 01 07 EE 74` |
| ExitUART | `DC AC 00 01 01 03 6A 34` |
| reboot slot 4 | `DC AC 00 02 01 10 04 AF 91` |
| slot 0 otg | `DC AC 00 03 01 0E 00 02 2D 22` |
| slot 0 usb | `DC AC 00 03 01 0E 00 01 4E 12` |
| slot 0 off | `DC AC 00 03 01 0E 00 00 6F 02` |
| fan low | `DC AC 00 02 01 0B 01 83 1E` |

## ReadSys reply

| offset | field |
|---|---|
| 2..5 | device id, u32 le |
| 6..9 | firmware version, f32 |
| 10..15 | mac |
| 16..19 | ip |
| 20..23 | netmask |
| 24..27 | gateway |
| 28..47 | power on mode per slot |
| 48 | fan speed |
| 49..68 | slot state: high nibble = board present, low nibble = mode |
| 69 | unknown |
| 70 | name length |
| 71.. | name, ascii |

## frames the box sends on its own

- `0x08` DeviceData, about every second: 20 × (state u8 + current f32), then voltage at 101..104 and temperature at 110..113. current -1000 means not measured. state 2 is shutting down, 3 is powering up
- `0x09` ModeSwitch: someone pressed the button on the box
- `0x02`, `0x04` to `0x07`, `0x0A`: firmware update mode. stop sending if you see one

## open questions

1. does opening the serial port (dtr/rts) reset the controller or cycle the slots
2. which byte order the box really uses for `len`, and whether RunUART replies 0 or 6
3. float byte order, and the unknown bytes (ReadSys 69, DeviceData 105..109, ModeSwitch)
4. does a slot reboot or off → usb actually cut power, or just press the power button
5. what the 20 zero bytes in `0x0F` / `0x11` are for
