# Audi TT 8N Centre DIS Protocol (CAN 0x6C0 / 0x6C1)

Source: pcbbc's reverse engineering of the RNS-E with a TT 8N cluster
(`Instrument Cluster Circuit Board | Audi TT Forum.pdf`) and the CANhack.de thread
(`Displaying data via CAN on the Audi FIS | CANhack.de.pdf`).

> This is **not** DDP V1.08/V1.40. It is the old 3-wire (3LB) FIS command set
> carried over CAN. Our earlier DDP tests explain themselves with this:
> `0B 02 <op>` = unknown command, `0B 03 52` = Region command with bad length.

## Channel (transport)
| Direction | Frame | Meaning |
|---|---|---|
| Kombi → NAV | `A0 0F 00` | Cluster opens the channel (the cluster always opens it) |
| NAV → Kombi | `A1 0F 00` | Accept. **3 bytes only**: the 6-byte TP 1.6 form is ignored |
| Kombi → NAV | `A3 ..` | Connection test → answer `A1 0F 00` |
| either | `A8` | Close the channel |

Data packets, byte 0:
- High nibble `2` = body packet (7 payload bytes, not acknowledged)
- High nibble `1` = end-of-frame packet (remaining bytes, must be acknowledged)
- Low nibble = sequence number. It increments with **every** packet and wraps `F` → `0` (it is not reset per message).
- Acknowledge = `Bn`, where n = the next expected sequence number.
- **8N limit:** 6 packets × 7 bytes = 42 bytes per frame, or the cluster's buffer overruns.

## Commands (inside a frame, can be concatenated)
### `52` Region
`52 05 <flags> <x> <y> <w> <h>`
- Flags: `0x80` claim (1 = claim, 0 = clip), `0x02` clear, `0x01` colour (0 = black, 1 = red)
- Allowed claim areas: centre `0,27,64,48`; centre+lower `0,27,64,61`; whole screen `0,0,64,88`
- The RNS-E claims the centre area with `52 05 82 00 1B 40 30`.

### `57` Write text
`57 <n> <flags> <x> <y> <chars…>` (n = 3 + number of characters)
- Flags: `0x20` centre; `0x0C` font (`00` fixed, `04` proportional, `08` graphics tiles); `0x03` colour (`00` black/transparent, `01` xor, `02` red/black, `03` red/transparent)
- Coordinates appear to be relative to the claimed region (the RNS-E writes at y = 5, 21, 31, 41).
- Characters use "AUDSCII": lower-case `a`–`p` are `0x01`–`0x10`. `0xD7` clears to the end of the line on the 8N.

### `55` Bitmap line (not supported by all clusters)
`55 0B <mode> 00 <y> <8 bytes>`

### `39` Commit
Copies the back buffer to the LCD.

## Example (RNS-E → TT 8N)
```
6C0: 16 52 05 82 00 1B 40 30      claim + clear centre area
6C1: B7
6C0: 27 57 0E 02 00 15 65 65 ...  write lines of 'e' (blank tiles)
6C1: BE
```

## Notes
- The cluster also sends version info to the nav unit (e.g. `22 09 20 43 50 01 17 44` / `13 31 36 00 30 30 34 00`), which must be acknowledged.
- Only one nav device may talk on 0x6C0/0x6C1. With a real nav unit fitted you have to sit in between as a gateway.

