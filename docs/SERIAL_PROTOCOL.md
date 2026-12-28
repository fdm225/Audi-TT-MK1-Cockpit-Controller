# Android <-> CANDIP Serial Protocol

## Physical Interface
- USB-to-RS232 (FTDI / CH340 / CP2102) to ATmega162 USART0
- Baud Rate: 115,200 baud, 8-N-1

## Packet Framing
All serial packets adhere to standard framing:
`[STX] [OPCODE] [LENGTH] [PAYLOAD...] [ETX]`
- `STX` = `0x02`
- `ETX` = `0x03`
- `LENGTH` = Number of payload bytes (0 to 64)

## Opcode Table

### Radio Display Control (Area A)
- **`0x10` (`SET_RADIO_BOTH`)**:
  - Length: 16 bytes
  - Payload: `[8 Bytes Left Text (0x263)] [8 Bytes Right Text (0x261)]`
  - Starts ~800 ms CAN broadcast timer for 0x439, 0x660-0x664, 0x261, 0x263.
- **`0x11` (`UPDATE_LEFT`)**:
  - Length: 8 bytes
  - Payload: `[8 Bytes Left Text]` (used for marquee scroll)
- **`0x12` (`UPDATE_RIGHT`)**:
  - Length: 8 bytes
  - Payload: `[8 Bytes Right Text]` (used for marquee scroll)
- **`0x13` (`CLEAR_RADIO`)**:
  - Length: 0 bytes
  - Action: Halts transmission of radio IDs immediately; top line reverts to ColorMFA.

### Navigation Maneuver Control (Area B)
- **`0x20` (`SET_NAV_MANEUVER`)**:
  - Length: 3 + N bytes
  - Payload: `[BITMAP_ID_LO] [BITMAP_ID_HI] [BAR_GRAPH_PERCENT (0-100)] [STREET_ASCII...]`
  - Action: Initiates TP 1.6 / DDP sequence on 0x6C0 to display maneuver icon, distance bar, and street text.
- **`0x21` (`CLEAR_NAV`)**:
  - Length: 0 bytes
  - Action: Sends DDP `Delete_Request` (`0x05`) on 0x6C0, releasing Area B back to ColorMFA gauges.

### System Diagnostics
- **`0x01` (`PING`)**: Heartbeat / keep-alive. CANDIP replies with `PONG` (`0x01`).