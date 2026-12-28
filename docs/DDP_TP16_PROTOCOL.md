# Volkswagen / Audi DDP V1.08 & TP 1.6 Protocol

## TP 1.6 Transport Layer (Over CAN 0x6C0 / 0x6C1)
- Static connection mapping: TX on `0x6C0` (`mTp_NSL_KOM`), RX on `0x6C1` (`mTp_KOM_NSL`)
- **Half-Duplex Channel Turnaround**:
  - Per VW CAN TP 1.4 / 1.6 (Section 3.4) and DDP V1.08 (Section 4.0 & 7.5), the channel operates in **half-duplex mode**.
  - Whenever a sender transmits a Data Telegram with `EOM = 1` (e.g., `0x10`) and receives the TP Acknowledge (`0xB1`), the **direction of data transmission reverses** and the **sequence number (`SN`) resets to `0`**.
  - Per VW CAN TP 1.6.1 (Section 4 StateTables, `WAIT_SENDING S10`), after sending a TP Acknowledge (`0xBx`) that reverses channel direction, the new sender must wait at least `T3*` (`1–5 ms`) before transmitting its first `DT` or `DC` (`0xA8`) frame.
  - When the cluster sends a DDP response on `0x6C1` (such as `Init_Confirmation` `0x20`, `Init_Indication` `0x21`, `Send_Display_Data` `0x23`, or `Data_Ack` `0x27`), the controller **must** send a 1-byte TP Acknowledge (`0xB1`) on `0x6C0` before transmitting its next message.
- **Connection Setup (CS)**: `[A0 BS T1 T2 T3 T4]`
  - Standard DDP V1.08 init (Section 7.4 & 7.5): `0xA0, 0x04, 0x82, 0x82, 0x41, 0xC5` (`BlockSize = 4`)
- **Connection Acknowledge (CA)**: `[A1 04 C1 85 41 D4]` (from cluster on `0x6C1`)
- **Data Transfer (DT)**:
  - Byte 0: `[0 0 AR EOM SN(3..0)]` (`AR=0` requests ACK, `AR=1` no ACK; `SN` resets to `0` on each direction turnaround)
    - `0x10`: Single-frame message (`AR=0, EOM=1, SN=0`)
    - `0x20`: Multi-frame message Frame 1 (`AR=1, EOM=0, SN=0`)
    - `0x21`: Multi-frame message Frame 2 (`AR=1, EOM=0, SN=1`)
    - `0x11` / `0x12`: Multi-frame message final frame (`AR=0, EOM=1, SN=1` or `SN=2`)
- **Acknowledge (AK)**: `[0xB0 | Next_SN]` (e.g., `0xB1` acknowledges `SN=0`, `0xB2` acknowledges `SN=1`)
- **Disconnect (DC)**: `[0xA8]`
  - Must be sent after receiving & acknowledging `Init_Indication` (`0x21`) or `Data_Ack` (`0x27`).
  - Per DDP V1.08 Section 6.2.1 (Page 24), closing the TP channel with `0xA8` **does not** erase the displayed image in Area B.

## DDP V1.08 Application Layer

### Display Zones
- **Area A**: Top line (Radio / Telephone / High Warnings)
- **Area B**: Center window (Navigation / Telematics / MFA, 64x88 px)
- **Area C**: Bottom line (PRNDL / Outside Temp)

### 1. Initialization Orders (Post-Reset Registration — Section 6.1 & 7.1)
- **`0x00` (`Init_Request`)**: `[0x00] [SG_Addr]` (Nav `SG_Addr = 0x3B`)
- **`0x20` (`Init_Confirmation`)**: `[0x20] [InstructionSet] [LineHeight1] [LineSpace1]...` (from Kombi on `0x6C1`)
- **`0x01` (`Init_Info_Typ`)**: `[0x01] [Info_Typ]` (`Info_Typ = 0x10` for *Zielführung* / Target Guidance)
- **`0x21` (`Init_Indication`)**: `[0x21] [Area_MSB] [Area_LSB] [X_MSB] [X_LSB] [Y_MSB] [Y_LSB]` (from Kombi on `0x6C1`, e.g. `00 02 00 40 00 58` for Area B, 64x88 px)

### 2. Normal Operation Command Set (Section 7.2 & 7.3)
- **`0x02` (`Display_Request`)**:
  - Format: `[0x02] [Prio] [SG_Addr] [Info_Typ] [Heading_ASCII...]`
  - Values: Prio=`0x52` (normal infotainment), SG_Addr=`0x3B` (Nav), **Info_Typ=`0x10`** (*Zielführung* / Target guidance, Table 2 Page 21)
- **`0x23` (`Send_Display_Data`)**:
  - Format: `[0x23] [Info_ID] [Display_Free]` (from Kombi on `0x6C1`; assigns `Info_ID`, `Display_Free = 0x01`)
- **`0x09` (`Screen Layout Instruction` / *Bildaufbaubefehl*)**:
  - Format: `[0x09] [Info_ID] [Command_1...] [Command_N...] [0x08 (Info_Finished)]`
  - Closes with `0x08` (`Info_Finished`) to commit pixels to screen.
- **`0x27` (`Data_Ack`)**:
  - Format: `[0x27] [Info_ID] [Message_Displayed]` (from Kombi on `0x6C1`)
- **`0x2B` (`Error_SG`)**:
  - Format: `[0x2B] [Info_ID] [Error_Code]` (`01h`=bad opcode, `02h`=too short, `03h`=bad `Info_ID`, `04h`=invalid/uninitialized `Info_Typ`, `05h`=invalid `Command_ID`, `06h..08h`=X/Y out of bounds, `09h`=opcode not permitted in current state)
  - Per DDP V1.40 Section 7.2.12, receiving `Error_SG` requires closing the TP channel (`0xA8`) and either handling the specific error code or performing a full DDP re-initialization (`0x00` / `0x01`).
- **`0x05` (`Delete_Request`)**:
  - Format: `[0x05] [Info_ID]` (releases Area B back to MFA/ColorMFA; confirmed by Kombi with `0x25` `Delete_Ack`)

### 3. Screen Layout Drawing Commands (Section 7.3.1 & 7.3.2)
- **Instruction Set 0 (MJ01 64x88 Monochrome & supported by all upward-compatible clusters)**:
  - **`Command 0x55` (Graphical Pixel Block)**: `[0x55] [Len] [WriteMode] [X_lo] [X_hi] [Y_lo] [Y_hi] [PixelBytes...]`
  - **`Command 0x57` (Text String Output)**: `[0x57] [Len] [Status] [X_lo] [X_hi] [Y_lo] [Y_hi] [ASCII...]`
    - `Status`: Bits 1..0 = WriteMode (`10b` = Overwrite `0x02`, `11b` = OR `0x03`), Bits 4..2 = Font (`000b` = 6x7, `001b` = 7PS proportional), Bit 5 = Center (`0x20` centers text horizontally)
- **Instruction Set 1 (Color Combination Displays)**:
  - **`Command 0x60` (Set Background)**: `[0x60] [Len=0x09] [BgMode] [X_lo] [X_hi] [Y_lo] [Y_hi] [W_lo] [W_hi] [H_lo] [H_hi]`
  - **`Command 0x61` (Color Text String)**: `[0x61] [Len] [Font_Format] [TextAttr] [X_lo] [X_hi] [Y_lo] [Y_hi] [ASCII...]`
  - **`Command 0x69` (Draw ROM Bitmaps)**: `[0x69] [Len] [X_lo] [X_hi] [Y_lo] [Y_hi] [Bmp_lo] [Bmp_hi]`
    - `0x0001`: Straight On
    - `0x0002`: Slight Right (45°)
    - `0x0003`: Standard Right Turn (90°)
    - `0x0007`: Slight Left (45°)
    - `0x0008`: Standard Left Turn (90°)
    - `0x000A`: Highway Exit Right
    - `0x0030`: Destination Reached (Flag/Pin)