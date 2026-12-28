# Audi TT (8N) FIS Display Protocol Reference

## Bus Configuration
- Speed: 100 kbps Fault-Tolerant CAN (ISO 11898-3)
- Controller: SJA1000 (BTR0: 0x03, BTR1: 0x4D @ 16 MHz)
- Cluster: Magneti Marelli M73 + ColorMFA (Adaptation Ch 62 = +1 Radio, +4 Nav)

## CAN Message Map
### Top Banner (Area A - Radio):
- 0x439: OSEK NM Radio Keep-Alive (DLC 6: 19 02 40 02 00 00)
- 0x660, 0x661, 0x663, 0x664: Display Control & Audio Allocation
- 0x263: Line 2 (Top-Left, 8 ASCII chars)
- 0x261: Line 1 (Top-Right, 8 ASCII chars)
- Cadence: ~800 ms

### Center Screen (Area B - Navigation):
- 0x43B: OSEK NM Navigation Keep-Alive (DLC 6: 08 02 C0 01 00 00)
- 0x604: Navigation Power Status (DLC 8: 01 00 ... -> NV1_NAV_On = 1)
- 0x6C0: Static TP 1.6 TX Channel (Nav -> Kombi)
- 0x6C1: Static TP 1.6 RX Channel (Kombi -> Nav)
- DDP Info_Typ: 0x10 (Zielführung / Target Guidance, per DDP V1.08 Table 2)
- Instruction Set 0 (MJ01 64x88 Mono & upward-compatible Color): Command 0x57 (Text String), Command 0x55 (Pixel Block)
- Instruction Set 1 (Color): Command 0x69 (Draw ROM Bitmaps, Little-Endian IDs, e.g., 0x0001 = Straight Arrow), Command 0x61 (Color Text)