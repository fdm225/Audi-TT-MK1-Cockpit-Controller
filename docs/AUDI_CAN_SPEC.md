# Audi TT (8N) PQ34 Infotainment CAN Specification

## Physical & Bus Layer
- **Standard**: ISO 11898-3 Low-Speed Fault-Tolerant CAN (LSFT)
- **Baud Rate**: 100 kbps
- **Hardware**: Philips/NXP SJA1000 (PeliCAN Mode) + TJA1054 Transceiver
- **Clock**: 16.0 MHz Crystal -> BTR0 = 0x03, BTR1 = 0x4D
- **Identifier Format**: Standard 11-bit IDs (CAN 2.0A)

## Cluster Configuration
- **Control Unit**: 17 - Dashboard (Magneti Marelli M73 + ColorMFA)
- **Adaptation Channel 62**:
  - `+1` = Radio (Concert II / Symphony II)
  - `+4` = Navigation (NSL / RNS-D / RNS-E)
  - Configured value: `5` (Radio + Nav) or `7` (Radio + Phone + Nav)

## CAN Message Map

### 1. Top Line Audio Banner (Area A)
- **Cadence**: ~800 ms cyclic broadcast
- **0x439** (`mNM_Radio`): OSEK Direct NM Keep-Alive (DLC 6: `19 02 40 02 00 00`)
- **0x660** (`mFM_AM_1`): Tuner state (DLC 8: `01 01 4A 19 2E 27 00 00`)
- **0x661** (`mRadio_4`): Radio power state (DLC 8: `83 01 12 A0 00 00 00 00`)
- **0x663** (`mNF_Quelle`): Audio source management (DLC 8: `01 01 12 A0 00 00 12 00`)
- **0x664** (`mTP_Mem_1`): TP memo status (DLC 8: `01 02 12 00 00 00 00 00`)
- **0x263** (`mRadio_2`): Line 2 / Top-Left text (8 ASCII chars)
- **0x261** (`mRadio_1`): Line 1 / Top-Right text (8 ASCII chars)

### 2. Main Center Screen (Area B - Navigation)
- **0x43B** (`mNM_NAVI`): OSEK Direct NM Navigation Keep-Alive (DLC 6: `08 02 C0 01 00 00`)
- **0x604** (`mNAV_1`): Navigation power status (DLC 8: Byte 0 Bit 0 = `NV1_NAV_On = 1`)
- **0x6C0** (`mTp_NSL_KOM`): Static TP 1.6 Transport TX (CANDIP -> Instrument Cluster)
- **0x6C1** (`mTp_KOM_NSL`): Static TP 1.6 Transport RX (Instrument Cluster -> CANDIP)

### 3. Display Status Monitoring
- **0x627** (`mKombi_K4`): Cluster Display Status (DLC 8, 500 ms cycle)
  - Byte 0 (`data[0]`), Bit 0: `KO4_Disp_Request` (1 = Refresh requested by Kombi)
  - Byte 0 (`data[0]`), Bit 1: `KO4_Disp_Ack` (1 = Display data received)
  - Byte 0 (`data[0]`), Bit 2: `KO4_Disp_Busy` (1 = Display occupied by high-priority warning)
  - Byte 0 (`data[0]`), Bit 3: `KO4_code_no_ack` (1 = Radio comfort coding not understood)
  - Byte 0 (`data[0]`), Bit 7: `KO4_Disp_Ft_auf` (1 = Driver's door opened)
  - Bytes 1..7 (`data[1..7]`): `KO4_User_field1..7` (SG address occupying each display zone: `0x28`=Kombi, `0x39`=Radio, `0x3A`=Phone, `0x3B`=Nav)