# Shift-Register Bus Protocol Reference

Non-invasive capture notes for the multiplexed 7-segment display and 6 status LEDs driven through a `74HC164N` serial-in/parallel-out shift register (active-LOW outputs: `0` = ON, `1` = OFF).

## Signal Timing and Pinout

| Signal | Pico W Pin | Direction | Notes |
| --- | --- | --- | --- |
| `CLK` | `GP2` | Input | ~611 kHz (`1.64 us` period), idles HIGH, bursts of 8 pulses, MSB first on rising edge |
| `DATA` | `GP3` | Input | Serial data to `74HC164N` (`300-400 ns` hold after bit 7 rising edge) |
| `SEL1` | `GP4` | Input | Active-LOW strobe for **Units** digit |
| `SEL2` | `GP5` | Input | Active-LOW strobe for **Tens** digit |
| `SEL_LED` | `GP6` | Input | Active-LOW strobe for **6 status LEDs** bank |
| `GND` | `GND` | Ref | Common logic ground |

Logic levels on the original control board are 5 V; use resistive dividers or a level shifter to stay within 3.3 V on the Pico W inputs. The RP2040 PIO state machine runs at `62.5 MHz` (`16 ns`/cycle) and packs each burst with its strobe into an 11-bit RX FIFO word: `(byte << 3) | sel_bits`, where `sel_bits` is `(SEL_LED << 2) | (SEL2 << 1) | SEL1`:

- `0b110` (`6`): `SEL1` — Units digit
- `0b101` (`5`): `SEL2` — Tens digit
- `0b011` (`3`): `SEL_LED` — Status LEDs
- `0b111` (`7`): Idle (no strobe; burst skipped)

## 7-Segment Units Digit (`SEL1`, `GP4`)

Bit mapping (`b7` = MSB / `Q7`, `b0` = LSB / `Q0`):

| Segment | `a` | `b` | `c` | `d` | `e` | `f` | `g` | `DP` |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Bit | `b5` | `b6` | `b0` | `b2` | `b3` | `b4` | `b1` | `b7` (`0x80`) |

| Char | Segments | Hex (DP off) | Hex (DP on) | Binary (DP off) |
| --- | --- | --- | --- | --- |
| *(blank)* | — | `0xFF` | `0x7F` | `1111.1111` |
| `0` | `abcdef` | `0x82` | `0x02` | `1000.0010` |
| `1` | `bc` | `0xBE` | `0x3E` | `1011.1110` |
| `2` | `abdeg` | `0x91` | `0x11` | `1001.0001` |
| `3` | `abcdg` | `0x98` | `0x18` | `1001.1000` |
| `4` | `bcfg` | `0xAC` | `0x2C` | `1010.1100` |
| `5` | `acdfg` | `0xC8` | `0x48` | `1100.1000` |
| `6` | `acdefg` | `0xC0` | `0x40` | `1100.0000` |
| `6` *(alt)* | `cdefg` | `0xE0` | `0x60` | `1110.0000` |
| `7` | `abc` | `0x9E` | `0x1E` | `1001.1110` |
| `8` | `abcdefg` | `0x80` | `0x00` | `1000.0000` |
| `9` | `abcdfg` | `0x88` | `0x08` | `1000.1000` |
| `9` *(alt)* | `abcfg` | `0x8C` | `0x0C` | `1000.1100` |
| `-` | `g` | `0xFD` | `0x7D` | `1111.1101` |
| `_` | `d` | `0xFB` | `0x7B` | `1111.1011` |
| `E` | `adefg` | `0xC1` | `0x41` | `1100.0001` |
| `F` | `aefg` | `0xC5` | `0x45` | `1100.0101` |
| `A` | `abcefg` | `0x84` | `0x04` | `1000.0100` |
| `P` | `abefg` | `0x85` | `0x05` | `1000.0101` |
| `H` | `bcefg` | `0xA4` | `0x24` | `1010.0100` |
| `h` | `cefg` | `0xE4` | `0x64` | `1110.0100` |
| `C` | `adef` | `0xC3` | `0x43` | `1100.0011` |
| `c` | `deg` | `0xF1` | `0x71` | `1111.0001` |
| `L` | `def` | `0xE3` | `0x63` | `1110.0011` |
| `U` | `bcdef` | `0xA2` | `0x22` | `1010.0010` |
| `u` | `cde` | `0xF2` | `0x72` | `1111.0010` |
| `r` | `eg` | `0xF5` | `0x75` | `1111.0101` |
| `d` | `bcdeg` | `0xB0` | `0x30` | `1011.0000` |
| `o` | `cdeg` | `0xF0` | `0x70` | `1111.0000` |
| `n` | `ceg` | `0xF4` | `0x74` | `1111.0100` |
| `t` | `defg` | `0xE1` | `0x61` | `1110.0001` |

## 7-Segment Tens Digit (`SEL2`, `GP5`)

Bit mapping (`b7` = MSB / `Q7`, `b0` = LSB / `Q0`):

| Segment | `a` | `b` | `c` | `d` | `e` | `f` | `g` | `DP` |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Bit | `b5` | `b4` | `b2` | `b1` | `b0` | `b7` | `b6` | `b3` (`0x08`) |

| Char | Segments | Hex (DP off) | Hex (DP on) | Binary (DP off) |
| --- | --- | --- | --- | --- |
| *(blank)* | — | `0xFF` | `0xF7` | `1111.1111` |
| `0` | `abcdef` | `0x48` | `0x40` | `0100.1000` |
| `1` | `bc` | `0xEB` | `0xE3` | `1110.1011` |
| `2` | `abdeg` | `0x8C` | `0x84` | `1000.1100` |
| `3` | `abcdg` | `0x89` | `0x81` | `1000.1001` |
| `4` | `bcfg` | `0x2B` | `0x23` | `0010.1011` |
| `5` | `acdfg` | `0x19` | `0x11` | `0001.1001` |
| `6` | `acdefg` | `0x18` | `0x10` | `0001.1000` |
| `6` *(alt)* | `cdefg` | `0x38` | `0x30` | `0011.1000` |
| `7` | `abc` | `0xCB` | `0xC3` | `1100.1011` |
| `8` | `abcdefg` | `0x08` | `0x00` | `0000.1000` |
| `9` | `abcdfg` | `0x09` | `0x01` | `0000.1001` |
| `9` *(alt)* | `abcfg` | `0x0B` | `0x03` | `0000.1011` |
| `-` | `g` | `0xBF` | `0xB7` | `1011.1111` |
| `_` | `d` | `0xFD` | `0xF5` | `1111.1101` |
| `E` | `adefg` | `0x1C` | `0x14` | `0001.1100` |
| `F` | `aefg` | `0x1E` | `0x16` | `0001.1110` |
| `A` | `abcefg` | `0x0A` | `0x02` | `0000.1010` |
| `P` | `abefg` | `0x0E` | `0x06` | `0000.1110` |
| `H` | `bcefg` | `0x2A` | `0x22` | `0010.1010` |
| `h` | `cefg` | `0x3A` | `0x32` | `0011.1010` |
| `C` | `adef` | `0x5C` | `0x54` | `0101.1100` |
| `c` | `deg` | `0xBC` | `0xB4` | `1011.1100` |
| `L` | `def` | `0x7C` | `0x74` | `0111.1100` |
| `U` | `bcdef` | `0x68` | `0x60` | `0110.1000` |
| `u` | `cde` | `0xF8` | `0xF0` | `1111.1000` |
| `r` | `eg` | `0xBE` | `0xB6` | `1011.1110` |
| `d` | `bcdeg` | `0xA8` | `0xA0` | `1010.1000` |
| `o` | `cdeg` | `0xB8` | `0xB0` | `1011.1000` |
| `n` | `ceg` | `0xBA` | `0xB2` | `1011.1010` |
| `t` | `defg` | `0x3C` | `0x34` | `0011.1100` |

## Status LEDs (`SEL_LED`, `GP6`)

Unused outputs `Q2` (`b2`) and `Q3` (`b3`) can toggle in standby (e.g. `0xFB` / `1111.1011`), so they are masked high with `LED_UNUSED_MASK = 0x0C` before comparison.

| Output | `74HC164N` Pin | Bit | Single-ON Hex | Single-ON Binary | JSON Key | UI Label | Notes |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `Q7` | 13 | `b7` | `0x7F` | `0111.1111` | `pump` | `Pompa` | Circulation pump |
| `Q6` | 12 | `b6` | `0xBF` | `1011.1111` | `intervention` | `Interventie` | One-shot alert (out of wood) |
| `Q5` | 11 | `b5` | `0xDF` | `1101.1111` | `temperature` | `Temperatura` | Repeating urgent over-temp alert |
| `Q4` | 10 | `b4` | `0xEF` | `1110.1111` | `temp_prot` | `Temp. Prot.` | Repeating urgent thermal protection alert |
| `Q3` | 6 | `b3` | — | `xxxx.0xxx` | — | — | Unused, masked (`0x0C`) |
| `Q2` | 5 | `b2` | — | `xxxx.x0xx` | — | — | Unused, masked (`0x0C`) |
| `Q1` | 4 | `b1` | `0xFD` | `1111.1101` | `flame` | `Flacara` | Blinking triggers `door_open` alert |
| `Q0` | 3 | `b0` | `0xFE` | `1111.1110` | `fan` | `Ventilator` | Fan / blower |

Combined examples:

- All off (standby): `0xFF` (`1111.1111`) or `0xFB` (`1111.1011`)
- `flame` + `fan` on: `0xFC` (`1111.1100`)
- `fan` + `pump` on: `0x7E` (`0111.1110`)
