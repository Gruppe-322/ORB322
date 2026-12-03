# Feature matching: DMA result reception on PS

The FPGA scans one query-ROM row per RUN assertion and produces one 20-byte AXI-Stream packet. The PS supplies query coordinates and a 10-bit query index before each scan. The dedicated AXI DMA S2MM channel writes the packet to DDR. `read_match.c` is a standalone single-record receiver: it takes one index and one x/y pair, arms S2MM, starts that scan and prints the record.

| Resource | Address / value |
|---|---|
| Dedicated matching DMA registers | `0x40420000`, 64 KiB hardware segment |
| Matching result reservation | `0x1E800000..0x1E8FFFFF`, 1 MiB |
| Bytes received per scan | 20 |
| DDR path | PS `S_AXI_HP1` |

The result consists of five little-endian 32-bit words:

| Byte offset | Field |
|---:|---|
| 0 | Query keypoint x, in image pixels |
| 4 | Query keypoint y, in image pixels |
| 8 | Template ID |
| 12 | Hamming distance, 0..256; smaller is better |
| 16 | Descriptor index within the winning template |

The query index is control metadata, not part of this result packet. Template IDs are `0=borreholm`, `1=dory`, `2=hals`, `3=Kridt`, `4=livoe`, `5=lundoe`, `6=testcenter`. (`ThatPlaceYouKnow` was removed: same place as borreholm.)

## Build the FPGA project

Requires Vivado 2026.1 with the Zynq-7020 device, AXI DMA, SmartConnect and PS7 IPs. The script reuses the project's existing explicit ZedBoard PS/DDR settings, so a separate installed board preset is optional.

From the repository root on the development machine:

```powershell
cd C:\path\to\ORB322
vivado -mode batch -source hw/create_matching_dma_project.tcl
```

Open `hw/build/matching_dma/matching_dma.xpr`, then run synthesis, implementation and Generate Bitstream. The top is `matching_dma_system_wrapper`. This is a separate standalone design: loading its bitstream replaces the currently loaded PL design. It does not contain the separate rBRIEF pipeline. For a combined design, add the matching module and dedicated S2MM channel to that block design, preserving the existing ORB DMA connections.

The project uses the PS FCLK at 100 MHz and its synchronized peripheral reset. The original `CONST.xdc` external `clk`/Y9 constraints do not apply to this PS block-design wrapper. ROM paths are supplied through `TEMPLATE_DIR`, relative to the repository location when the project is created.

## Build and run the receiver on the board

Requires Linux/PetaLinux on ARM, a C11 compiler, root access to `/dev/mem`, the matching FPGA design loaded, and the last 64 MiB (`0x1C000000..0x1FFFFFFF`) excluded from Linux using the board's existing `reserved-memory`/`no-map` configuration. The program checks that the result reservation is covered before accessing DMA registers. It supports the board's one-cell address/size device-tree format.

Copy this software directory to the board. From its repository copy:

```sh
cd /path/to/ORB322/sw/FeatureMatchingDma
cc -O2 -std=c11 -Wall -Wextra -Werror read_match.c -o read_match
sudo ./read_match 0 1978 31
```

When logged in as root, run `./read_match QUERY_INDEX QUERY_X QUERY_Y` directly. Query index must be 0..1023 and coordinates 0..65535. The example values match the first row of `data/nordjylland_pt.mem`; the standalone receiver does not read that file. The program prints the query index and five result fields to stdout and creates no result files. It maps the reserved buffer via `/dev/mem` with `O_SYNC`, as used by the board's existing programs; cached DMA buffers would require a corresponding cache-coherency strategy.

The receive timeout is five seconds. GPIO1 DATA at `0x41220000` is `(QUERY_Y << 16) | QUERY_X`; GPIO2 DATA at offset 8 is `(QUERY_INDEX << 1) | RUN`, where RUN is bit 0. `read_match` holds RUN low, writes both metadata values, resets and arms the dedicated S2MM channel for 20 bytes, then asserts RUN with the selected index. It waits for DMA completion, checks returned x/y against the supplied coordinates, then returns RUN low. The query index selects one of the current ROM's 1024 rows.

The result buffer avoids both `/home/root/orb/orb4k.cpp`'s mapped working area (`0x1C000000..0x1E7FFFFF`) and rBRIEF's buffers (`0x1F000000..0x1FFFFFFF`). Its ownership must remain exclusive when integrating other applications. The hardware DDR address window is a routing window, not a Linux memory reservation.

The reused ZedBoard PS settings contain negative DQS-to-clock delay values and can produce Vivado PSU skew warnings, as with the existing PS configuration. Preserve the board-specific settings and review them when building a new boot image; do not zero them just to silence warnings.
