# VHDL project structure

## Static matcher: 8 templates

The controller scans all 1024 candidate descriptor addresses once. All eight candidate ROMs and Hamming-distance units operate in parallel, and each candidate keeps its own best distance and descriptor index. Nordjylland remains the query ROM only.

The ROM depth is 1024 descriptors per template. Shorter files are zero-padded; longer files are truncated to their first 1024 rows.

```mermaid
flowchart TB
    CLK([clk]) --> TOP["hot_tob"]
    TOP --> FM["feature_matching_top"]

    subgraph FM_DETAIL["feature_matching_top"]
        CTRL["scan_process<br/>address controller"]
        QUERY["nordjylland_query_rom<br/>Nordjylland.mem, address 0"]
        ROMS["8 named candidate template_rom instances"]
        HAM["8 × hamming_distance_unit"]
        GATE["All-zero padding filter"]
        BEST["8 × best_distance_unit<br/>one running minimum per candidate"]
        SELECT["best_template_selector<br/>minimum of 8 scores"]

        CTRL -->|"scan_address"| ROMS
        ROMS --> HAM
        QUERY -->|"query descriptor"| HAM
        ROMS -.->|"descriptor nonzero flags"| GATE
        CTRL -->|"read_valid + descriptor index"| GATE
        HAM -->|"8 Hamming distances"| BEST
        GATE -->|"per-template update enables"| BEST
        BEST -->|"8 packed distances + indices"| SELECT
        SELECT -->|"global distance, template ID, index"| RESULT
    end

    FM --> RESULT["hot_tob outputs:<br/>scan_done + result_valid + global best result"]
```

`global_best_template` is a 4-bit ID. `global_best_distance` and `global_best_index` identify the winning Hamming distance and descriptor row. `scan_done` indicates that the single 1024-address scan has completed.

After the final descriptor has been processed, `result_valid` stays high and the global result stays stable until `result_ready` is sampled high on a rising clock edge. The controller then enters `RESULT_ACCEPTED` and keeps `result_valid` low, so the result is handed off exactly once. `result_ready` defaults to low when unconnected. `scan_done` remains high after acceptance; it indicates scan completion, not completion of a DMA write to DDR. Both handshake signals use `clk`.

`aresetn` defaults to high for the original one-shot interface. Driving it low on a clock edge resets the controller and clears every minimum accumulator; releasing it starts a fresh scan. `TEMPLATE_DIR` defaults to the legacy simulation-relative path. The DMA project supplies an absolute path derived from the repository location, so synthesis does not depend on the simulator's working directory.

## DMA output

`feature_matching_dma_top` connects the matcher handshake to `matching_dma_out`. The PS selects a query row (0..1023), supplies its x/y metadata, arms S2MM for 20 bytes, and then asserts RUN. The matcher scans all candidate rows and emits one five-word result: x, y, template ID, Hamming distance, and best candidate descriptor index. The PS repeats this transaction for each query row it wants to test. `TKEEP` is `1111`; `TLAST` marks the descriptor-index word. Data and control remain stable while `TREADY` is low.

```mermaid
flowchart LR
    MATCH[feature_matching_top] -->|result_valid / result_ready| TX[matching_dma_out]
    TX -->|32-bit AXI-Stream| DMA[Dedicated AXI DMA S2MM]
    DMA -->|PS HP1| DDR["DDR result: 0x1E800000"]
    PS[PS software] -->|GP0 / AXI-Lite: 0x40420000| DMA
    DDR --> PS
```

Run `hw/create_matching_dma_project.tcl` to create the separate PS/DDR project in `hw/build/matching_dma/`. It uses `shared_bd/matching_dma/create_bd.tcl` and the existing explicit ZedBoard PS settings. The original project script keeps `hot_tob` as its default top when no block design is present. The dedicated project does not import the external `clk`/Y9 constraint: all matcher and DMA logic uses the PS FCLK and peripheral reset.

The PS receiver arms a 20-byte receive in the matching result region `0x1E800000..0x1E8FFFFF`. GPIO1 DATA at `0x41220000` carries `(y << 16) | x`; GPIO2 DATA at offset 8 carries `(query_index << 1) | RUN`, where RUN is bit 0. DMA completion, rather than `scan_done` or stream acceptance, determines when PS can read the DDR record. The query ROM remains the existing 1024-row Nordjylland memory for this test; a future query-descriptor source can replace it.

| Template ID | Memory file |
|---:|---|
| 0 | `borreholm.mem` |
| 1 | `dory.mem` |
| 2 | `hals.mem` |
| 3 | `Kridt.mem` |
| 4 | `livoe.mem` |
| 5 | `lundoe.mem` |
| 6 | `testcenter.mem` |
| 7 | `ThatPlaceYouKnow.mem` |

The query ROM separately reads `Nordjylland.mem`, at address 0; it is not part of the candidate list.

## Testbenches

```mermaid
flowchart LR
    TB4["testbench_best_template_selector<br/>4 candidates"] --> SELECT["best_template_selector"]
    TB13["testbench_best_template_selector_13<br/>13 candidates"] --> SELECT
    TBSTORE["testbench_template_store_8"] --> STORE["template_store_8"]
    STORE --> ROM["template_rom × 8"]
    TBRESULT["testbench_feature_matching_result"] --> TOP["hot_tob → feature_matching_top"]
```

## Source-file map

- `shared_sources/hot_top.vhd`: wrapper entity `hot_tob`; exports scan status, the global best result, and the result handshake.
- `shared_sources/feature_matching_top.vhd`: static 8-candidate matcher with one Hamming-distance unit and minimum accumulator per candidate.
- `shared_sources/template_rom.vhd`: synchronous 1024 × 256-bit descriptor ROM.
- `shared_sources/hamming_distance_unit.vhd`: computes a 256-bit Hamming distance.
- `shared_sources/best_distance_unit.vhd`: records a template's minimum distance and descriptor index.
- `shared_sources/best_template_selector.vhd`: generic minimum selector over packed per-template results.
- `shared_sources/template_store_8.vhd`: named eight-ROM utility used by its testbench; the active matcher instantiates its candidate ROMs directly.
- `shared_sims/testbench_best_template_selector.vhd`, `shared_sims/testbench_best_template_selector_13.vhd`, and `shared_sims/testbench_template_store_8.vhd`: simulation testbenches.
- `shared_sims/testbench_feature_matching_result.vhd`: verifies result timing, stable data while waiting, immediate and delayed acceptance, and exactly one handoff through `hot_tob`.
- `shared_sources/matching_dma_out.vhd`: three-word AXI-Stream result sender for DMA S2MM.
- `shared_sources/feature_matching_dma_top.vhd`: connects matcher and sender with a shared clock/reset.
- `shared_sims/testbench_matching_dma_out.vhd`: verifies word order, full-width values, backpressure, packet boundaries, reset and subsequent packets.
- `shared_sims/testbench_feature_matching_dma.vhd`: verifies query/coordinate capture, the complete matcher-to-stream path, delayed DMA readiness, one packet per scan and rescanning after reset.
