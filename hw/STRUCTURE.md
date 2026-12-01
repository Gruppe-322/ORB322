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

    FM --> RESULT["hot_tob outputs:<br/>scan_done + global best result"]
```

`global_best_template` is a 4-bit ID. `global_best_distance` and `global_best_index` identify the winning Hamming distance and descriptor row. `scan_done` indicates that the single 1024-address scan has completed.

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
```

## Source-file map

- `shared_sources/hot_top.vhd`: wrapper entity `hot_tob`; exports scan status and the global best result.
- `shared_sources/feature_matching_top.vhd`: static 8-candidate matcher with one Hamming-distance unit and minimum accumulator per candidate.
- `shared_sources/template_rom.vhd`: synchronous 1024 × 256-bit descriptor ROM.
- `shared_sources/hamming_distance_unit.vhd`: computes a 256-bit Hamming distance.
- `shared_sources/best_distance_unit.vhd`: records a template's minimum distance and descriptor index.
- `shared_sources/best_template_selector.vhd`: generic minimum selector over packed per-template results.
- `shared_sources/template_store_8.vhd`: named eight-ROM utility used by its testbench; the active matcher instantiates its candidate ROMs directly.
- `shared_sims/testbench_best_template_selector.vhd`, `shared_sims/testbench_best_template_selector_13.vhd`, and `shared_sims/testbench_template_store_8.vhd`: simulation testbenches.
