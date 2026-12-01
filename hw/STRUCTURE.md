# Feature matching: AXI input prototype

Create the combined project with `hw/create_project.tcl`. The top is
`orb_system_wrapper`; the PS supplies its clock.

```mermaid
flowchart LR
    R[rBRIEF] -->|32-bit AXI-Stream| IN[9-word input counter]
    IN --> MATCH[feature_matching_top]
    ROM[8 existing template ROMs] --> MATCH
    MATCH --> OUT[matching_dma_out]
    OUT --> DMA[Existing AXI DMA S2MM]
    DMA --> DDR[DDR / PS]
```

The input counter is inside `feature_matching_dma_top`. It reads the existing
rBRIEF packet: one header with x in bits 11:0 and y in bits 23:12, followed by
eight descriptor words. TLAST marks word nine. It arranges the bytes to match
the existing ROM-file layout and passes the complete descriptor and x/y to
the matcher. TREADY stays low while the matcher is busy.

The matcher retains the original eight-ROM scan and combinational Hamming
calculation. Only its query source changes from the Nordjylland ROM to the
received descriptor. After result acceptance it waits for another query.

The existing result sender emits five 32-bit words: x, y, template ID, Hamming
distance and descriptor index. TLAST marks the fifth word. The block design
connects this stream to the existing DMA's S2MM input.

This is an AXI connection prototype. Template files and PS software are
unchanged from the ROM-based version. The original OpenCV templates and custom
rBRIEF calculation still differ; matching quality and PS integration are later
steps. The PS demo still refers to its old DMA/GPIO setup and is not a live
receiver for this combined prototype. Timing closure and board DMA operation
are not validated.

The updated matcher and AXI testbenches feed the original first two query-ROM
descriptors through the new input and check the same expected matches as the
ROM-based design, including x/y, repeated queries and backpressure.
