`timescale 1ns/1ps

module instruction_mem (
    input  wire [31:0] addr,         // program counter value
    output wire [31:0] instruction   // 32-bit instruction fetched
);

    // 1024 words of instruction memory
    reg [31:0] mem [1023:0];

    // Deprecated: simulation-only file injection. Real/FPGA boot loads
    // programs over JTAG (see openocd.cfg / jtag_dtm.v), not $readmemh, so
    // this legacy Phase-1 core (riscv_top.v, no bus/JTAG) now boots with
    // uninitialized memory too, for consistency with that decision. This
    // breaks `make all`/`run`/`sim` until a JTAG-based loading path exists
    // for the non-AXI core as well (tracked as a known gap, not fixed here).
    // initial begin
    //     $readmemh("program.hex", mem);
    // end

    // Word-aligned fetch — divide byte address by 4
    assign instruction = mem[addr[31:2]];

endmodule