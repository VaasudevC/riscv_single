`timescale 1ns/1ps

module data_mem (
    input  wire        clk,
    input  wire        mem_read,    // 1 = read operation
    input  wire        mem_write,   // 1 = write operation
    input  wire [31:0] addr,        // memory address
    input  wire [31:0] write_data,  // data to write
    output reg  [31:0] read_data,   // data read out
    output reg  [31:0] io_out,      // output register
    output reg         io_valid     // output valid pulse
);

    // 2048 words covering data+stack: 0x2000–0x3FFC
    // addr[12:2] maps: 0x2000→0, 0x2FFC→511, 0x3000→1024, 0x3FFC→2047
    reg [31:0] mem [2047:0];

    integer i;
    initial begin
        for (i = 0; i < 2048; i = i + 1)
            mem[i] = 32'b0;
        io_out = 32'b0;
        io_valid = 1'b0;
    end

    // Read — combinational
    always @(*) begin
        if (mem_read)
            read_data = mem[addr[12:2]];
        else
            read_data = 32'b0;
    end

    // Write — clocked
    always @(posedge clk) begin
        io_valid <= 1'b0;  // Default: no pulse
        if (mem_write) begin
            if (addr == 32'h00008000) begin
                // Memory-mapped output register
                io_out <= write_data;
                io_valid <= 1'b1;
            end else begin
                // Regular memory write (data/stack region)
                mem[addr[12:2]] <= write_data;
            end
        end
    end

endmodule