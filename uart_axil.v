// Language: Verilog 2001
`timescale 1ns/1ps

/*
 * uart_axil — AXI4-Lite slave wrapper around alexforencich/verilog-uart.
 *
 * verilog-uart uses an AXI4-Stream interface.  This wrapper provides a
 * memory-mapped register bank that the CPU can access over AXI4-Lite.
 *
 * Register map (byte addresses, 32-bit aligned):
 *   0x00  TX_DATA   [7:0]  W  — write byte to send; ignore while tx_busy
 *   0x04  RX_DATA   [8:0]  R  — [8]=rx_valid [7:0]=byte; reading clears rx_valid
 *   0x08  STATUS    [4:0]  R  — {rx_frame_error, rx_overrun_error, rx_busy, tx_busy, rx_valid}
 *   0x0C  PRESCALE [15:0] R/W — baud divisor (clk_freq / baud_rate)
 *
 * AW and W channels are accepted independently (the crossbar's default
 * pipeline registers deliver AW 1 cycle before W).
 *
 * prescale: for 100 MHz clock:  115200 baud → prescale = 868
 *                                9600   baud → prescale = 10417
 */
module uart_axil #(
    parameter DATA_WIDTH    = 32,
    parameter ADDR_WIDTH    = 8,
    parameter STRB_WIDTH    = DATA_WIDTH/8,
    parameter PRESCALE_INIT = 16'd868      // 100 MHz / 115200 baud
)
(
    input  wire                   clk,
    input  wire                   rst,

    // AXI4-Lite slave
    input  wire [ADDR_WIDTH-1:0]  s_axil_awaddr,
    input  wire [2:0]             s_axil_awprot,
    input  wire                   s_axil_awvalid,
    output wire                   s_axil_awready,
    input  wire [DATA_WIDTH-1:0]  s_axil_wdata,
    input  wire [STRB_WIDTH-1:0]  s_axil_wstrb,
    input  wire                   s_axil_wvalid,
    output wire                   s_axil_wready,
    output wire [1:0]             s_axil_bresp,
    output wire                   s_axil_bvalid,
    input  wire                   s_axil_bready,
    input  wire [ADDR_WIDTH-1:0]  s_axil_araddr,
    input  wire [2:0]             s_axil_arprot,
    input  wire                   s_axil_arvalid,
    output wire                   s_axil_arready,
    output wire [DATA_WIDTH-1:0]  s_axil_rdata,
    output wire [1:0]             s_axil_rresp,
    output wire                   s_axil_rvalid,
    input  wire                   s_axil_rready,

    // UART pins
    input  wire                   rxd,
    output wire                   txd,

    // Interrupt line to the PLIC (source 1) — OR of the STATUS register
    // bits, per the architecture doc's suggestion. Combinational, not
    // registered: the PLIC's own pending logic is what latches/holds it.
    output wire                   irq
);
/* verilator public_module */
// Prevents Verilator from inlining this module away, so the C++ harnesses
// can reach `top->uart0`'s internal TX handshake/prescale signals for
// byte-capture and backdoor writes, mirroring what the existing iverilog
// testbench (tb_uart_axi.v) does via Verilog hierarchical reference.

// ── Internal UART AXI4-Stream signals ──────────────────────────────────────
wire [7:0] m_axis_tdata;
wire       m_axis_tvalid;
reg        m_axis_tready;

reg  [7:0] s_axis_tdata  /* verilator public */;
reg        s_axis_tvalid /* verilator public */;
wire       s_axis_tready /* verilator public */;

wire tx_busy, rx_busy, rx_overrun_error, rx_frame_error;

reg [15:0] prescale_reg /* verilator public */;

// ── RX one-byte buffer ──────────────────────────────────────────────────────
reg [7:0]  rx_data_reg;
reg        rx_valid_reg;

assign irq = rx_frame_error | rx_overrun_error | rx_busy | tx_busy | rx_valid_reg;

// Accept from UART when buffer is empty
always @* m_axis_tready = !rx_valid_reg;

// ── Write channel — independent AW / W latches ─────────────────────────────
reg        aw_reg_valid;
reg [ADDR_WIDTH-1:0] aw_addr_reg;
reg        w_reg_valid;
reg [DATA_WIDTH-1:0] w_data_reg;
reg [STRB_WIDTH-1:0] w_strb_reg;
reg        bvalid_reg;

assign s_axil_awready = !aw_reg_valid;
assign s_axil_wready  = !w_reg_valid;
assign s_axil_bvalid  = bvalid_reg;
assign s_axil_bresp   = 2'b00;

// Write fires when both AW and W latches are full AND response slot is free.
wire wr_en = aw_reg_valid && w_reg_valid && (!bvalid_reg || s_axil_bready);

// ── Read channel ────────────────────────────────────────────────────────────
reg        arready_reg, rvalid_reg;
reg [DATA_WIDTH-1:0] rdata_reg;
reg [ADDR_WIDTH-1:0] araddr_saved;

assign s_axil_arready = arready_reg;
assign s_axil_rvalid  = rvalid_reg;
assign s_axil_rdata   = rdata_reg;
assign s_axil_rresp   = 2'b00;

// rd_en: accept AR when no read response is pending (or one is being consumed)
wire rd_en = s_axil_arvalid && !arready_reg && (!rvalid_reg || s_axil_rready);

// ── Sequential logic ────────────────────────────────────────────────────────
always @(posedge clk) begin
    if (rst) begin
        aw_reg_valid <= 1'b0;
        w_reg_valid  <= 1'b0;
        bvalid_reg   <= 1'b0;
        arready_reg  <= 1'b0;
        rvalid_reg   <= 1'b0;
        rx_valid_reg <= 1'b0;
        s_axis_tvalid <= 1'b0;
        prescale_reg <= PRESCALE_INIT;
        rdata_reg    <= {DATA_WIDTH{1'b0}};
    end else begin

        // ── Write path ──────────────────────────────────────────────────────
        // Latch AW address
        if (s_axil_awvalid && s_axil_awready) begin
            aw_addr_reg  <= s_axil_awaddr;
            aw_reg_valid <= 1'b1;
        end
        // Latch W data
        if (s_axil_wvalid && s_axil_wready) begin
            w_data_reg  <= s_axil_wdata;
            w_strb_reg  <= s_axil_wstrb;
            w_reg_valid <= 1'b1;
        end
        // Consume pending B response
        if (bvalid_reg && s_axil_bready) bvalid_reg <= 1'b0;
        // Perform register write when both latches ready
        if (wr_en) begin
            case (aw_addr_reg[3:2])
                2'd0: begin   // TX_DATA
                    s_axis_tdata  <= w_data_reg[7:0];
                    s_axis_tvalid <= 1'b1;
                end
                2'd3: begin   // PRESCALE
                    prescale_reg <= w_data_reg[15:0];
                end
                default: ;
            endcase
            aw_reg_valid <= 1'b0;
            w_reg_valid  <= 1'b0;
            bvalid_reg   <= 1'b1;  // wins over the bready clear above
        end

        // ── UART TX handshake ────────────────────────────────────────────────
        // Clear s_axis_tvalid after UART accepts the byte.
        // Note: if wr_en also fires this cycle it sets tvalid=1 (last wins).
        if (s_axis_tvalid && s_axis_tready) s_axis_tvalid <= 1'b0;

        // ── UART RX capture ──────────────────────────────────────────────────
        if (m_axis_tvalid && m_axis_tready) begin
            rx_data_reg  <= m_axis_tdata;
            rx_valid_reg <= 1'b1;
        end

        // ── Read path ────────────────────────────────────────────────────────
        // Clear rvalid after master accepts
        if (rvalid_reg && s_axil_rready) rvalid_reg <= 1'b0;

        arready_reg <= 1'b0;   // pulse for one cycle
        if (rd_en) begin
            arready_reg  <= 1'b1;
            araddr_saved <= s_axil_araddr;
            rvalid_reg   <= 1'b1;
            // Capture register value
            case (s_axil_araddr[3:2])
                2'd0: rdata_reg <= {24'b0, s_axis_tdata};
                2'd1: rdata_reg <= {23'b0, rx_valid_reg, rx_data_reg};
                2'd2: rdata_reg <= {27'b0, rx_frame_error,
                                           rx_overrun_error,
                                           rx_busy, tx_busy, rx_valid_reg};
                2'd3: rdata_reg <= {16'b0, prescale_reg};
                default: rdata_reg <= {DATA_WIDTH{1'b0}};
            endcase
            // Reading RX_DATA auto-clears rx_valid
            if (s_axil_araddr[3:2] == 2'd1) rx_valid_reg <= 1'b0;
        end
    end
end

// ── UART core ───────────────────────────────────────────────────────────────
uart #(
    .DATA_WIDTH(8)
) uart_inst (
    .clk            (clk),
    .rst            (rst),
    .s_axis_tdata   (s_axis_tdata),
    .s_axis_tvalid  (s_axis_tvalid),
    .s_axis_tready  (s_axis_tready),
    .m_axis_tdata   (m_axis_tdata),
    .m_axis_tvalid  (m_axis_tvalid),
    .m_axis_tready  (m_axis_tready),
    .rxd            (rxd),
    .txd            (txd),
    .tx_busy        (tx_busy),
    .rx_busy        (rx_busy),
    .rx_overrun_error(rx_overrun_error),
    .rx_frame_error (rx_frame_error),
    .prescale       (prescale_reg)
);

endmodule
