// SPDX-FileCopyrightText: © 2026 Adnan Saad
// SPDX-License-Identifier: Apache-2.0

`default_nettype none

module chip_core #(
    parameter NUM_INPUT_PADS  = 12,
    parameter NUM_BIDIR_PADS  = 40,
    parameter NUM_ANALOG_PADS = 2
)(
    `ifdef USE_POWER_PINS
    inout  wire VDD,
    inout  wire VSS,
    `endif
    
    input  wire clk,
    input  wire rst_n,
    input  wire [NUM_INPUT_PADS-1:0] input_in,
    output wire [NUM_INPUT_PADS-1:0] input_pu,
    output wire [NUM_INPUT_PADS-1:0] input_pd,
    input  wire [NUM_BIDIR_PADS-1:0] bidir_in,
    output wire [NUM_BIDIR_PADS-1:0] bidir_out,
    output wire [NUM_BIDIR_PADS-1:0] bidir_oe,
    output wire [NUM_BIDIR_PADS-1:0] bidir_cs,
    output wire [NUM_BIDIR_PADS-1:0] bidir_sl,
    output wire [NUM_BIDIR_PADS-1:0] bidir_ie,
    output wire [NUM_BIDIR_PADS-1:0] bidir_pu,
    output wire [NUM_BIDIR_PADS-1:0] bidir_pd,
    inout  wire [NUM_ANALOG_PADS-1:0] analog
);

    // Control inputs on input_in[2:0] (pulled low by default so external boot works floating)
    //   input_in[0] : sram_load_en   (when rst_n==0, enables loading SRAM via bidir_in[15:0])
    //   input_in[1] : sram_load_stb  (falling edge writes word & increments preload address)
    //   input_in[2] : boot_from_sram (aliases internal SRAM to 0x0000_0000 for standalone boot)
    assign input_pu = '0;
    assign input_pd = {{(NUM_INPUT_PADS-3){1'b0}}, 3'b111};

    // CPU bus signals
    wire [15:0] cpu_datain;
    wire [15:0] cpu_dataout;
    wire [31:0] cpu_address;
    wire        cpu_rnw;
    wire        cpu_hi_half;
    wire        cpu_is_mem_op;

    as32 u_as32 (
        .datain    (cpu_datain),
        .dataout   (cpu_dataout),
        .address   (cpu_address),
        .rnw       (cpu_rnw),
        .hi_half   (cpu_hi_half),
        .is_mem_op (cpu_is_mem_op),
        .clk       (clk),
        .reset_b   (rst_n)
    );
    // 16 KB Scratchpad SRAM (32 x sram512x8m8wm1)
    wire        sram_load_en   = (!rst_n) && input_in[0];
    wire        boot_from_sram = input_in[2];

    // Instruction fetch uses flat 16-bit word address; data load/store pairs {addr[11:0], hi_half}
    wire [12:0] cpu_sram_addr  = cpu_is_mem_op ? {cpu_address[11:0], cpu_hi_half} : cpu_address[12:0];
    wire        is_sram_space  = (cpu_address[31] && (cpu_address[30:13] == '0)) ||
                                 (boot_from_sram && (cpu_address[30:13] == '0));

    reg  [12:0] preload_addr_q;
    reg         preload_stb_d;

    always @(posedge clk or posedge rst_n) begin
        if (rst_n) begin
            preload_addr_q <= 13'd0;
            preload_stb_d  <= 1'b0;
        end else if (!sram_load_en) begin
            preload_addr_q <= 13'd0;
            preload_stb_d  <= 1'b0;
        end else begin
            preload_stb_d <= input_in[1];
            if (preload_stb_d && !input_in[1])
                preload_addr_q <= preload_addr_q + 13'd1;
        end
    end

    wire [12:0] sram_addr  = sram_load_en ? preload_addr_q : cpu_sram_addr;
    wire [15:0] sram_wdata = sram_load_en ? bidir_in[15:0] : cpu_dataout;
    wire        sram_wen   = sram_load_en ? (preload_stb_d && !input_in[1])
                                          : (is_sram_space && !cpu_rnw && rst_n);
    wire        sram_cen   = sram_load_en ? 1'b0 : (~is_sram_space);

    wire [3:0]  bank_sel   = sram_addr[12:9];
    wire [8:0]  word_addr  = sram_addr[8:0];
    wire        sram_clk   = ~clk;

    wire [15:0] bank_cen;
    wire [15:0] bank_wen;
    wire [15:0] bank_q [0:15];

    genvar i;
    generate
        for (i = 0; i < 16; i = i + 1) begin : gen_ctrl
            assign bank_cen[i] = sram_cen | (bank_sel != i[3:0]);
            assign bank_wen[i] = ~sram_wen;
        end
    endgenerate

    `define SRAM_PAIR(IDX) \
        `gf180mcu_xxx_ip_sram__sram512x8m8wm1 u_sram_``IDX``_lo ( \
            `ifdef USE_POWER_PINS .VDD(VDD), .VSS(VSS), `endif \
            .CLK(sram_clk), .CEN(bank_cen[IDX]), .GWEN(bank_wen[IDX]), .WEN(8'h00), \
            .A(word_addr), .D(sram_wdata[7:0]), .Q(bank_q[IDX][7:0]) \
        ); \
        `gf180mcu_xxx_ip_sram__sram512x8m8wm1 u_sram_``IDX``_hi ( \
            `ifdef USE_POWER_PINS .VDD(VDD), .VSS(VSS), `endif \
            .CLK(sram_clk), .CEN(bank_cen[IDX]), .GWEN(bank_wen[IDX]), .WEN(8'h00), \
            .A(word_addr), .D(sram_wdata[15:8]), .Q(bank_q[IDX][15:8]) \
        );

    `SRAM_PAIR(0)  `SRAM_PAIR(1)  `SRAM_PAIR(2)  `SRAM_PAIR(3)
    `SRAM_PAIR(4)  `SRAM_PAIR(5)  `SRAM_PAIR(6)  `SRAM_PAIR(7)
    `SRAM_PAIR(8)  `SRAM_PAIR(9)  `SRAM_PAIR(10) `SRAM_PAIR(11)
    `SRAM_PAIR(12) `SRAM_PAIR(13) `SRAM_PAIR(14) `SRAM_PAIR(15)
    `undef SRAM_PAIR

    assign cpu_datain = is_sram_space ? bank_q[bank_sel] : bidir_in[15:0];
    
    localparam int ADDR_PADS = NUM_BIDIR_PADS - 18;
    wire ext_mem_write = (!cpu_rnw) && (!is_sram_space) && rst_n;

    assign bidir_cs = '0;
    assign bidir_sl = '0;
    assign bidir_pu = '0;
    assign bidir_pd = '0;

    assign bidir_oe[15:0]                = {16{ext_mem_write}};
    assign bidir_oe[NUM_BIDIR_PADS-1:16] = {(NUM_BIDIR_PADS-16){1'b1}};
    assign bidir_ie                      = ~bidir_oe;

    assign bidir_out[15:0]                = cpu_dataout;
    assign bidir_out[NUM_BIDIR_PADS-3:16] = cpu_address[ADDR_PADS-1:0];
    assign bidir_out[NUM_BIDIR_PADS-2]    = cpu_rnw | is_sram_space;
    assign bidir_out[NUM_BIDIR_PADS-1]    = cpu_hi_half;

    wire _unused = &{
        1'b0,
        input_in[NUM_INPUT_PADS-1:3],
        bidir_in[NUM_BIDIR_PADS-1:16],
        cpu_address[30:ADDR_PADS],
        analog
    };

endmodule

`default_nettype wire
