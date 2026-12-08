module as32 (
    input  [15:0] datain,     // 16-bit instruction/data bus
    output [15:0] dataout,    // 16-bit write data (low/high half-words)
    output [31:0] address,    // full 32-bit (4 GB) byte/word address bus
    output        rnw,        // 1 = read, 0 = write
    output        hi_half,    // 0 = low 16-bit half-word, 1 = high 16-bit half-word (for 32-bit mem ops)
    output        is_mem_op,  // 1 = data load/store (use hi_half), 0 = instruction fetch
    input         clk,
    input         reset_b
);
   parameter FETCH0=3'h0, FETCH1=3'h1, EA_ED=3'h2, RDMEM=3'h3, EXEC=3'h4, WRMEM=3'h5;
   parameter PRED_C=15, PRED_Z=14, PINVERT=13, MODE_32=12, FSM_MAP1=11;
   parameter LD=3'b000, ADD=3'b001, AND=3'b010, OR=3'b011, XOR=3'b100, ROR=3'b101, ADC=3'b110, STO=3'b111;

   reg [31:0] OR_q, PC_q, result, result_q;
   reg [15:0] IR_q, IR_ext_q;          // IR_q = primary 16-bit word, IR_ext_q = 32-bit extension word
   reg [31:0] GRF_q [31:0];            // 32 x 32-bit GRF (R0=0, R15/R31=PC)
   reg [2:0]  FSM_q;
   reg [4:0]  grf_adr_q;
   reg        C_q, zero, carry, word_phase_q;

   integer idx;

   wire predicate        = (IR_q[PINVERT] ^ ((IR_q[PRED_C] | C_q) & (IR_q[PRED_Z] | zero)));
   wire predicate_datain = (datain[PINVERT] ^ ((datain[PRED_C] | C_q) & (datain[PRED_Z] | zero)));

   wire is_pc_reg        = (grf_adr_q == 5'd15) || (grf_adr_q == 5'd31);
   wire [31:0] grf_dout  = is_pc_reg ? PC_q : (GRF_q[grf_adr_q] & {32{(grf_adr_q != 5'd0)}});

   // 32-bit extended mode (IR_q[12]==1), IR_ext_q[15] selects full 32-bit reg mode vs legacy as16 imm16
   wire is_ext32         = IR_q[MODE_32] && IR_ext_q[15];
   wire [4:0] dec_src    = is_ext32 ? {IR_ext_q[14], IR_q[7:4]} : {1'b0, IR_q[7:4]};
   wire [4:0] dec_dst    = is_ext32 ? {IR_ext_q[13], IR_q[3:0]} : {1'b0, IR_q[3:0]};
   wire [31:0] imm_val   = is_ext32 ? {{20{IR_ext_q[11]}}, IR_ext_q[11:0]} : {16'h0000, IR_ext_q};

   wire skip_eaed        = !((dec_src != 5'd0) || IR_q[FSM_MAP1] || (IR_q[10:8] == STO));

   assign rnw            = !(FSM_q == WRMEM);
   assign hi_half        = word_phase_q;
   assign dataout        = word_phase_q ? grf_dout[31:16] : grf_dout[15:0];
   assign address        = (FSM_q == WRMEM || FSM_q == RDMEM) ? OR_q : PC_q;
   assign is_mem_op      = (FSM_q == RDMEM || FSM_q == WRMEM);

   // 32-bit ALU
   wire [15:0] alu16_res;
   wire        alu16_carry;
   assign {alu16_carry, alu16_res} = grf_dout[15:0] + OR_q[15:0] + (!IR_q[8] & C_q);

   always @(*) begin
       {carry, result, zero} = {C_q, 32'h0000_0000, !(|result_q)};
      case (IR_q[10:8])
         LD       : result = OR_q;
         ADD, ADC : {carry, result} = is_ext32 ? (grf_dout + OR_q + (!IR_q[8] & C_q))
                                            : {alu16_carry, 16'h0000, alu16_res};
         AND      : result = (grf_dout & OR_q);
         OR       : result = (grf_dout | OR_q);
         XOR      : result = (grf_dout ^ OR_q);
         ROR      : {result, carry} = is_ext32 ? {carry, OR_q}
                                            : {16'h0000, carry, OR_q[15:0]};
      default  : result = 32'h0000_0000;
    endcase
   end

   // 6-state FSM (16-bit & 32-bit execution + 2-cycle 32-bit mem xfers)
   always @(posedge clk or negedge reset_b)
     if (!reset_b) begin
        FSM_q        <= FETCH0;
        word_phase_q <= 1'b0;
     end else begin
        case (FSM_q)
          FETCH0 : begin
             word_phase_q <= 1'b0;
             FSM_q <= (datain[MODE_32]) ? FETCH1 : (!predicate_datain) ? FETCH0 : EA_ED;
          end
          FETCH1 : begin
             word_phase_q <= 1'b0;
             FSM_q <= (!predicate) ? FETCH0 : (skip_eaed) ? EXEC : EA_ED;
          end
          EA_ED  : begin
             word_phase_q <= 1'b0;
             FSM_q <= (!predicate) ? FETCH0 : (IR_q[FSM_MAP1]) ? RDMEM : (IR_q[10:8] == STO) ? WRMEM : EXEC;
          end
          RDMEM  : begin
             if (!word_phase_q) begin
                word_phase_q <= 1'b1;   // read low 16-bit half-word, then high 16-bit half-word
                FSM_q        <= RDMEM;
             end else begin
                word_phase_q <= 1'b0;
                FSM_q        <= EXEC;
             end
          end
          WRMEM  : begin
             if (!word_phase_q) begin
                word_phase_q <= 1'b1;   // write low 16-bit half-word, then high 16-bit half-word
                FSM_q        <= WRMEM;
             end else begin
                word_phase_q <= 1'b0;
                FSM_q        <= FETCH0;
             end
          end
          EXEC   : begin
             word_phase_q <= 1'b0;
             FSM_q <= is_pc_reg ? FETCH0 : (datain[MODE_32]) ? FETCH1 : EA_ED;
          end
          default: FSM_q <= FETCH0;
        endcase
     end

   // register address & OR_q datapath
   always @(posedge clk or negedge reset_b)
     if (!reset_b) begin
        grf_adr_q <= 5'd0;
        OR_q      <= 32'h0000_0000;
        IR_ext_q  <= 16'h0000;
     end else begin
        case (FSM_q)
          FETCH0, EXEC : {grf_adr_q, OR_q} <= {{1'b0, datain[7:4]}, 32'h0000_0000};
          FETCH1       : begin
             IR_ext_q  <= datain;
             grf_adr_q <= ( !(( (datain[15] ? {datain[14], IR_q[7:4]} : {1'b0, IR_q[7:4]}) != 5'd0) || IR_q[FSM_MAP1] || (IR_q[10:8] == STO)) )
                          ? (datain[15] ? {datain[13], IR_q[3:0]} : {1'b0, IR_q[3:0]})
                          : (datain[15] ? {datain[14], IR_q[7:4]} : {1'b0, IR_q[7:4]});
             OR_q      <= datain[15] ? {{20{datain[11]}}, datain[11:0]} : {16'h0000, datain};
          end
          EA_ED        : {grf_adr_q, OR_q} <= {dec_dst, grf_dout + OR_q};
          RDMEM        : begin
             grf_adr_q <= dec_dst;
             if (!word_phase_q) OR_q[15:0]  <= datain;
             else               OR_q[31:16] <= datain;
          end
          default      : begin
             grf_adr_q <= 5'd0;
             OR_q      <= 32'h0000_0000;
          end
        endcase
     end

   // 32-bit PC
   always @(posedge clk or negedge reset_b)
     if (!reset_b)
       PC_q <= 32'h0000_0000;
     else if (FSM_q == FETCH0 || FSM_q == FETCH1)
       PC_q <= PC_q + 32'd1;
     else if (FSM_q == EXEC)
       PC_q <= is_pc_reg ? result : PC_q + 32'd1;

   // instruction register, flags & 32x32 register file writeback
   always @(posedge clk or negedge reset_b) begin
     if (!reset_b) begin
        IR_q     <= 16'h0000;
        C_q      <= 1'b0;
        result_q <= 32'h0000_0000;
        for (idx = 0; idx < 32; idx = idx + 1)
           GRF_q[idx] <= 32'h0000_0000;
     end else begin
        if (FSM_q == FETCH0) begin
           IR_q <= datain;
        end else if (FSM_q == EXEC) begin
           C_q              <= carry;
           GRF_q[grf_adr_q] <= result;
           result_q         <= result;
           IR_q             <= datain;
        end
     end
   end
endmodule
