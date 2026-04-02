// Cartridge RAM
//
// Copyright (c) 2024 David Hunter
//
// This program is GPL licensed. See COPYING for the full license.

module cart_ram
  (
   input        CLK,

   input [4:0]  SIZE_LOG2,
   input [12:0] A,
   input [7:0]  DI,
   output [7:0] DO,
   input        nCE,
   input        nWE,
   input        nOE,

   input [12:0] BK_A,
   input [7:0]  BK_DI,
   output [7:0] BK_DO,
   input        BK_WR
   );

logic [12:0] bk_a;
logic [7:0]  dor, bk_dor;
(* ramstyle = "no_rw_check" *) logic [7:0] mem [0:(1<<13)-1];

always_comb begin
  bk_a = BK_A;
  if (SIZE_LOG2 == 5'd12)
    bk_a[12] = 1'b0;
end

always_ff @(posedge CLK) begin
  if (~(nCE | nOE))
    dor <= mem[A];

  if (~(nCE | nWE))
    mem[A] <= DI;
end

always_ff @(posedge CLK) begin
  bk_dor <= mem[bk_a];
  if (BK_WR)
    mem[bk_a] <= BK_DI;
end

assign DO = (nCE | nOE) ? 8'hxx : dor;
assign BK_DO = bk_dor;

endmodule
