// Port-only black boxes of the 5 SRAM bank types for kepler-formal (from .build/asap7/sram/v). sdel[4:0] is the LEF-only
// pin (no .lib/.v view): ORFS writes the LEC netlists from the database, which carries it unconnected (.sdel({_NC..}))

(* blackbox *)
module srambank_256x4x16_6t122 (
  input clk,
  input [9:0] ADDRESS,
  input [15:0] wd,
  input banksel,
  input read,
  input write,
  input [4:0] sdel,
  output [15:0] dataout
);
endmodule

(* blackbox *)
module srambank_256x4x32_6t122 (
  input clk,
  input [9:0] ADDRESS,
  input [31:0] wd,
  input banksel,
  input read,
  input write,
  input [4:0] sdel,
  output [31:0] dataout
);
endmodule

(* blackbox *)
module srambank_256x4x34_6t122 (
  input clk,
  input [9:0] ADDRESS,
  input [33:0] wd,
  input banksel,
  input read,
  input write,
  input [4:0] sdel,
  output [33:0] dataout
);
endmodule

(* blackbox *)
module srambank_256x4x40_6t122 (
  input clk,
  input [9:0] ADDRESS,
  input [39:0] wd,
  input banksel,
  input read,
  input write,
  input [4:0] sdel,
  output [39:0] dataout
);
endmodule

(* blackbox *)
module srambank_256x4x80_6t122 (
  input clk,
  input [9:0] ADDRESS,
  input [79:0] wd,
  input banksel,
  input read,
  input write,
  input [4:0] sdel,
  output [79:0] dataout
);
endmodule
