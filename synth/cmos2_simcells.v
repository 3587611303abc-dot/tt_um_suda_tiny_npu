module \$_NOT_ (input A, output Y); assign Y = ~A; endmodule
module \$_NAND_ (input A, input B, output Y); assign Y = ~(A & B); endmodule
module \$_NOR_ (input A, input B, output Y); assign Y = ~(A | B); endmodule
module \$_DFF_P_ (input D, input C, output reg Q); always @(posedge C) Q <= D; endmodule
