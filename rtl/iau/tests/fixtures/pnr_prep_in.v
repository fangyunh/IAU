module tiny(clk, a, b, y_assign, y_zero, y_alias);
  input clk;
  input a;
  input b;
  output y_assign;
  output y_zero;
  output y_alias;
  wire clk, a, b, y_assign, y_zero, y_alias, n1, n2, n3;
  AND2x2_ASAP7_75t_R u1 (.A(a), .B(b), .Y(n1));
  INVx1_ASAP7_75t_R u2 (.A(n1), .Y(n2));
  INVx1_ASAP7_75t_R u3 (.A(n2), .Y(n3));
  assign y_assign = n3;
  assign y_zero = 1'b0;
  assign y_alias = a;
endmodule
