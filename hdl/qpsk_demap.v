// HW3 QPSK mapping: b0 controls real sign, b1 imaginary sign.
// bits[0] is the first transmitted bit; zero maps to bit zero.
module qpsk_demap(
  input signed [15:0] real_part, imag_part,
  output reg [1:0] bits
);
    
always @* begin
  bits[0] = real_part[15];
  bits[1] = imag_part[15];
end

endmodule
