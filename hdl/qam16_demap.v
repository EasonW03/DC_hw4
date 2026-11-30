module qam16_demap(
  input signed [15:0] real_part, imag_part,
  output reg [3:0] bits
);

localparam signed [15:0] THRESHOLD = 16'sd2591;

always @* begin
  bits[0] = !real_part[15];
  bits[1] = (real_part > -THRESHOLD) && (real_part < THRESHOLD);
  bits[2] = !imag_part[15];
  bits[3] = (imag_part > -THRESHOLD) && (imag_part < THRESHOLD);
end

endmodule
