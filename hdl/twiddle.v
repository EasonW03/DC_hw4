// Pure combinational datapath; no sequential storage or clock latency.
// Signed W/F=16/14 ROM, W64^k. No real-valued arithmetic in RTL.
module twiddle(
  input [4:0] address,
  output reg signed [15:0] wr, wi
);
    
always @* begin
  case (address)
    5'd0: begin wr = 16'sh4000; wi = 16'sh0000; end
    5'd1: begin wr = 16'sh3fb1; wi = 16'shf9ba; end
    5'd2: begin wr = 16'sh3ec5; wi = 16'shf384; end
    5'd3: begin wr = 16'sh3d3f; wi = 16'shed6c; end
    5'd4: begin wr = 16'sh3b21; wi = 16'she782; end
    5'd5: begin wr = 16'sh3871; wi = 16'she1d5; end
    5'd6: begin wr = 16'sh3537; wi = 16'shdc72; end
    5'd7: begin wr = 16'sh3179; wi = 16'shd766; end
    5'd8: begin wr = 16'sh2d41; wi = 16'shd2bf; end
    5'd9: begin wr = 16'sh289a; wi = 16'shce87; end
    5'd10: begin wr = 16'sh238e; wi = 16'shcac9; end
    5'd11: begin wr = 16'sh1e2b; wi = 16'shc78f; end
    5'd12: begin wr = 16'sh187e; wi = 16'shc4df; end
    5'd13: begin wr = 16'sh1294; wi = 16'shc2c1; end
    5'd14: begin wr = 16'sh0c7c; wi = 16'shc13b; end
    5'd15: begin wr = 16'sh0646; wi = 16'shc04f; end
    5'd16: begin wr = 16'sh0000; wi = 16'shc000; end
    5'd17: begin wr = 16'shf9ba; wi = 16'shc04f; end
    5'd18: begin wr = 16'shf384; wi = 16'shc13b; end
    5'd19: begin wr = 16'shed6c; wi = 16'shc2c1; end
    5'd20: begin wr = 16'she782; wi = 16'shc4df; end
    5'd21: begin wr = 16'she1d5; wi = 16'shc78f; end
    5'd22: begin wr = 16'shdc72; wi = 16'shcac9; end
    5'd23: begin wr = 16'shd766; wi = 16'shce87; end
    5'd24: begin wr = 16'shd2bf; wi = 16'shd2bf; end
    5'd25: begin wr = 16'shce87; wi = 16'shd766; end
    5'd26: begin wr = 16'shcac9; wi = 16'shdc72; end
    5'd27: begin wr = 16'shc78f; wi = 16'she1d5; end
    5'd28: begin wr = 16'shc4df; wi = 16'she782; end
    5'd29: begin wr = 16'shc2c1; wi = 16'shed6c; end
    5'd30: begin wr = 16'shc13b; wi = 16'shf384; end
    5'd31: begin wr = 16'shc04f; wi = 16'shf9ba; end
    default: begin wr = 16'sd0; wi = 16'sd0; end
  endcase
end

endmodule
