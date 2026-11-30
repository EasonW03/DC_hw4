module fft_parallel(
  input clk,
  input srst_n,
  input in_valid,
  input [1023:0] in_re, in_im,
  output reg out_valid,
  output reg [1023:0] out_re, out_im
);
    
reg signed [15:0] input_re [0:63], input_im [0:63];
reg signed [15:0] input_re_next [0:63], input_im_next [0:63];
wire signed [15:0] stage_re [0:6][0:63], stage_im [0:6][0:63];
wire signed [15:0] twiddle_re [0:31], twiddle_im [0:31];
reg [6:0] valid, valid_next;
integer lane, register_lane, output_lane;
genvar input_lane, twiddle_index, fft_stage, butterfly_index;

always @* begin
  valid_next = {valid[5:0], in_valid};
end

always @* begin
  for (lane = 0; lane < 64; lane = lane + 1) begin
    if (in_valid) begin
      input_re_next[lane] = in_re[
        {lane[0], lane[1], lane[2], lane[3], lane[4], lane[5], 4'b0000} +: 16];
      input_im_next[lane] = in_im[
        {lane[0], lane[1], lane[2], lane[3], lane[4], lane[5], 4'b0000} +: 16];
    end else begin
      input_re_next[lane] = input_re[lane];
      input_im_next[lane] = input_im[lane];
    end
  end
end

always @(posedge clk) begin
  if (!srst_n) begin
    valid <= 7'd0;
    for (register_lane = 0; register_lane < 64; register_lane = register_lane + 1) begin
      input_re[register_lane] <= 16'sd0;
      input_im[register_lane] <= 16'sd0;
    end
  end else begin
    valid <= valid_next;
    for (register_lane = 0; register_lane < 64; register_lane = register_lane + 1) begin
      input_re[register_lane] <= input_re_next[register_lane];
      input_im[register_lane] <= input_im_next[register_lane];
    end
  end
end

always @* begin
  out_valid = valid[6];
  for (output_lane = 0; output_lane < 64; output_lane = output_lane + 1) begin
    out_re[output_lane*16 +: 16] = stage_re[6][output_lane];
    out_im[output_lane*16 +: 16] = stage_im[6][output_lane];
  end
end

generate
  // Stage zero is wiring from the bit-reversed input registers.
  for (input_lane = 0; input_lane < 64; input_lane = input_lane + 1) begin : gen_input
    assign stage_re[0][input_lane] = input_re[input_lane];
    assign stage_im[0][input_lane] = input_im[input_lane];
  end

  for (twiddle_index = 0; twiddle_index < 32; twiddle_index = twiddle_index + 1) begin : gen_twiddle
    localparam [4:0] ADDRESS = twiddle_index;
            
    twiddle rom(
      .address(ADDRESS),
      .wr(twiddle_re[twiddle_index]),
      .wi(twiddle_im[twiddle_index])
    );
  end

  for (fft_stage = 1; fft_stage <= 6; fft_stage = fft_stage + 1) begin : gen_stage
    localparam integer HALF_SIZE = 1 << (fft_stage - 1);
    localparam integer GROUP_SIZE = 2 * HALF_SIZE;

    for (butterfly_index = 0; butterfly_index < 32; butterfly_index = butterfly_index + 1) begin : gen_butterfly
    localparam integer A_INDEX = (butterfly_index / HALF_SIZE) * GROUP_SIZE +
      (butterfly_index % HALF_SIZE);
    localparam integer B_INDEX = A_INDEX + HALF_SIZE;
    localparam integer TWIDDLE_INDEX = (butterfly_index % HALF_SIZE) * (64 / GROUP_SIZE);

    butterfly bf(
      .clk(clk),
      .srst_n(srst_n),
      .in_valid(valid[fft_stage - 1]),
      .ar(stage_re[fft_stage - 1][A_INDEX]),
      .ai(stage_im[fft_stage - 1][A_INDEX]),
      .br(stage_re[fft_stage - 1][B_INDEX]),
      .bi(stage_im[fft_stage - 1][B_INDEX]),
      .wr(twiddle_re[TWIDDLE_INDEX]),
      .wi(twiddle_im[TWIDDLE_INDEX]),
      .yr(stage_re[fft_stage][A_INDEX]),
      .yi(stage_im[fft_stage][A_INDEX]),
      .zr(stage_re[fft_stage][B_INDEX]),
      .zi(stage_im[fft_stage][B_INDEX])
    );
    end
  end
endgenerate

endmodule
