module sync(
  input clk,
  input srst_n,
  input in_valid,
  input signed [15:0] in_re,
  input signed [15:0] in_im,
  output reg locked,
  output reg [6:0] cp_start,
  output reg metric_valid,
  output reg [8:0] metric_index,
  output reg [31:0] metric_value
);

reg signed [15:0] delay_re [0:63], delay_im [0:63];
reg [5:0] delay_address, delay_address_next;
reg [10:0] sample_count, sample_count_next;
reg [6:0] pair_phase, pair_phase_next;
reg complete_valid, complete_valid_next;
reg [8:0] complete_index, complete_index_next;
reg signed [19:0] accum [0:239][0:3], accum_next [0:239][0:3];
wire signed [15:0] ar, ai, br, bi;
wire signed [31:0] raw_product [0:7];
reg signed [19:0] rounded_product [0:7], term [0:3];
reg signed [20:0] term_wide [0:3], addition [0:239][0:3];
reg signed [32:0] wide, magnitude, rounded_magnitude, rounded;
reg [31:0] best_metric, best_metric_next;
reg [6:0] best_candidate, best_candidate_next, cp_start_next;
reg locked_next, metric_valid_next;
reg [8:0] metric_index_next;
reg [31:0] metric_value_next;
reg [64:0] tag_valid, tag_valid_next;
reg [8:0] tag [0:64], tag_next [0:64];
wire signed [39:0] square_re, square_im, energy_product;
wire [63:0] numerator, denominator, dividend, quotient;
wire divide_valid, divide_zero;
wire [31:0] metric;
integer i, candidate, component, tag_stage;
integer add_candidate, add_component;
integer register_candidate, register_component, register_tag;

divider_pipeline divider(
  .clk(clk),
  .srst_n(srst_n),
  .in_valid(complete_valid),
  .dividend(dividend),
  .divisor(denominator),
  .out_valid(divide_valid),
  .quotient(quotient),
  .divide_by_zero(divide_zero)
);

assign ar = delay_re[delay_address];
assign ai = delay_im[delay_address];
assign br = in_re;
assign bi = in_im;
assign raw_product[0] = ar * br;
assign raw_product[1] = ai * bi;
assign raw_product[2] = ar * bi;
assign raw_product[3] = ai * br;
assign raw_product[4] = ar * ar;
assign raw_product[5] = ai * ai;
assign raw_product[6] = br * br;
assign raw_product[7] = bi * bi;

always @* begin
  for (i = 0; i < 8; i = i + 1) begin
    wide = {raw_product[i][31], raw_product[i]};
    magnitude = wide < 0 ? -wide : wide;
    rounded_magnitude = (magnitude + 33'sd8192) >>> 14;
    // Sign-controlled mux: positive magnitude or its two's complement.
    rounded = wide[32] ? (~rounded_magnitude + 33'sd1) : rounded_magnitude;
    if (rounded > 33'sd524287) begin
      rounded_product[i] = 20'sh7ffff;
    end else if (rounded < -33'sd524288) begin
      rounded_product[i] = 20'sh80000;
    end else begin
      rounded_product[i] = rounded[19:0];
    end
  end

  term_wide[0] = {rounded_product[0][19], rounded_product[0]} +
    {rounded_product[1][19], rounded_product[1]};
  term_wide[1] = {rounded_product[2][19], rounded_product[2]} -
    {rounded_product[3][19], rounded_product[3]};
  term_wide[2] = {rounded_product[4][19], rounded_product[4]} +
    {rounded_product[5][19], rounded_product[5]};
  term_wide[3] = {rounded_product[6][19], rounded_product[6]} +
    {rounded_product[7][19], rounded_product[7]};
  for (i = 0; i < 4; i = i + 1) begin
    if (term_wide[i] > 21'sd524287) begin
      term[i] = 20'sh7ffff;
    end else if (term_wide[i] < -21'sd524288) begin
      term[i] = 20'sh80000;
    end else begin
      term[i] = term_wide[i][19:0];
    end
  end
end

assign square_re = accum[complete_index][0] * accum[complete_index][0];
assign square_im = accum[complete_index][1] * accum[complete_index][1];
assign energy_product = accum[complete_index][2] * accum[complete_index][3];
assign numerator = {24'd0, square_re} + {24'd0, square_im};
assign denominator = {24'd0, energy_product};
assign dividend = (numerator << 16) + (denominator >> 1);
assign metric = divide_zero ? 32'd0 :
  (|quotient[63:32] ? 32'hffffffff : quotient[31:0]);

// Combinational arithmetic, independent of accumulator write selection.
always @* begin
  for (add_candidate = 0; add_candidate < 240; add_candidate = add_candidate + 1) begin
    for (add_component = 0; add_component < 4; add_component = add_component + 1) begin
      addition[add_candidate][add_component] =
        {accum[add_candidate][add_component][19], accum[add_candidate][add_component]} +
        {term[add_component][19], term[add_component]};
    end
  end
end

// Each selection explicitly assigns both update and hold cases.
// Acquisition stops after sample 1518; reception/FFT continue independently.
always @* begin
  if (in_valid && sample_count < 11'd1519) begin
    sample_count_next = sample_count + 11'd1;
    delay_address_next = delay_address + 6'd1;
    if (sample_count >= 11'd64) begin
      if (pair_phase == 7'd79) begin
        pair_phase_next = 7'd0;
      end else begin
        pair_phase_next = pair_phase + 7'd1;
      end
    end else begin
      pair_phase_next = pair_phase;
    end
    if (sample_count >= 11'd1279) begin
      complete_valid_next = 1'b1;
      complete_index_next = sample_count - 11'd1279;
    end else begin
      complete_valid_next = 1'b0;
      complete_index_next = complete_index;
    end
  end else begin
    sample_count_next = sample_count;
    delay_address_next = delay_address;
    pair_phase_next = pair_phase;
    complete_valid_next = 1'b0;
    complete_index_next = complete_index;
  end

  for (candidate = 0; candidate < 240; candidate = candidate + 1) begin
    for (component = 0; component < 4; component = component + 1) begin
      if (in_valid && sample_count >= 11'd64 && sample_count < 11'd1519 &&
          sample_count >= candidate + 64 &&
          sample_count <= candidate + 1279 &&
          ((pair_phase >= (candidate % 80) &&
            pair_phase < (candidate % 80) + 16) ||
            ((candidate % 80) >= 65 &&
            pair_phase < (candidate % 80) - 64))) begin
        if (addition[candidate][component] > 21'sd524287) begin
          accum_next[candidate][component] = 20'sh7ffff;
        end else if (addition[candidate][component] < -21'sd524288) begin
          accum_next[candidate][component] = 20'sh80000;
        end else begin
          accum_next[candidate][component] = addition[candidate][component][19:0];
        end
      end else begin
        accum_next[candidate][component] = accum[candidate][component];
      end
    end
  end
end

// Tags advance with divider clocks, including bubbles in accepted samples.
always @* begin
  tag_valid_next = {tag_valid[63:0], complete_valid};
  tag_next[0] = complete_index;
  for (tag_stage = 1; tag_stage <= 64; tag_stage = tag_stage + 1) begin
    tag_next[tag_stage] = tag[tag_stage - 1];
  end
end

always @* begin
  if (divide_valid && tag_valid[64]) begin
    if (tag[64] < 9'd80) begin
      if (tag[64] == 9'd79) begin
        locked_next = 1'b1;
      end else begin
        locked_next = locked;
      end
    end else begin
      locked_next = locked;
    end
  end else begin
    locked_next = locked;
  end
end

always @* begin
  if (divide_valid && tag_valid[64]) begin
    if (tag[64] < 9'd80) begin
      if (tag[64] == 9'd79) begin
        cp_start_next = metric > best_metric ? 7'd79 : best_candidate;
      end else begin
        cp_start_next = cp_start;
      end
    end else begin
      cp_start_next = cp_start;
    end
  end else begin
    cp_start_next = cp_start;
  end
end

always @* begin
  if (divide_valid && tag_valid[64]) begin
    if (tag[64] < 9'd80) begin
      if (metric > best_metric) begin
        best_metric_next = metric;
      end else begin
        best_metric_next = best_metric;
      end
    end else begin
      best_metric_next = best_metric;
    end
  end else begin
    best_metric_next = best_metric;
  end
end

always @* begin
  if (divide_valid && tag_valid[64]) begin
    if (tag[64] < 9'd80) begin
      if (metric > best_metric) begin
        best_candidate_next = tag[64][6:0];
      end else begin
        best_candidate_next = best_candidate;
      end
    end else begin
      best_candidate_next = best_candidate;
    end
  end else begin
    best_candidate_next = best_candidate;
  end
end

always @* begin
  if (divide_valid && tag_valid[64]) begin
    metric_valid_next = 1'b1;
  end else begin
    metric_valid_next = 1'b0;
  end
end

always @* begin
  if (divide_valid && tag_valid[64]) begin
    metric_index_next = tag[64];
  end else begin
    metric_index_next = metric_index;
  end
end

always @* begin
  if (divide_valid && tag_valid[64]) begin
    metric_value_next = metric;
  end else begin
    metric_value_next = metric_value;
  end
end

always @(posedge clk) begin
  if (!srst_n) begin
    sample_count <= 0;
    delay_address <= 0;
    pair_phase <= 0;
    complete_valid <= 0;
    complete_index <= 0;
    tag_valid <= 0;
    locked <= 0;
    cp_start <= 0;
    best_metric <= 0;
    best_candidate <= 0;
    metric_valid <= 0;
    metric_index <= 0;
    metric_value <= 0;
    for (register_candidate = 0; register_candidate < 240; register_candidate = register_candidate + 1) begin
      for (register_component = 0; register_component < 4; register_component = register_component + 1) begin
        accum[register_candidate][register_component] <= 0;
      end
    end
    for (register_tag = 0; register_tag <= 64; register_tag = register_tag + 1) begin
      tag[register_tag] <= 9'd0;
    end
  end else begin
    sample_count <= sample_count_next;
    delay_address <= delay_address_next;
    pair_phase <= pair_phase_next;
    complete_valid <= complete_valid_next;
    complete_index <= complete_index_next;
    tag_valid <= tag_valid_next;
    locked <= locked_next;
    cp_start <= cp_start_next;
    best_metric <= best_metric_next;
    best_candidate <= best_candidate_next;
    metric_valid <= metric_valid_next;
    metric_index <= metric_index_next;
    metric_value <= metric_value_next;
    for (register_candidate = 0; register_candidate < 240; register_candidate = register_candidate + 1) begin
      for (register_component = 0; register_component < 4; register_component = register_component + 1) begin
        accum[register_candidate][register_component] <= accum_next[register_candidate][register_component];
      end
    end
    for (register_tag = 0; register_tag <= 64; register_tag = register_tag + 1) begin
      tag[register_tag] <= tag_next[register_tag];
    end
  end
end

always @(posedge clk) begin
  if (srst_n && in_valid && sample_count < 11'd1519) begin
    delay_re[delay_address] <= in_re;
    delay_im[delay_address] <= in_im;
  end
end

endmodule