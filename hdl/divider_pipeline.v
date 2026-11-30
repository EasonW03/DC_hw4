module divider_pipeline(
  input clk,
  input srst_n,
  input in_valid,
  input [63:0] dividend,
  input [63:0] divisor,
  output reg out_valid,
  output reg [63:0] quotient,
  output reg divide_by_zero
);

reg [64:0] valid, valid_next, zero, zero_next;
reg [63:0] quotient_pipe [0:64];
reg [63:0] quotient_next [0:64];
reg [63:0] divisor_pipe [0:64]; 
reg [63:0] divisor_next [0:64];
reg [64:0] remainder_pipe [0:64]; 
reg [64:0] remainder_next [0:64];
reg [64:0] shifted_remainder [0:63];
reg out_valid_next, divide_by_zero_next;
reg [63:0] output_quotient_next;
integer stage, register_stage, arithmetic_stage;

always @* begin
  out_valid_next = valid_next[64];
  if (valid[63]) begin
    divide_by_zero_next = zero[63];
    if (zero[63]) begin
      output_quotient_next = 64'd0;
    end else begin
      output_quotient_next = quotient_next[64];
    end
  end else begin
    divide_by_zero_next = divide_by_zero;
    output_quotient_next = quotient;
  end
end

always @(posedge clk) begin
  if (!srst_n) begin
    out_valid <= 1'b0;
    quotient <= 64'd0;
    divide_by_zero <= 1'b0;
  end else begin
    out_valid <= out_valid_next;
    quotient <= output_quotient_next;
    divide_by_zero <= divide_by_zero_next;
  end
end


always @* begin
  valid_next = {valid[63:0], in_valid};
end

always @* begin
  for (arithmetic_stage = 0; arithmetic_stage < 64; arithmetic_stage = arithmetic_stage + 1) begin
    shifted_remainder[arithmetic_stage] =
      {remainder_pipe[arithmetic_stage][63:0], quotient_pipe[arithmetic_stage][63]};
  end
end

always @* begin
  if (in_valid) begin
    quotient_next[0] = dividend;
    divisor_next[0] = divisor;
    remainder_next[0] = 65'd0;
    zero_next[0] = divisor == 64'd0;
  end else begin
    quotient_next[0] = quotient_pipe[0];
    divisor_next[0] = divisor_pipe[0];
    remainder_next[0] = remainder_pipe[0];
    zero_next[0] = zero[0];
  end
  for (stage = 1; stage <= 64; stage = stage + 1) begin
    if (valid[stage - 1]) begin
      divisor_next[stage] = divisor_pipe[stage - 1];
      zero_next[stage] = zero[stage - 1];
      if (shifted_remainder[stage - 1] >= {1'b0, divisor_pipe[stage - 1]}) begin
        remainder_next[stage] = shifted_remainder[stage - 1] -
          {1'b0, divisor_pipe[stage - 1]};
        quotient_next[stage] = {quotient_pipe[stage - 1][62:0], 1'b1};
      end else begin
        remainder_next[stage] = shifted_remainder[stage - 1];
        quotient_next[stage] = {quotient_pipe[stage - 1][62:0], 1'b0};
      end
    end else begin
      divisor_next[stage] = divisor_pipe[stage];
      zero_next[stage] = zero[stage];
      remainder_next[stage] = remainder_pipe[stage];
      quotient_next[stage] = quotient_pipe[stage];
    end
  end
end

always @(posedge clk) begin
  if (!srst_n) begin
    valid <= 65'd0;
    zero <= 65'd0;
  end else begin
    valid <= valid_next;
    zero <= zero_next;
  end
  for (register_stage = 0; register_stage <= 64; register_stage = register_stage + 1) begin
    quotient_pipe[register_stage] <= quotient_next[register_stage];
    divisor_pipe[register_stage] <= divisor_next[register_stage];
    remainder_pipe[register_stage] <= remainder_next[register_stage];
  end
end

endmodule

