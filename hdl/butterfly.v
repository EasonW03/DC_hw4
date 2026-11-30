module butterfly(
    input clk,
    input srst_n,
    input in_valid,
    input signed [15:0] ar, ai,
    input signed [15:0] br, bi,
    input signed [15:0] wr, wi,
    output reg signed [15:0] yr, yi,
    output reg signed [15:0] zr, zi
);

wire signed [31:0] product [0:3];
reg signed [15:0] rounded_product [0:3];
reg signed [15:0] result [0:5];
reg signed [16:0] sum [0:5];
reg signed [32:0] wide, magnitude, rounded_magnitude, rounded;
reg signed [15:0] yr_next, yi_next, zr_next, zi_next;
integer i;

assign product[0] = wr * br;
assign product[1] = wi * bi;
assign product[2] = wr * bi;
assign product[3] = wi * br;

// Fixed-bound procedural loops describe parallel combinational hardware.
always @* begin
  for (i = 0; i < 4; i = i + 1) begin
    wide = {product[i][31], product[i]};
    magnitude = wide < 0 ? -wide : wide;
    rounded_magnitude = (magnitude + 33'sd8192) >>> 14;
    // Sign-controlled mux: positive magnitude or its two's complement.
    rounded = wide[32] ? (~rounded_magnitude + 33'sd1) : rounded_magnitude;
    if (rounded > 33'sd32767) begin
      rounded_product[i] = 16'sh7fff;
    end else if (rounded < -33'sd32768) begin
      rounded_product[i] = 16'sh8000;
    end else begin
      rounded_product[i] = rounded[15:0];
    end
  end

  sum[0] = {rounded_product[0][15], rounded_product[0]} -
    {rounded_product[1][15], rounded_product[1]};
  sum[1] = {rounded_product[2][15], rounded_product[2]} +
    {rounded_product[3][15], rounded_product[3]};
  for (i = 0; i < 2; i = i + 1) begin
    if (sum[i] > 17'sd32767) begin
      result[i] = 16'sh7fff;
    end else if (sum[i] < -17'sd32768) begin
      result[i] = 16'sh8000;
    end else begin
      result[i] = sum[i][15:0];
    end
  end

  sum[2] = {ar[15], ar} + {result[0][15], result[0]};
  sum[3] = {ai[15], ai} + {result[1][15], result[1]};
  sum[4] = {ar[15], ar} - {result[0][15], result[0]};
  sum[5] = {ai[15], ai} - {result[1][15], result[1]};
  for (i = 2; i < 6; i = i + 1) begin
    if (sum[i] > 17'sd32767) begin
      result[i] = 16'sh7fff;
    end else if (sum[i] < -17'sd32768) begin
      result[i] = 16'sh8000;
    end else begin
      result[i] = sum[i][15:0];
    end
  end
end

always @* begin
  if (in_valid) begin
    yr_next = result[2];
    yi_next = result[3];
    zr_next = result[4];
    zi_next = result[5];
  end else begin
    yr_next = yr;
    yi_next = yi;
    zr_next = zr;
    zi_next = zi;
  end
end

always @(posedge clk) begin
  if (!srst_n) begin
    yr <= 16'sd0;
    yi <= 16'sd0;
    zr <= 16'sd0;
    zi <= 16'sd0;
  end else begin
    yr <= yr_next;
    yi <= yi_next;
    zr <= zr_next;
    zi <= zi_next;
  end
end

endmodule
