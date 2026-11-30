module ofdm_receiver #(
    parameter BITS_PER_SYMBOL = 2
)(
    input clk,
    input srst_n,
    input in_valid,
    input in_last,
    input signed [15:0] in_re, in_im,
    output in_ready,
    output reg out_valid,
    output reg signed [15:0] out_re, out_im,
    output reg [BITS_PER_SYMBOL-1:0] out_bits,
    output reg [31:0] out_symbol,
    output reg [5:0] out_carrier,
    output reg stream_done, stream_error,
    output locked,
    output [6:0] cp_start,
    output metric_valid,
    output [8:0] metric_index,
    output [31:0] metric_value
);

localparam WAIT_LOCK = 0, WAIT_BLOCK = 1, LOAD = 2, LAUNCH = 3;
reg signed [15:0] memory_re [0:2047], memory_im [0:2047];
reg [1:0] state, state_next;
reg [31:0] accepted_count, accepted_count_next;
reg [31:0] fft_start, fft_start_next;
reg [31:0] load_symbol, load_symbol_next;
reg [5:0] load_carrier, load_carrier_next;
reg [31:0] emit_symbol, emit_symbol_next;
reg [5:0] emit_carrier, emit_carrier_next;
reg input_ended, input_ended_next;
reg finished, finished_next;
reg busy, busy_next;
reg pending, pending_next;
reg [1023:0] fft_in_re, fft_in_re_next;
reg [1023:0] fft_in_im, fft_in_im_next;
reg [1023:0] result_re, result_re_next;
reg [1023:0] result_im, result_im_next;
reg out_valid_next;
reg signed [15:0] out_re_next;
reg signed [15:0] out_im_next;
reg [BITS_PER_SYMBOL-1:0] out_bits_next;
reg [31:0] out_symbol_next;
reg [5:0] out_carrier_next;
reg stream_done_next;
reg stream_error_next;
reg [31:0] symbol_tag [0:6], symbol_tag_next [0:6];
wire accepted, fft_valid;
wire [1023:0] fft_out_re, fft_out_im;
wire [31:0] read_position, earliest_needed;
wire signed [15:0] selected_re, selected_im;
wire [BITS_PER_SYMBOL-1:0] selected_bits;
integer tag_stage, register_tag, buffer_lane;

sync timing(
  .clk(clk),
  .srst_n(srst_n),
  .in_valid(accepted),
  .in_re(in_re),
  .in_im(in_im),
  .locked(locked),
  .cp_start(cp_start),
  .metric_valid(metric_valid),
  .metric_index(metric_index),
  .metric_value(metric_value)
);

fft_parallel fft_unit(
  .clk(clk),
  .srst_n(srst_n),
  .in_valid(state == LAUNCH),
  .in_re(fft_in_re),
  .in_im(fft_in_im),
  .out_valid(fft_valid),
  .out_re(fft_out_re),
  .out_im(fft_out_im)
);

generate
  if (BITS_PER_SYMBOL == 4) begin : gen_qam16
    qam16_demap demapper(
      .real_part(selected_re),
      .imag_part(selected_im),
      .bits(selected_bits)
    );
  end else begin : gen_qpsk
    qpsk_demap demapper(
      .real_part(selected_re),
      .imag_part(selected_im),
      .bits(selected_bits)
    );
  end
endgenerate

// Backpressure before a write could overwrite an unread sample.
// The source must hold in_valid, data and in_last until in_ready is high.
assign in_ready = srst_n && !input_ended &&
    (accepted_count < earliest_needed || accepted_count - earliest_needed < 32'd2048);
assign accepted = in_valid && in_ready;
assign read_position = fft_start + {26'd0, load_carrier};
assign earliest_needed = state == WAIT_LOCK ? 32'd0 : read_position;
assign selected_re = result_re[emit_carrier*16 +: 16];
assign selected_im = result_im[emit_carrier*16 +: 16];


always @* begin
  case (state)
    WAIT_LOCK: begin
      if (locked) begin
        state_next = WAIT_BLOCK;
      end else begin
        state_next = state;
      end
    end
    WAIT_BLOCK: begin
      if (!finished && accepted_count >= fft_start + 32'd64) begin
        state_next = LOAD;
      end else begin
        state_next = state;
      end
    end
    LOAD: begin
      if (load_carrier == 6'd63) begin
        state_next = LAUNCH;
      end else begin
        state_next = state;
      end
    end
    LAUNCH: begin
      state_next = WAIT_BLOCK;
    end
    default: begin
      state_next = WAIT_LOCK;
    end
  endcase
end

always @* begin
  if (accepted) begin
    accepted_count_next = accepted_count + 32'd1;
  end else begin
    accepted_count_next = accepted_count;
  end
end

always @* begin
  case (state)
    WAIT_LOCK: begin
      if (locked) begin
        fft_start_next = {25'd0, cp_start} + 32'd16;
      end else begin
        fft_start_next = fft_start;
      end
    end
    WAIT_BLOCK: begin
      fft_start_next = fft_start;
    end
    LOAD: begin
      fft_start_next = fft_start;
    end
    LAUNCH: begin
      fft_start_next = fft_start + 32'd80;
    end
    default: begin
      fft_start_next = fft_start;
    end
  endcase
end

always @* begin
  case (state)
    WAIT_LOCK: begin
      load_symbol_next = load_symbol;
    end
    WAIT_BLOCK: begin
      load_symbol_next = load_symbol;
    end
    LOAD: begin
      load_symbol_next = load_symbol;
    end
    LAUNCH: begin
      load_symbol_next = load_symbol + 32'd1;
    end
    default: begin
      load_symbol_next = load_symbol;
    end
  endcase
end

always @* begin
  case (state)
    WAIT_LOCK: begin
      load_carrier_next = load_carrier;
    end
    WAIT_BLOCK: begin
      if (!finished && accepted_count >= fft_start + 32'd64) begin
        load_carrier_next = 0;
      end else begin
        load_carrier_next = load_carrier;
      end
    end
    LOAD: begin
      if (load_carrier == 6'd63) begin
        load_carrier_next = load_carrier;
      end else begin
        load_carrier_next = load_carrier + 6'd1;
      end
    end
    LAUNCH: begin
      load_carrier_next = 0;
    end
    default: begin
      load_carrier_next = load_carrier;
    end
  endcase
end

always @* begin
  if (fft_valid) begin
    emit_symbol_next = symbol_tag[6];
  end else begin
    emit_symbol_next = emit_symbol;
  end
end

always @* begin
  if (fft_valid) begin
    emit_carrier_next = 0;
  end else begin
    if (busy) begin
      if (emit_carrier == 6'd63) begin
        emit_carrier_next = 0;
      end else begin
        emit_carrier_next = emit_carrier + 6'd1;
      end
    end else begin
      emit_carrier_next = emit_carrier;
    end
  end
end

always @* begin
  if (accepted) begin
    if (in_last) begin
      input_ended_next = 1'b1;
    end else begin
      input_ended_next = input_ended;
    end
  end else begin
    input_ended_next = input_ended;
  end
end

always @* begin
  case (state)
    WAIT_LOCK: begin
      if (locked) begin
        finished_next = finished;
      end else begin
        if (input_ended && accepted_count < 32'd1519 && !finished) begin
          finished_next = 1'b1;
        end else begin
          finished_next = finished;
        end
      end
    end
    WAIT_BLOCK: begin
      if (!finished && accepted_count >= fft_start + 32'd64) begin
        finished_next = finished;
      end else begin
        if (input_ended && !pending && !busy && !finished) begin
          finished_next = 1'b1;
        end else begin
          finished_next = finished;
        end
      end
    end
    LOAD: begin
      finished_next = finished;
    end
    LAUNCH: begin
      finished_next = finished;
    end
    default: begin
      finished_next = finished;
    end
  endcase
end

always @* begin
  if (fft_valid) begin
    busy_next = 1'b1;
  end else begin
    if (busy) begin
      if (emit_carrier == 6'd63) begin
        busy_next = 1'b0;
      end else begin
        busy_next = busy;
      end
    end else begin
      busy_next = busy;
    end
  end
end

always @* begin
  if (fft_valid) begin
    pending_next = 1'b0;
  end else begin
    case (state)
      WAIT_LOCK: begin
        pending_next = pending;
      end
      WAIT_BLOCK: begin
        pending_next = pending;
      end
      LOAD: begin
        pending_next = pending;
      end
      LAUNCH: begin
        pending_next = 1'b1;
      end
      default: begin
        pending_next = pending;
      end
    endcase
  end
end

always @* begin
  if (fft_valid) begin
    result_re_next = fft_out_re;
  end else begin
    result_re_next = result_re;
  end
end

always @* begin
  if (fft_valid) begin
    result_im_next = fft_out_im;
  end else begin
    result_im_next = result_im;
  end
end

always @* begin
  if (busy) begin
    out_valid_next = 1'b1;
  end else begin
    out_valid_next = 1'b0;
  end
end

always @* begin
  if (busy) begin
    out_re_next = selected_re;
  end else begin
    out_re_next = out_re;
  end
end

always @* begin
  if (busy) begin
    out_im_next = selected_im;
  end else begin
    out_im_next = out_im;
  end
end

always @* begin
  if (busy) begin
    out_bits_next = selected_bits;
  end else begin
    out_bits_next = out_bits;
  end
end

always @* begin
  if (busy) begin
    out_symbol_next = emit_symbol;
  end else begin
    out_symbol_next = out_symbol;
  end
end

always @* begin
  if (busy) begin
    out_carrier_next = emit_carrier;
  end else begin
    out_carrier_next = out_carrier;
  end
end

always @* begin
  case (state)
    WAIT_LOCK: begin
      if (locked) begin
        stream_done_next = 1'b0;
      end else begin
        if (input_ended && accepted_count < 32'd1519 && !finished) begin
          stream_done_next = 1'b1;
        end else begin
          stream_done_next = 1'b0;
        end
      end
    end
    WAIT_BLOCK: begin
      if (!finished && accepted_count >= fft_start + 32'd64) begin
        stream_done_next = 1'b0;
      end else begin
        if (input_ended && !pending && !busy && !finished) begin
          stream_done_next = 1'b1;
        end else begin
          stream_done_next = 1'b0;
        end
      end
    end
    LOAD: begin
      stream_done_next = 1'b0;
    end
    LAUNCH: begin
      stream_done_next = 1'b0;
    end
    default: begin
      stream_done_next = 1'b0;
    end
  endcase
end

always @* begin
  if (fft_valid) begin
    if (busy && emit_carrier != 6'd63) begin
      stream_error_next = 1'b1;
    end else begin
      case (state)
        WAIT_LOCK: begin
          if (locked) begin
            if (accepted) begin
              if (accepted_count == 32'hffffffff) begin
                stream_error_next = 1'b1;
              end else begin
                if (accepted_count >= earliest_needed && accepted_count - earliest_needed >= 32'd2048) begin
                  stream_error_next = 1'b1;
                end else begin
                  stream_error_next = stream_error;
                end
              end
            end else begin
              stream_error_next = stream_error;
            end
          end else begin
            if (input_ended && accepted_count < 32'd1519 && !finished) begin
              stream_error_next = 1'b1;
            end else begin
              if (accepted) begin
                if (accepted_count == 32'hffffffff) begin
                  stream_error_next = 1'b1;
                end else begin
                  if (accepted_count >= earliest_needed && accepted_count - earliest_needed >= 32'd2048) begin
                    stream_error_next = 1'b1;
                  end else begin
                    stream_error_next = stream_error;
                  end
                end
              end else begin
                stream_error_next = stream_error;
              end
            end
          end
        end
        WAIT_BLOCK: begin
          if (accepted) begin
            if (accepted_count == 32'hffffffff) begin
              stream_error_next = 1'b1;
            end else begin
              if (accepted_count >= earliest_needed && accepted_count - earliest_needed >= 32'd2048) begin
                stream_error_next = 1'b1;
              end else begin
                stream_error_next = stream_error;
              end
            end
          end else begin
            stream_error_next = stream_error;
          end
        end
        LOAD: begin
          if (accepted) begin
            if (accepted_count == 32'hffffffff) begin
              stream_error_next = 1'b1;
            end else begin
              if (accepted_count >= earliest_needed && accepted_count - earliest_needed >= 32'd2048) begin
                stream_error_next = 1'b1;
              end else begin
                stream_error_next = stream_error;
              end
            end
          end else begin
            stream_error_next = stream_error;
          end
        end
        LAUNCH: begin
          if (accepted) begin
            if (accepted_count == 32'hffffffff) begin
              stream_error_next = 1'b1;
            end else begin
              if (accepted_count >= earliest_needed && accepted_count - earliest_needed >= 32'd2048) begin
                stream_error_next = 1'b1;
              end else begin
                stream_error_next = stream_error;
              end
            end
          end else begin
            stream_error_next = stream_error;
          end
        end
        default: begin
          if (accepted) begin
            if (accepted_count == 32'hffffffff) begin
              stream_error_next = 1'b1;
            end else begin
              if (accepted_count >= earliest_needed && accepted_count - earliest_needed >= 32'd2048) begin
                stream_error_next = 1'b1;
              end else begin
                stream_error_next = stream_error;
              end
            end
          end else begin
            stream_error_next = stream_error;
          end
        end
      endcase
    end
  end else begin
    case (state)
      WAIT_LOCK: begin
        if (locked) begin
          if (accepted) begin
            if (accepted_count == 32'hffffffff) begin
              stream_error_next = 1'b1;
            end else begin
              if (accepted_count >= earliest_needed && accepted_count - earliest_needed >= 32'd2048) begin
                stream_error_next = 1'b1;
              end else begin
                stream_error_next = stream_error;
              end
            end
          end else begin
            stream_error_next = stream_error;
          end
        end else begin
          if (input_ended && accepted_count < 32'd1519 && !finished) begin
            stream_error_next = 1'b1;
          end else begin
            if (accepted) begin
              if (accepted_count == 32'hffffffff) begin
                stream_error_next = 1'b1;
              end else begin
                if (accepted_count >= earliest_needed && accepted_count - earliest_needed >= 32'd2048) begin
                  stream_error_next = 1'b1;
                end else begin
                  stream_error_next = stream_error;
                end
              end
            end else begin
              stream_error_next = stream_error;
            end
          end
        end
      end
      WAIT_BLOCK: begin
        if (accepted) begin
          if (accepted_count == 32'hffffffff) begin
            stream_error_next = 1'b1;
          end else begin
            if (accepted_count >= earliest_needed && accepted_count - earliest_needed >= 32'd2048) begin
              stream_error_next = 1'b1;
            end else begin
              stream_error_next = stream_error;
            end
          end
        end else begin
          stream_error_next = stream_error;
        end
      end
      LOAD: begin
        if (accepted) begin
          if (accepted_count == 32'hffffffff) begin
            stream_error_next = 1'b1;
          end else begin
            if (accepted_count >= earliest_needed && accepted_count - earliest_needed >= 32'd2048) begin
              stream_error_next = 1'b1;
            end else begin
              stream_error_next = stream_error;
            end
          end
        end else begin
          stream_error_next = stream_error;
        end
      end
      LAUNCH: begin
        if (accepted) begin
          if (accepted_count == 32'hffffffff) begin
            stream_error_next = 1'b1;
          end else begin
            if (accepted_count >= earliest_needed && accepted_count - earliest_needed >= 32'd2048) begin
              stream_error_next = 1'b1;
            end else begin
              stream_error_next = stream_error;
            end
          end
        end else begin
          stream_error_next = stream_error;
        end
      end
      default: begin
        if (accepted) begin
          if (accepted_count == 32'hffffffff) begin
            stream_error_next = 1'b1;
          end else begin
            if (accepted_count >= earliest_needed && accepted_count - earliest_needed >= 32'd2048) begin
              stream_error_next = 1'b1;
            end else begin
              stream_error_next = stream_error;
            end
          end
        end else begin
          stream_error_next = stream_error;
        end
      end
    endcase
  end
end

always @* begin
  symbol_tag_next[0] = load_symbol;
  for (tag_stage = 1; tag_stage <= 6; tag_stage = tag_stage + 1) begin
    symbol_tag_next[tag_stage] = symbol_tag[tag_stage - 1];
  end
end

always @* begin
  for (buffer_lane = 0; buffer_lane < 64; buffer_lane = buffer_lane + 1) begin
    if (state == LOAD && load_carrier == buffer_lane) begin
      fft_in_re_next[buffer_lane*16 +: 16] = memory_re[read_position[10:0]];
      fft_in_im_next[buffer_lane*16 +: 16] = memory_im[read_position[10:0]];
    end else begin
      fft_in_re_next[buffer_lane*16 +: 16] = fft_in_re[buffer_lane*16 +: 16];
      fft_in_im_next[buffer_lane*16 +: 16] = fft_in_im[buffer_lane*16 +: 16];
    end
  end
end

always @(posedge clk) begin
  if (!srst_n) begin
    state <= WAIT_LOCK;
    accepted_count <= 0;
    fft_start <= 0;
    load_symbol <= 0;
    load_carrier <= 0;
    emit_symbol <= 0;
    emit_carrier <= 0;
    input_ended <= 0;
    finished <= 0;
    busy <= 0;
    pending <= 0;
    fft_in_re <= 0;
    fft_in_im <= 0;
    result_re <= 0;
    result_im <= 0;
    out_valid <= 0;
    out_re <= 0;
    out_im <= 0;
    out_bits <= 0;
    out_symbol <= 0;
    out_carrier <= 0;
    stream_done <= 0;
    stream_error <= 0;
  end else begin
    state <= state_next;
    accepted_count <= accepted_count_next;
    fft_start <= fft_start_next;
    load_symbol <= load_symbol_next;
    load_carrier <= load_carrier_next;
    emit_symbol <= emit_symbol_next;
    emit_carrier <= emit_carrier_next;
    input_ended <= input_ended_next;
    finished <= finished_next;
    busy <= busy_next;
    pending <= pending_next;
    fft_in_re <= fft_in_re_next;
    fft_in_im <= fft_in_im_next;
    result_re <= result_re_next;
    result_im <= result_im_next;
    out_valid <= out_valid_next;
    out_re <= out_re_next;
    out_im <= out_im_next;
    out_bits <= out_bits_next;
    out_symbol <= out_symbol_next;
    out_carrier <= out_carrier_next;
    stream_done <= stream_done_next;
    stream_error <= stream_error_next;
  end
  for (register_tag = 0; register_tag <= 6; register_tag = register_tag + 1) begin
    symbol_tag[register_tag] <= symbol_tag_next[register_tag];
  end
end

// One write port and one asynchronous FFT read port. Lower 11 address
// bits wrap the ring; absolute counters disambiguate unread data.
always @(posedge clk) begin
  if (accepted) begin
    memory_re[accepted_count[10:0]] <= in_re;
    memory_im[accepted_count[10:0]] <= in_im;
  end
end
endmodule