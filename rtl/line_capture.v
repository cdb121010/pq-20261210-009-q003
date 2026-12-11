
module line_capture #(
    parameter COLS=32,
    parameter XW=5,
    parameter YW=6
)(
    input wire clk,
    input wire rst,
    input wire start,
    input wire cancel,
    input wire [XW:0] width,
    input wire [YW:0] height,
    input wire [7:0] threshold,
    input wire pixel_valid,
    output wire pixel_ready,
    input wire [7:0] pixel,
    input wire pixel_line_end,
    input wire pixel_page_end,
    output wire [XW-1:0] cal_col,
    input wire [7:0] cal_dark,
    input wire [7:0] cal_white,
    // Per-column effective background policy supplied by block_map. For a
    // column outside a trusted block these are exactly the fixed page
    // threshold and the calibrated white, so legacy pages are unchanged.
    input wire [7:0] block_white,
    input wire [7:0] block_threshold,
    output reg row_valid,
    input wire row_ready,
    output reg [COLS-1:0] row_bits,
    output reg [YW-1:0] row_number,
    output reg [XW:0] row_low_clip,
    output reg [XW:0] row_high_clip,
    output reg row_last,
    output reg error_valid,
    output reg [3:0] error_code,
    output reg [XW-1:0] error_col,
    output reg [YW-1:0] error_row,
    output reg active,
    output reg exhausted
);
    reg [XW-1:0] x;
    reg [YW-1:0] y;
    // Raw grayscale samples of the row being collected. Classification is run
    // once over the complete row after the last sample so that a block
    // background confirmation arriving a few cycles after the block's opening
    // pixels still applies to every column of the row.
    reg [7:0] raw_mem [0:COLS-1];
    reg [XW:0] active_width;
    reg [YW:0] active_height;
    reg [7:0] active_threshold;
    reg rc_busy;
    reg [XW-1:0] rc;
    reg [XW:0] rc_low;
    reg [XW:0] rc_high;
    reg rc_last;
    wire expected_line_end = {1'b0,x} + 1'b1 == active_width;
    wire expected_page_end = expected_line_end && {1'b0,y} + 1'b1 == active_height;
    wire ink;
    wire clipped_low;
    wire clipped_high;
    wire [7:0] relative;

    // During the reclass pass the calibration read address walks the columns
    // again; otherwise it tracks the incoming sample column.
    assign cal_col = rc_busy ? rc : x;
    wire [7:0] cls_raw = rc_busy ? raw_mem[rc] : pixel;

    classifier normalize(
        .raw(cls_raw), .dark(cal_dark), .white(block_white),
        .threshold(block_threshold), .ink(ink),
        .clipped_low(clipped_low), .clipped_high(clipped_high),
        .relative(relative)
    );

    // The only added wait relative to a direct streaming classify is the
    // serial reclass pass of at most `width` cycles, i.e. one complete
    // grayscale sampling line. While it runs the input is not consumed.
    assign pixel_ready = active && !row_valid && !rc_busy && !cancel;

    always @(posedge clk) begin
        if (rst) begin
            active <= 0;
            exhausted <= 0;
            x <= 0;
            y <= 0;
            active_width <= 0;
            active_height <= 0;
            active_threshold <= 0;
            row_valid <= 0;
            row_bits <= 0;
            row_number <= 0;
            row_low_clip <= 0;
            row_high_clip <= 0;
            row_last <= 0;
            error_valid <= 0;
            error_code <= 0;
            error_col <= 0;
            error_row <= 0;
            rc_busy <= 0;
            rc <= 0;
            rc_low <= 0;
            rc_high <= 0;
            rc_last <= 0;
        end else begin
            error_valid <= 0;
            exhausted <= 0;
            if (row_valid && row_ready)
                row_valid <= 0;
            if (cancel) begin
                active <= 0;
                row_valid <= 0;
                x <= 0;
                row_low_clip <= 0;
                row_high_clip <= 0;
                rc_busy <= 0;
                rc <= 0;
                rc_low <= 0;
                rc_high <= 0;
                rc_last <= 0;
            end else if (start) begin
                x <= 0;
                y <= 0;
                active_width <= width;
                active_height <= height;
                active_threshold <= threshold;
                active <= 1;
                row_valid <= 0;
                rc_busy <= 0;
                rc <= 0;
                rc_low <= 0;
                rc_high <= 0;
                rc_last <= 0;
            end else if (rc_busy) begin
                // Latch this column's classification (the classifier is
                // combinational and settled from the current rc address).
                row_bits[rc] <= ink;
                rc_low <= rc_low + {1'b0, clipped_low};
                rc_high <= rc_high + {1'b0, clipped_high};
                if (rc == active_width[XW-1:0] - 1'b1) begin
                    rc_busy <= 0;
                    row_valid <= 1;
                    row_number <= y;
                    row_low_clip <= rc_low + {1'b0, clipped_low};
                    row_high_clip <= rc_high + {1'b0, clipped_high};
                    row_last <= rc_last;
                    x <= 0;
                    if (rc_last) begin
                        active <= 0;
                        exhausted <= 1;
                    end else begin
                        y <= y + 1'b1;
                    end
                end else begin
                    rc <= rc + 1'b1;
                end
            end else if (pixel_valid && pixel_ready) begin
                if (pixel_line_end != expected_line_end || pixel_page_end != expected_page_end) begin
                    active <= 0;
                    error_valid <= 1;
                    error_col <= x;
                    error_row <= y;
                    error_code <= pixel_line_end != expected_line_end ? 4'd1 : 4'd2;
                end else begin
                    raw_mem[x] <= pixel;
                    if (expected_line_end) begin
                        // Whole row buffered; reclassify with the final block
                        // policy before presenting the completed row.
                        rc_busy <= 1'b1;
                        rc <= 0;
                        rc_low <= 0;
                        rc_high <= 0;
                        rc_last <= expected_page_end;
                    end else begin
                        x <= x + 1'b1;
                    end
                end
            end
        end
    end
endmodule
