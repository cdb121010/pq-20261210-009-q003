
// block_map: preset small-block background-reference policy.
//
// The 32-column scan line is divided into NB fixed small blocks of BW=8
// columns (block b covers columns [8b, 8b+7], clipped to the page width).
// The bench fixture marks, at each preset block boundary, whether the block's
// background reference is reviewable/trustworthy. A descriptor carries the
// boundary column (its grid slot is col >> 3), a trust flag, the block
// background gray reference (the bright end of the local interval) and an
// optional block ink threshold (0 means "keep the page fixed threshold").
//
// Only a TRUSTED descriptor may replace the calibrated white / page threshold
// inside that block and thereby enlarge the admitted ink region. A block whose
// reference is unknown or untrusted keeps the original fixed classification,
// so coarse gray texture dots can never be promoted to text through an
// unverified background. The reported masks and column range let the host
// audit exactly which part of the page used the expanded policy.
module block_map #(
    parameter XW = 5,
    parameter NB = 4,
    parameter BW = 8
)(
    input  wire clk,
    input  wire rst,
    input  wire clear,             // pulsed with the page-start pulse
    input  wire        desc_valid,
    output wire        desc_ready,
    input  wire [XW-1:0] desc_col, // preset block start/boundary column
    input  wire        desc_trust, // background reference trustworthy
    input  wire [7:0]  desc_bg,    // block background gray reference
    input  wire [7:0]  desc_thr,  // block threshold override; 0 = page threshold
    input  wire [XW-1:0] col,      // column whose policy is requested
    input  wire [XW:0]   width,    // active page width (1..32)
    input  wire [7:0]    page_threshold,
    input  wire [7:0]    cal_white, // calibrated white for `col`
    output wire [7:0]    eff_white,
    output wire [7:0]    eff_threshold,
    output wire          col_trusted,
    output wire [NB-1:0] trust_mask,
    output wire [NB-1:0] known_mask,
    output wire [XW-1:0] trust_left,
    output wire [XW-1:0] trust_right,
    output wire [XW:0]   trust_columns
);
    reg [NB-1:0] valid;
    reg [NB-1:0] trust;
    reg [7:0] block_bg [0:NB-1];
    reg [7:0] block_thr [0:NB-1];

    // The descriptor channel is an always-ready strobe/handshake: the bench
    // may present a marker a few cycles after the block's opening pixels.
    assign desc_ready = 1'b1;

    wire [1:0] desc_slot = desc_col[XW-1:3]; // boundary grid slot 0..3
    integer wi;
    always @(posedge clk) begin
        if (rst || clear) begin
            valid <= {NB{1'b0}};
            trust <= {NB{1'b0}};
            for (wi = 0; wi < NB; wi = wi + 1) begin
                block_bg[wi]  <= 8'd0;
                block_thr[wi] <= 8'd0;
            end
        end else if (desc_valid && desc_slot < NB) begin
            // Re-marking a block updates its entry (last valid write wins,
            // like repeated calibration columns).
            valid[desc_slot] <= 1'b1;
            trust[desc_slot] <= desc_trust;
            block_bg[desc_slot]  <= desc_bg;
            block_thr[desc_slot] <= desc_thr;
        end
    end

    // ---- live policy for one column (used by the row reclass pass) ----
    wire [1:0] pol_slot = col[XW-1:3];
    assign col_trusted = col < width && valid[pol_slot] && trust[pol_slot];
    assign eff_white = col_trusted ? block_bg[pol_slot] : cal_white;
    assign eff_threshold =
        (col_trusted && block_thr[pol_slot] != 8'd0) ? block_thr[pol_slot]
                                                     : page_threshold;

    assign trust_mask = valid & trust;
    assign known_mask = valid;

    // ---- auditable trusted coverage range, clipped to the page width ----
    // Block b covers columns [8b, min(8b+7, width-1)].
    wire p1 = width > 6'd8;
    wire p2 = width > 6'd16;
    wire p3 = width > 6'd24;
    wire [4:0] end0 = (width >= 6'd8)  ? 5'd7  : (width[4:0] - 5'd1);
    wire [4:0] end1 = (width >= 6'd16) ? 5'd15 : (width[4:0] - 5'd1);
    wire [4:0] end2 = (width >= 6'd24) ? 5'd23 : (width[4:0] - 5'd1);
    wire [4:0] end3 = (width >= 6'd32) ? 5'd31 : (width[4:0] - 5'd1);
    wire [5:0] len0 = (width >= 6'd8)  ? 6'd8 : width;
    wire [5:0] len1 = (width >= 6'd16) ? 6'd8 : (width - 6'd8);
    wire [5:0] len2 = (width >= 6'd24) ? 6'd8 : (width - 6'd16);
    wire [5:0] len3 = (width >= 6'd32) ? 6'd8 : (width - 6'd24);

    assign trust_left = trust_mask[0] ? 5'd0 :
                        (trust_mask[1] && p1) ? 5'd8 :
                        (trust_mask[2] && p2) ? 5'd16 :
                        (trust_mask[3] && p3) ? 5'd24 : 5'd0;
    assign trust_right = (trust_mask[3] && p3) ? end3 :
                         (trust_mask[2] && p2) ? end2 :
                         (trust_mask[1] && p1) ? end1 :
                         trust_mask[0] ? end0 : 5'd0;
    assign trust_columns = (trust_mask[0] ? len0 : 6'd0) +
                           ((trust_mask[1] && p1) ? len1 : 6'd0) +
                           ((trust_mask[2] && p2) ? len2 : 6'd0) +
                           ((trust_mask[3] && p3) ? len3 : 6'd0);
endmodule
