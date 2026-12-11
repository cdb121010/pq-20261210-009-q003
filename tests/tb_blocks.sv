
`timescale 1ns/1ps
// tb_blocks: per-block background reference policy for the line reader.
//
// Covers the task contract:
//  1. Same page judges ordinary (fixed threshold) and trusted highlight blocks
//     separately; a faint character crossing the preset block boundary is
//     delivered as ONE cross-block segment with the full coordinate range.
//  2. An untrusted coarse-gray-texture block keeps the fixed conservative
//     policy: its gray dots produce no segments.
//  3. The trusted marker may arrive a few cycles after the block's opening
//     pixels; the row is reclassified through a bounded one-line pass.
//  4. Status exposes the auditable trusted mask/range/column count and the
//     quality byte carries the trusted-coverage flag.
//  5. A legacy fixed-threshold page with no markers emits the original records.
//  6. With stream reception stopped, candidates stay stable and the exact
//     record set is delivered once after drain (no overwrite / no duplicates).
module tb_blocks;
    reg clk=0;
    always #5 clk=~clk;
    reg rst=1;

    reg cfg_begin=0, cfg_valid=0, cfg_commit=0, cfg_discard=0;
    reg [4:0] cfg_col=0;
    reg [7:0] cfg_dark=0,cfg_white=0;
    wire cfg_open,cfg_complete,cfg_error,cfg_committed;
    wire [15:0] generation;

    reg page_request=0,page_abort=0;
    wire page_ready,page_busy,page_rejected;
    reg [15:0] page_tag=0;
    reg [5:0] page_width=0,page_min_ink=1,page_join_gap=0;
    reg [6:0] page_height=0,page_band_gap=0;
    reg [7:0] page_threshold=100;

    reg sample_valid=0;
    wire sample_ready;
    reg [7:0] sample_gray=0;
    reg sample_end_line=0,sample_end_page=0;

    reg block_valid=0;
    reg [4:0] block_col=0;
    reg block_trust=0;
    reg [7:0] block_bg=0,block_threshold=0;

    wire stream_valid,stream_first,stream_last;
    reg stream_ready=1;
    wire [31:0] stream_data;
    reg [4:0] status_addr=0;
    wire [31:0] status_data;

    integer packet_total=0;
    integer word=0;
    integer cycle=0;
    integer ready_mode=0;
    integer stalled=0;
    reg previous_stalled=0;
    reg [31:0] previous_data;
    reg previous_first,previous_last;
    reg [31:0] received [0:4095];
    reg [31:0] expected [0:4095];
    integer expected_total=0;
    integer verified=0;
    integer k;
    integer rc_run=0, rc_max=0;
    integer sc2_packets_before=0;
    reg [7:0] gray [0:31];

    reader_scanner dut(.*);

    // Downstream ready pattern: 0 = always ready, 1 = always stopped.
    always @(negedge clk) begin
        if (ready_mode==0)
            stream_ready=1;
        else
            stream_ready=0;
    end

    // Stream monitor: strict first/last markers, stall stability, scoreboard.
    always @(posedge clk) begin
        if (!rst) begin
            cycle=cycle+1;
            if (previous_stalled) begin
                if(!stream_valid || stream_data !== previous_data ||
                   stream_first !== previous_first || stream_last !== previous_last)
                    $fatal(1,"stream changed while output stopped");
            end
            previous_stalled = stream_valid && !stream_ready;
            if (previous_stalled) begin
                stalled=stalled+1;
                previous_data=stream_data;
                previous_first=stream_first;
                previous_last=stream_last;
            end
            if (stream_valid && stream_ready) begin
                if (stream_first !== (word==0) || stream_last !== (word==5))
                    $fatal(1,"wrong first/last at packet %0d word %0d", packet_total,word);
                received[packet_total*6+word]=stream_data;
                if (word==5) begin
                    word=0;
                    packet_total=packet_total+1;
                end else word=word+1;
            end
        end else begin
            previous_stalled=0;
            word=0;
        end
    end

    // Instrument the bounded reclass pass length (must be <= one sample line).
    always @(posedge clk) begin
        if (rst) begin
            rc_run=0; rc_max=0;
        end else if (dut.capture.rc_busy) begin
            rc_run=rc_run+1;
            if (rc_run>rc_max) rc_max=rc_run;
        end else begin
            rc_run=0;
        end
    end

    task tick;
        begin
            @(posedge clk); #1;
        end
    endtask

    task expect_packet(input [31:0] a,b,c,d,e,f);
        begin
            expected[expected_total*6]=a;
            expected[expected_total*6+1]=b;
            expected[expected_total*6+2]=c;
            expected[expected_total*6+3]=d;
            expected[expected_total*6+4]=e;
            expected[expected_total*6+5]=f;
            expected_total=expected_total+1;
        end
    endtask

    task expect_seg(input [15:0] id,gen,input [7:0] l,r,y,c);
        begin
            expect_packet(32'h01000000,{gen,id},{l,r,y,c},0,0,0);
        end
    endtask

    task expect_line(input [15:0] id,gen,input [7:0] y,ink,segments,
                     input [15:0] lo,hi);
        begin
            expect_packet(32'h02000000,{gen,id},{y,ink,segments,8'h0},{lo,hi},0,0);
        end
    endtask

    task expect_band(input [15:0] id,gen,input [7:0] l,r,a,b,
                     input [15:0] ink,segments,input [31:0] lines);
        begin
            expect_packet(32'h03000000,{gen,id},{l,r,a,b},{ink,segments},lines,0);
        end
    endtask

    task expect_page(input [15:0] id,gen,input [7:0] flags,l,r,
                     input [15:0] pixels,ink,lo,hi,
                     input [7:0] rows,occupied,first,last,
                     input [15:0] segments,bands);
        begin
            expect_packet({8'h04,flags,l,r},{gen,id},{pixels,ink},{lo,hi},
                          {rows,occupied,first,last},{segments,bands});
        end
    endtask

    task wait_records;
        integer timeout;
        begin
            timeout=0;
            while((packet_total<expected_total || page_busy) && timeout<20000) begin
                tick();
                timeout=timeout+1;
            end
            if(timeout==20000)
                $fatal(1,"timeout waiting records got %0d expected %0d busy=%b",
                        packet_total,expected_total,page_busy);
            repeat(10) tick();
            if(packet_total!==expected_total)
                $fatal(1,"extra/missing records %0d vs %0d",packet_total,expected_total);
            for(k=verified*6;k<expected_total*6;k=k+1) begin
                if(received[k]!==expected[k])
                    $fatal(1,"packet %0d word %0d got %08h expected %08h",
                            k/6,k%6,received[k],expected[k]);
            end
            verified=expected_total;
        end
    endtask

    task read_status(input [4:0] addr,input [31:0] value);
        begin
            status_addr=addr;
            #1;
            if(status_data!==value)
                $fatal(1,"status %0d got %08h wanted %08h",addr,status_data,value);
        end
    endtask

    task cfg_all(input [7:0] dark,white);
        integer col;
        begin
            @(negedge clk);
            cfg_begin=1;
            tick();
            @(negedge clk); cfg_begin=0;
            if(!cfg_open) $fatal(1,"cfg open failed");
            for(col=0;col<32;col=col+1) begin
                @(negedge clk);
                cfg_valid=1; cfg_col=col[4:0]; cfg_dark=dark; cfg_white=white;
                tick();
                @(negedge clk); cfg_valid=0;
                if(cfg_error) $fatal(1,"cfg entry %0d refused",col);
            end
            @(negedge clk); cfg_commit=1;
            tick();
            if(cfg_committed!==1 || cfg_error) $fatal(1,"cfg commit failed");
            @(negedge clk); cfg_commit=0;
        end
    endtask

    task page(input [15:0] id,input [5:0] w,input [6:0] h,
              input [7:0] threshold,input [5:0] minimum,gap,input [6:0] vertical);
        begin
            @(negedge clk);
            page_tag=id; page_width=w; page_height=h; page_threshold=threshold;
            page_min_ink=minimum; page_join_gap=gap; page_band_gap=vertical;
            page_request=1;
            while(!page_ready) tick();
            tick();
            if(page_rejected) $fatal(1,"page %0h rejected",id);
            @(negedge clk); page_request=0;
            while(!sample_ready) tick();
        end
    endtask

    task pixel(input [7:0] gray,input line_end,page_end);
        integer attempts;
        begin
            @(negedge clk);
            sample_valid=1; sample_gray=gray;
            sample_end_line=line_end; sample_end_page=page_end;
            attempts=0;
            while(!sample_ready && attempts<10000) begin
                @(negedge clk);
                attempts=attempts+1;
            end
            if(attempts>=10000) $fatal(1,"input stalled");
            tick();
            @(negedge clk); sample_valid=0;
        end
    endtask

    // Drive one block background marker, optionally after `delay` negedges so
    // the confirmation arrives after the block's opening pixels.
    task block_mark(input [4:0] col,input trust,
                     input [7:0] bg,input [7:0] thr,input integer delay);
        integer d;
        begin
            for(d=0;d<delay;d=d+1) @(negedge clk);
            @(negedge clk);
            block_valid=1; block_col=col; block_trust=trust;
            block_bg=bg; block_threshold=thr;
            tick();
            @(negedge clk);
            block_valid=0; block_col=0; block_trust=0;
            block_bg=0; block_threshold=0;
        end
    endtask

    task send_row(input integer w,input page_last);
        integer x;
        begin
            for(x=0;x<w;x=x+1)
                pixel(gray[x], x==w-1, page_last && x==w-1);
        end
    endtask

    initial begin
        repeat(3) tick();
        @(negedge clk); rst=0;
        repeat(2) tick();

        cfg_all(8'd20,8'd220);
        read_status(0,32'd1);

        // ===== Scenario 1: mixed blocks, late trusted marker, cross-block word
        ready_mode=0;
        page(16'h0B10,24,2,100,1,0,0);

        gray[0]=8'd210;
        gray[1]=8'd40;  gray[2]=8'd45;
        gray[3]=8'd210; gray[4]=8'd210;
        gray[5]=8'd50;  gray[6]=8'd55;  gray[7]=8'd60;
        gray[8]=8'd190;
        begin : send_first_part
            integer x;
            for(x=0;x<9;x=x+1)
                pixel(gray[x], 1'b0, 1'b0); // row ends at c23, not here
        end

        block_mark(5'd8,1'b1,8'd245,8'd200,3);

        gray[9]=8'd240;
        gray[10]=8'd185; gray[11]=8'd188;
        gray[12]=8'd240; gray[13]=8'd242;
        gray[14]=8'd240; gray[15]=8'd241;
        gray[16]=8'd150; gray[17]=8'd160; gray[18]=8'd155; gray[19]=8'd165;
        gray[20]=8'd205; gray[21]=8'd205; gray[22]=8'd205; gray[23]=8'd205;
        begin : send_rest_row0
            integer x;
            for(x=9;x<24;x=x+1)
                pixel(gray[x], x==23, 1'b0);
        end

        // Texture block marker (untrusted) arrives around its opening pixels.
        block_mark(5'd16,1'b0,8'd205,8'd127,1);

        // Row 1: one ordinary character in the normal block, page ends.
        gray[0]=8'd210; gray[1]=8'd210; gray[2]=8'd210; gray[3]=8'd40;
        for(k=4;k<24;k=k+1) gray[k]=8'd210;
        begin : send_row1
            integer x;
            for(x=0;x<24;x=x+1)
                pixel(gray[x], x==23, x==23);
        end

        expect_seg(16'h0B10,1, 1,2,0,2);
        expect_seg(16'h0B10,1, 5,8,0,4);   // crosses boundary at column 8
        expect_seg(16'h0B10,1, 10,11,0,2);
        expect_line(16'h0B10,1, 0,8,3, 0,0);
        expect_seg(16'h0B10,1, 3,3,1,1);
        expect_line(16'h0B10,1, 1,1,1, 0,0);
        expect_band(16'h0B10,1, 1,11,0,1, 9,4,2);
        expect_page(16'h0B10,1, 8'h10,1,11, 48,9,0,0, 2,2,0,1, 4,1);
        wait_records();

        read_status(18,32'h00000026); // trust_mask=0010, known_mask=0110
        read_status(19,32'h000F0008); // trusted range columns 8..15
        read_status(20,32'd8);        // 8 trusted columns
        read_status(16,32'h00000010); // quality: trust coverage flag only
        read_status(2,32'd1);
        read_status(3,32'd0);
        if(rc_max>24) $fatal(1,"reclass wait %0d exceeds one line (24)",rc_max);
        $display("BLOCK-MIXED packets=%0d rc_max=%0d status-range=8..15",packet_total,rc_max);

        // ===== Scenario 2: output stopped mid-page; candidates must survive
        ready_mode=1;
        repeat(2) @(negedge clk); // let the ready driver park stream_ready low
        begin : sc2_base
            // packet_total already counts scenario 1; snapshot it.
            sc2_packets_before = packet_total;
        end
        page(16'h0B11,16,1,100,1,0,0);
        block_mark(5'd8,1'b1,8'd245,8'd200,0);

        gray[0]=8'd210; gray[1]=8'd40; gray[2]=8'd45; gray[3]=8'd210;
        gray[4]=8'd210; gray[5]=8'd210; gray[6]=8'd210; gray[7]=8'd60;
        gray[8]=8'd190; gray[9]=8'd240;
        for(k=10;k<16;k=k+1) gray[k]=8'd240;
        send_row(16,1);

        expect_seg(16'h0B11,1, 1,2,0,2);
        expect_seg(16'h0B11,1, 7,8,0,2);  // cross-block boundary at 8
        expect_line(16'h0B11,1, 0,4,2, 0,0);
        expect_band(16'h0B11,1, 1,8,0,0, 4,2,1);
        expect_page(16'h0B11,1, 8'h10,1,8, 16,4,0,0, 1,1,0,0, 2,1);

        // Wait until the whole page is queued behind the stopped stream.
        begin : wait_queued
            integer t;
            t=0;
            while(page_busy && t<2000) begin tick(); t=t+1; end
            if(page_busy) $fatal(1,"block page did not release while queued");
        end
        repeat(25) tick();
        if(packet_total!==sc2_packets_before || !stream_valid)
            $fatal(1,"stopped stream must hold the new first packet, total=%0d base=%0d valid=%b",
                    packet_total,sc2_packets_before,stream_valid);
        if(stalled==0) $fatal(1,"backpressure monitor did not observe stalls");

        // Resume reception: every expected record must arrive exactly once.
        ready_mode=0;
        @(negedge clk);
        wait_records();
        read_status(2,32'd2);
        $display("BLOCK-BACKPRESSURE stalled=%0d packets=%0d",stalled,packet_total);

        // ===== Scenario 3: plain fixed-threshold page, no block markers
        // block_map was cleared by the new page-start pulse.
        page(16'h0B12,4,1,100,1,0,0);
        gray[0]=8'd40; gray[1]=8'd210; gray[2]=8'd45; gray[3]=8'd210;
        send_row(4,1);

        expect_seg(16'h0B12,1, 0,0,0,1);
        expect_seg(16'h0B12,1, 2,2,0,1);
        expect_line(16'h0B12,1, 0,2,2, 0,0);
        expect_band(16'h0B12,1, 0,2,0,0, 2,2,1);
        expect_page(16'h0B12,1, 8'h00,0,2, 4,2,0,0, 1,1,0,0, 2,1);
        wait_records();
        read_status(18,32'h00000000);
        read_status(19,32'h00000000);
        read_status(20,32'd0);
        read_status(16,32'h00000000);
        read_status(2,32'd3);
        read_status(3,32'd0);
        if(packet_total!==expected_total)
            $fatal(1,"unexpected packet count at end");
        repeat(10) tick();
        if(packet_total!==expected_total)
            $fatal(1,"old records were re-sent after drain");

        $display("PASS blocks verified=%0d packets=%0d rc_max=%0d stalled=%0d cycles=%0d",
                 verified,packet_total,rc_max,stalled,cycle);
        $finish;
    end

    initial begin
        #20000000;
        $fatal(1,"global timeout");
    end
endmodule
