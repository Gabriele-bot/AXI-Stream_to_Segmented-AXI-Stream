// SPDX-License-Identifier: CERN-OHL-P-2.0
// Copyright 2026 Gabriele Bortolato
// Source Location: https://github.com/Gabriele-bot/AXI-Stream_to_Segmented-AXI-Stream
// This source describes Open Hardware and is licensed under the CERN-OHL-P v2.
// You may redistribute and modify this documentation and make products using it
// under the terms of the CERN-OHL-P v2 (https://ohwr.org/cern_ohl_p_v2.txt).
// This documentation is distributed WITHOUT ANY EXPRESS OR IMPLIED WARRANTY,
// INCLUDING OF MERCHANTABILITY, SATISFACTORY QUALITY AND FITNESS FOR A PARTICULAR PURPOSE.
// Please see the CERN-OHL-P v2 for applicable conditions.
`resetall
`timescale 1ns / 1ps
`default_nettype none

/*
 Round trip testbench:

   Xilinx segmented --> seg_axis_xlx_2_alt --> Altera segmented --> seg_axis_alt_2_xlx --> Xilinx segmented

 Random packets are packed back to back (next sop in the segment right after the previous eop) in Xilinx
 style beats, with random idle segments between some packets and random valid gaps. While valid is low
 the source drives random garbage. On the Altera side, error / fcs_error / eop_empty carry random garbage
 on the segments that are not the EOP one (they are only valid on EOP segments).
 The error is encoded randomly as a 2 bit error code or as fcs_error.

 The Altera side has a ready latency (READY_LATENCY): the MAC ready is random, the source only gets a beat
 accepted when ready is high and the beat shows up READY_LATENCY cycles later. Every accepted beat is queued
 and compared, in order, with the beat that comes out of the Altera -> Xilinx converter: valid, ena, sop, eop on
 every segment, data on the enabled ones, mty and err on the eop ones. No output beat is allowed without
 an accepted source beat, and none may be lost.

 Generics: NSEG, SEGB, NP (number of packets), READY_LATENCY,
           WARMUP: 1 sends one valid idle beat after reset, as seg_axis_alt_2_xlx has no reset on its state
                   (0 starts directly with the packets)
 */
module tb_seg_axis_roundtrip #(
    parameter NSEG   = 8,
    parameter SEGB   = 8,
    parameter NP     = 300,
    parameter WARMUP = 1,
    parameter READY_LATENCY = 4
);

    localparam int MTYW  = $clog2(SEGB);
    localparam int SEGW  = SEGB*8;
    localparam int DW    = NSEG*SEGW;
    localparam int MAXSZ = 400;

    logic clk = 0, rst = 1;
    always #1.25 clk = ~clk;

    // source (Xilinx style)
    logic [DW-1:0]        s_tdata = '0;
    logic                 s_tvalid = 0;
    wire                  s_tready;
    logic [NSEG-1:0]      s_ena = '0, s_sop = '0, s_eop = '0, s_err = '0;
    logic [NSEG*MTYW-1:0] s_mty = '0;

    // Altera side
    wire  [DW-1:0]        a_tdata;
    wire                  a_tvalid;
    logic                 a_ready = 0;   // MAC ready
    wire  [NSEG-1:0]      a_inframe, a_error1, a_skip_crc;
    wire  [NSEG*MTYW-1:0] a_eop_empty;

    // Altera side with the garbage / encoding applied
    logic [2*NSEG-1:0]    a_error2;
    logic [NSEG-1:0]      a_fcs_error;
    logic [NSEG*MTYW-1:0] a_eop_empty_g;

    // result (Xilinx style)
    wire  [DW-1:0]        r_tdata;
    wire                  r_tvalid;
    wire  [NSEG-1:0]      r_ena, r_sop, r_eop, r_err;
    wire  [NSEG*MTYW-1:0] r_mty;

    seg_axis_xlx_2_alt #(.NSEG(NSEG), .SEGB(SEGB), .READY_LATENCY(READY_LATENCY)) tx_dut (
        .clk(clk), .rst(rst),
        .s_axis_seg_tdata(s_tdata), .s_axis_seg_tvalid(s_tvalid), .s_axis_seg_tready(s_tready),
        .s_axis_seg_tuser_ena(s_ena), .s_axis_seg_tuser_sop(s_sop), .s_axis_seg_tuser_eop(s_eop),
        .s_axis_seg_tuser_err(s_err), .s_axis_seg_tuser_mty(s_mty),
        .m_axis_seg_tdata(a_tdata), .m_axis_seg_tvalid(a_tvalid), .m_axis_seg_tready(a_ready),
        .m_axis_seg_tuser_inframe(a_inframe), .m_axis_seg_tuser_eop_empty(a_eop_empty),
        .m_axis_seg_tuser_error(a_error1), .m_axis_seg_tuser_skip_crc(a_skip_crc)
    );

    seg_axis_alt_2_xlx #(.NSEG(NSEG), .SEGB(SEGB)) rx_dut (
        .clk(clk), .rst(rst),
        .s_axis_seg_tdata(a_tdata), .s_axis_seg_tvalid(a_tvalid),
        .s_axis_seg_tuser_inframe(a_inframe), .s_axis_seg_tuser_eop_empty(a_eop_empty_g),
        .s_axis_seg_tuser_error(a_error2), .s_axis_seg_tuser_fcs_error(a_fcs_error),
        .m_axis_seg_tdata(r_tdata), .m_axis_seg_tvalid(r_tvalid),
        .m_axis_seg_tuser_ena(r_ena), .m_axis_seg_tuser_sop(r_sop), .m_axis_seg_tuser_eop(r_eop),
        .m_axis_seg_tuser_err(r_err), .m_axis_seg_tuser_mty(r_mty)
    );

    // ---------------------------------------------------------------------------
    // Altera side encoding of error and garbage on the segments that are not EOP
    // ---------------------------------------------------------------------------
    logic [NSEG-1:0]      g_use_fcs;
    logic [2*NSEG-1:0]    g_code;      // random non zero error code
    logic [2*NSEG-1:0]    g_err_junk;
    logic [NSEG-1:0]      g_fcs_junk;
    logic [NSEG*MTYW-1:0] g_empty_junk;

    always @(posedge clk) begin
        for (int i = 0; i < NSEG; i++) begin
            g_use_fcs[i]         <= $urandom_range(0, 1);
            g_code[2*i +: 2]     <= $urandom_range(1, 3);
            g_err_junk[2*i +: 2] <= $urandom_range(0, 3);
            g_fcs_junk[i]        <= $urandom_range(0, 1);
            for (int b = 0; b < MTYW; b++) g_empty_junk[i*MTYW + b] <= $urandom_range(0, 1);
        end
    end

    // Source eop delayed like the Altera stream (READY_LATENCY cycles), it tells which Altera segment is
    // the EOP one, so error / eop_empty are valid on it only
    logic [READY_LATENCY*NSEG-1:0] eop_sh = '0;
    wire  [NSEG-1:0]               a_eop = eop_sh[(READY_LATENCY-1)*NSEG +: NSEG];
    always @(posedge clk) eop_sh <= {eop_sh, s_eop & s_ena};

    always @* begin
        for (int i = 0; i < NSEG; i++) begin
            if (a_eop[i]) begin
                a_error2[2*i +: 2]               = (a_error1[i] && !g_use_fcs[i]) ? g_code[2*i +: 2] : 2'b00;
                a_fcs_error[i]                   = (a_error1[i] &&  g_use_fcs[i]);
                a_eop_empty_g[i*MTYW +: MTYW]    = a_eop_empty[i*MTYW +: MTYW];
            end else begin
                a_error2[2*i +: 2]               = g_err_junk[2*i +: 2];
                a_fcs_error[i]                   = g_fcs_junk[i];
                a_eop_empty_g[i*MTYW +: MTYW]    = g_empty_junk[i*MTYW +: MTYW];
            end
        end
    end

    // MAC ready: mostly high, random single low cycles and some long low periods
    int low_cnt = 0;
    always @(posedge clk) begin
        if (low_cnt > 0) begin
            a_ready <= 0;
            low_cnt <= low_cnt - 1;
        end else if ($urandom_range(0, 19) == 0) begin
            a_ready <= 0;
            low_cnt <= $urandom_range(1, 12);
        end else begin
            a_ready <= ($urandom_range(0, 3) != 0);
        end
    end

    // ---------------------------------------------------------------------------
    // Source beats
    // ---------------------------------------------------------------------------
    logic [DW-1:0]        bq_data [$];
    logic [NSEG-1:0]      bq_ena  [$];
    logic [NSEG-1:0]      bq_sop  [$];
    logic [NSEG-1:0]      bq_eop  [$];
    logic [NSEG-1:0]      bq_err  [$];
    logic [NSEG*MTYW-1:0] bq_mty  [$];

    logic [DW-1:0]        c_data;
    logic [NSEG-1:0]      c_ena, c_sop, c_eop, c_err;
    logic [NSEG*MTYW-1:0] c_mty;
    int                   slot;

    task automatic clear_beat();
        c_data = '0; c_ena = '0; c_sop = '0; c_eop = '0; c_err = '0; c_mty = '0; slot = 0;
    endtask

    task automatic flush_beat();
        bq_data.push_back(c_data); bq_ena.push_back(c_ena); bq_sop.push_back(c_sop);
        bq_eop.push_back(c_eop);   bq_err.push_back(c_err); bq_mty.push_back(c_mty);
        clear_beat();
    endtask

    task automatic push_seg(input bit ena, input bit sop, input bit eop, input bit err,
                            input int mty, input logic [SEGW-1:0] d);
        c_data[slot*SEGW +: SEGW] = d;
        c_ena[slot] = ena; c_sop[slot] = sop; c_eop[slot] = eop; c_err[slot] = err;
        c_mty[slot*MTYW +: MTYW] = mty;
        slot++;
        if (slot == NSEG) flush_beat();
    endtask

    task automatic build_stream();
        int nseg_p, size, k;
        bit err;
        logic [SEGW-1:0] d;
        clear_beat();
        if (WARMUP) flush_beat(); // valid beat with nothing in it
        for (int p = 0; p < NP; p++) begin
            if (p == NP-1) begin
                if (slot != 0) flush_beat();
                size = NSEG*SEGB * 2;
            end else begin
                size = $urandom_range(SEGB+1, MAXSZ);          // at least 2 segments
                if (p % 7 == 3) size = SEGB * $urandom_range(2, 12);
                if ($urandom_range(0, 3) == 0) begin
                    k = $urandom_range(1, NSEG);
                    repeat (k) push_seg(0, 0, 0, 0, 0, '0);
                end
            end
            err    = ($urandom_range(0, 4) == 0);
            nseg_p = (size + SEGB - 1) / SEGB;
            for (int sg = 0; sg < nseg_p; sg++) begin
                for (int b = 0; b < SEGB; b++) d[b*8 +: 8] = 8'($urandom);
                push_seg(1, sg == 0, sg == nseg_p-1, (sg == nseg_p-1) && err,
                         (sg == nseg_p-1) ? nseg_p*SEGB - size : 0, d);
            end
        end
        if (slot != 0) flush_beat();
    endtask

    // ---------------------------------------------------------------------------
    // Driver (random garbage while valid is low)
    // ---------------------------------------------------------------------------
    bit src_done = 0;
    initial begin
        build_stream();
        repeat (10) @(posedge clk);
        rst <= 0;
        repeat (5) @(posedge clk);
        for (int i = 0; i < bq_data.size(); i++) begin
            s_tvalid <= 0;
            if ($urandom_range(0, 3) == 0) repeat ($urandom_range(1, 4)) begin
                s_tdata <= {DW/32{$urandom}};
                s_ena   <= $urandom; s_sop <= $urandom; s_eop <= $urandom; s_err <= $urandom;
                s_mty   <= {$urandom, $urandom};
                @(posedge clk);
            end
            s_tdata  <= bq_data[i];
            s_ena    <= bq_ena[i]; s_sop <= bq_sop[i]; s_eop <= bq_eop[i];
            s_err    <= bq_err[i]; s_mty <= bq_mty[i];
            s_tvalid <= 1;
            @(posedge clk);
            while (!s_tready) @(posedge clk);   // accepted when ready is high
        end
        s_tvalid <= 0;
        src_done = 1;
    end

    // ---------------------------------------------------------------------------
    // Checker: every accepted source beat (valid and ready) goes in a queue, every output beat
    // of seg_axis_alt_2_xlx is compared with the oldest one
    // ---------------------------------------------------------------------------
    logic [DW-1:0]        eq_data [$];
    logic [NSEG-1:0]      eq_ena  [$];
    logic [NSEG-1:0]      eq_sop  [$];
    logic [NSEG-1:0]      eq_eop  [$];
    logic [NSEG-1:0]      eq_err  [$];
    logic [NSEG*MTYW-1:0] eq_mty  [$];

    logic [DW-1:0]        e_data;
    logic [NSEG-1:0]      e_ena, e_sop, e_eop, e_err;
    logic [NSEG*MTYW-1:0] e_mty;

    int errors   = 0;
    int beats    = 0;
    int accepted = 0;
    int pk_rx    = 0;

    always @(posedge clk) begin
        if (!rst) begin
            if (r_tvalid === 1'b1) begin
                if (eq_data.size() == 0) begin
                    if (errors < 20) $display("ERROR @%0t: output beat without an accepted source beat", $time);
                    errors++;
                end else begin
                    e_data = eq_data.pop_front(); e_ena = eq_ena.pop_front(); e_sop = eq_sop.pop_front();
                    e_eop  = eq_eop.pop_front();  e_err = eq_err.pop_front(); e_mty = eq_mty.pop_front();
                    beats++;
                    for (int s = 0; s < NSEG; s++) begin
                        if (r_ena[s] !== e_ena[s] || r_sop[s] !== e_sop[s] || r_eop[s] !== e_eop[s]) begin
                            if (errors < 20)
                                $display("ERROR @%0t: beat %0d seg %0d ena/sop/eop %b%b%b expected %b%b%b", $time, beats, s,
                                         r_ena[s], r_sop[s], r_eop[s], e_ena[s], e_sop[s], e_eop[s]);
                            errors++;
                        end else begin
                            if (e_ena[s] && r_tdata[s*SEGW +: SEGW] !== e_data[s*SEGW +: SEGW]) begin
                                if (errors < 20) $display("ERROR @%0t: beat %0d seg %0d data mismatch", $time, beats, s);
                                errors++;
                            end
                            if (e_ena[s] && e_eop[s]) begin
                                pk_rx++;
                                if (r_mty[s*MTYW +: MTYW] !== e_mty[s*MTYW +: MTYW]) begin
                                    if (errors < 20)
                                        $display("ERROR @%0t: beat %0d seg %0d mty %0d expected %0d", $time, beats, s,
                                                 r_mty[s*MTYW +: MTYW], e_mty[s*MTYW +: MTYW]);
                                    errors++;
                                end
                                if (r_err[s] !== e_err[s]) begin
                                    if (errors < 20)
                                        $display("ERROR @%0t: beat %0d seg %0d err %b expected %b", $time, beats, s, r_err[s], e_err[s]);
                                    errors++;
                                end
                            end else if (r_err[s] !== 1'b0) begin
                                if (errors < 20) $display("ERROR @%0t: beat %0d seg %0d err set on a non eop segment", $time, beats, s);
                                errors++;
                            end
                        end
                    end
                end
            end else if (r_tvalid !== 1'b0) begin
                if (errors < 20) $display("ERROR @%0t: tvalid is %b", $time, r_tvalid);
                errors++;
            end

            if (s_tvalid && s_tready) begin
                eq_data.push_back(s_tdata); eq_ena.push_back(s_ena); eq_sop.push_back(s_sop);
                eq_eop.push_back(s_eop);    eq_err.push_back(s_err); eq_mty.push_back(s_mty);
                accepted++;
            end
        end
    end

    // ---------------------------------------------------------------------------
    // End of test
    // ---------------------------------------------------------------------------
    initial begin
        wait (src_done);
        repeat (20 + READY_LATENCY) @(posedge clk);
        if (accepted != bq_data.size() || beats != accepted || eq_data.size() != 0) begin
            $display("ERROR: source beats %0d, accepted %0d, checked %0d, still queued %0d", bq_data.size(), accepted, beats, eq_data.size());
            errors++;
        end
        $display("NSEG=%0d SEGB=%0d WARMUP=%0d READY_LATENCY=%0d beats=%0d packets=%0d errors=%0d", NSEG, SEGB, WARMUP, READY_LATENCY, beats, pk_rx, errors);
        if (errors == 0) $display("RESULT: PASS");
        else             $display("RESULT: FAIL");
        $finish;
    end

endmodule

`resetall
