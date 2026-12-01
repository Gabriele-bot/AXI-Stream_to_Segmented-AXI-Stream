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
 Testbench for seg_axis_alt_2_xlx (Altera F-Tile RX MAC segmented stream -> Xilinx style segmented stream).

 The stimulus is built directly in the Altera encoding, independent of any other module:
   a packet of n segments has inframe = 1 on the first n-1 segments and inframe = 0 on the last one, which
   still carries the last bytes, eop_empty and the error. A packet has at least 2 segments.
 Packets are packed back to back (next packet in the segment right after the EOP one), with random idle
 segments (inframe = 0) in between, and random valid gaps (also in the middle of a packet). While valid is low
 everything is driven with random garbage. error / fcs_error / eop_empty carry random garbage on every
 segment that is not an EOP one. The error is coded randomly as a 2 bit error code (1..3) or as fcs_error.

 Every beat with valid = 1 is queued with the Xilinx style beat that has to come out (one cycle later) and is
 compared with the output: valid, ena, sop, eop on every segment, data on the enabled ones, mty and err on
 the eop ones (err must be 0 on all the other segments).

 Generics: NSEG, SEGB, NP (number of packets)
 */
module tb_seg_axis_alt_2_xlx #(
    parameter NSEG = 8,
    parameter SEGB = 8,
    parameter NP   = 300
);

    localparam int MTYW  = $clog2(SEGB);
    localparam int SEGW  = SEGB*8;
    localparam int DW    = NSEG*SEGW;
    localparam int MAXSZ = 400;

    logic clk = 0, rst = 1;
    always #1.25 clk = ~clk;

    // Altera style input
    logic [DW-1:0]        s_tdata = '0;
    logic                 s_tvalid = 0;
    logic [NSEG-1:0]      s_inframe = '0, s_fcs_error = '0;
    logic [NSEG*MTYW-1:0] s_eop_empty = '0;
    logic [2*NSEG-1:0]    s_error = '0;

    // Xilinx style output
    wire  [DW-1:0]        r_tdata;
    wire                  r_tvalid;
    wire  [NSEG-1:0]      r_ena, r_sop, r_eop, r_err;
    wire  [NSEG*MTYW-1:0] r_mty;

    seg_axis_alt_2_xlx #(.NSEG(NSEG), .SEGB(SEGB)) dut (
        .clk(clk), .rst(rst),
        .s_axis_seg_tdata(s_tdata), .s_axis_seg_tvalid(s_tvalid),
        .s_axis_seg_tuser_inframe(s_inframe), .s_axis_seg_tuser_eop_empty(s_eop_empty),
        .s_axis_seg_tuser_error(s_error), .s_axis_seg_tuser_fcs_error(s_fcs_error),
        .m_axis_seg_tdata(r_tdata), .m_axis_seg_tvalid(r_tvalid),
        .m_axis_seg_tuser_ena(r_ena), .m_axis_seg_tuser_sop(r_sop), .m_axis_seg_tuser_eop(r_eop),
        .m_axis_seg_tuser_err(r_err), .m_axis_seg_tuser_mty(r_mty)
    );

    // ---------------------------------------------------------------------------
    // Beats to send (Altera) and expected beats (Xilinx)
    // ---------------------------------------------------------------------------
    logic [DW-1:0]        bq_data  [$];
    logic [NSEG-1:0]      bq_inf   [$];
    logic [NSEG*MTYW-1:0] bq_empty [$];
    logic [2*NSEG-1:0]    bq_error [$];
    logic [NSEG-1:0]      bq_fcs   [$];

    logic [NSEG-1:0]      xq_ena [$];
    logic [NSEG-1:0]      xq_sop [$];
    logic [NSEG-1:0]      xq_eop [$];
    logic [NSEG-1:0]      xq_err [$];
    logic [NSEG*MTYW-1:0] xq_mty [$];

    // beat under construction
    logic [DW-1:0]        c_data;
    logic [NSEG-1:0]      c_inf, c_fcs, c_ena, c_sop, c_eop, c_err;
    logic [NSEG*MTYW-1:0] c_empty, c_mty;
    logic [2*NSEG-1:0]    c_error;
    int                   slot;

    task automatic clear_beat();
        c_data = '0; c_inf = '0; c_fcs = '0; c_empty = '0; c_error = '0;
        c_ena = '0; c_sop = '0; c_eop = '0; c_err = '0; c_mty = '0; slot = 0;
    endtask

    task automatic flush_beat();
        bq_data.push_back(c_data); bq_inf.push_back(c_inf); bq_empty.push_back(c_empty);
        bq_error.push_back(c_error); bq_fcs.push_back(c_fcs);
        xq_ena.push_back(c_ena); xq_sop.push_back(c_sop); xq_eop.push_back(c_eop);
        xq_err.push_back(c_err); xq_mty.push_back(c_mty);
        clear_beat();
    endtask

    // junk on the signals that are only valid on EOP segments
    task automatic junk(input int sl);
        c_error[2*sl +: 2] = $urandom_range(0, 3);
        c_fcs[sl]          = $urandom_range(0, 1);
        for (int b = 0; b < MTYW; b++) c_empty[sl*MTYW + b] = $urandom_range(0, 1);
    endtask

    task automatic push_idle();
        for (int b = 0; b < SEGW; b++) c_data[slot*SEGW + b] = $urandom_range(0, 1);
        c_inf[slot] = 0;
        junk(slot);
        slot++;
        if (slot == NSEG) flush_beat();
    endtask

    // fcs: error coded in fcs_error, otherwise as 2 bit code
    task automatic push_pkt_seg(input bit first, input bit last, input bit err, input bit use_fcs,
                                input int empty, input logic [SEGW-1:0] d);
        c_data[slot*SEGW +: SEGW] = d;
        c_inf[slot] = !last;                 // the EOP segment has inframe = 0
        c_ena[slot] = 1; c_sop[slot] = first; c_eop[slot] = last;
        if (last) begin
            c_empty[slot*MTYW +: MTYW] = empty;
            c_mty[slot*MTYW +: MTYW]   = empty;
            c_error[2*slot +: 2] = (err && !use_fcs) ? $urandom_range(1, 3) : 0;
            c_fcs[slot]          = (err && use_fcs);
            c_err[slot]          = err;
        end else begin
            junk(slot);
        end
        slot++;
        if (slot == NSEG) flush_beat();
    endtask

    task automatic build_stream();
        int nseg_p, size, k;
        bit err, use_fcs;
        logic [SEGW-1:0] d;
        clear_beat();
        for (int p = 0; p < NP; p++) begin
            if (p == NP-1) begin
                if (slot != 0) flush_beat();
                size = NSEG*SEGB * 2;      // the EOP segment is the last one of a beat
            end else begin
                size = $urandom_range(SEGB+1, MAXSZ);        // at least 2 segments
                if (p % 7 == 3) size = SEGB * $urandom_range(2, 12);
                if ($urandom_range(0, 3) == 0) begin
                    k = $urandom_range(1, NSEG);
                    repeat (k) push_idle();
                end
            end
            err     = ($urandom_range(0, 4) == 0);
            use_fcs = $urandom_range(0, 1);
            nseg_p  = (size + SEGB - 1) / SEGB;
            for (int sg = 0; sg < nseg_p; sg++) begin
                for (int b = 0; b < SEGB; b++) d[b*8 +: 8] = 8'($urandom);
                push_pkt_seg(sg == 0, sg == nseg_p-1, err, use_fcs, nseg_p*SEGB - size, d);
            end
        end
        if (slot != 0) flush_beat();
    endtask

    // ---------------------------------------------------------------------------
    // Driver: random valid gaps, random garbage while valid is low
    // ---------------------------------------------------------------------------
    bit src_done = 0;
    initial begin
        build_stream();
        repeat (10) @(posedge clk);
        rst <= 0;
        // no idle beat after reset: the first packet may start right away, in segment 0
        for (int i = 0; i < bq_data.size(); i++) begin
            s_tvalid <= 0;
            if ($urandom_range(0, 3) == 0) repeat ($urandom_range(1, 6)) begin
                s_tdata     <= {DW/32{$urandom}};
                s_inframe   <= $urandom;
                s_fcs_error <= $urandom;
                s_error     <= {$urandom, $urandom};
                s_eop_empty <= {$urandom, $urandom};
                @(posedge clk);
            end
            s_tdata     <= bq_data[i];
            s_inframe   <= bq_inf[i];
            s_eop_empty <= bq_empty[i];
            s_error     <= bq_error[i];
            s_fcs_error <= bq_fcs[i];
            s_tvalid    <= 1;
            @(posedge clk);
        end
        s_tvalid <= 0;
        src_done = 1;
    end

    // ---------------------------------------------------------------------------
    // Checker
    // ---------------------------------------------------------------------------
    logic [NSEG-1:0]      eq_ena [$];
    logic [NSEG-1:0]      eq_sop [$];
    logic [NSEG-1:0]      eq_eop [$];
    logic [NSEG-1:0]      eq_err [$];
    logic [NSEG*MTYW-1:0] eq_mty [$];
    logic [DW-1:0]        eq_data [$];

    logic [DW-1:0]        e_data;
    logic [NSEG-1:0]      e_ena, e_sop, e_eop, e_err;
    logic [NSEG*MTYW-1:0] e_mty;

    logic v_del = 0;
    int errors = 0;
    int beats  = 0;
    int sent   = 0;
    int pk_rx  = 0;

    always @(posedge clk) begin
        if (!rst) begin
            if (r_tvalid !== v_del) begin
                if (errors < 20) $display("ERROR @%0t: tvalid %b expected %b", $time, r_tvalid, v_del);
                errors++;
            end
            if (r_tvalid === 1'b1 && v_del) begin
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
            // the beat sampled at this edge comes out one cycle later
            if (s_tvalid) begin
                eq_data.push_back(bq_data[sent]);
                eq_ena.push_back(xq_ena[sent]); eq_sop.push_back(xq_sop[sent]); eq_eop.push_back(xq_eop[sent]);
                eq_err.push_back(xq_err[sent]); eq_mty.push_back(xq_mty[sent]);
                sent++;
            end
            v_del <= s_tvalid;
        end
    end

    // ---------------------------------------------------------------------------
    // End of test
    // ---------------------------------------------------------------------------
    initial begin
        wait (src_done);
        repeat (20) @(posedge clk);
        if (beats != bq_data.size()) begin
            $display("ERROR: %0d beats checked, expected %0d", beats, bq_data.size());
            errors++;
        end
        if (pk_rx != NP) begin
            $display("ERROR: %0d packets (eop) seen, expected %0d", pk_rx, NP);
            errors++;
        end
        $display("NSEG=%0d SEGB=%0d beats=%0d packets=%0d errors=%0d", NSEG, SEGB, beats, pk_rx, errors);
        if (errors == 0) $display("RESULT: PASS");
        else             $display("RESULT: FAIL");
        $finish;
    end

endmodule

`resetall
