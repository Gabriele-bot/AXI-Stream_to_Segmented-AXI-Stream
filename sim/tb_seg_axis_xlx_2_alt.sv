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
 Testbench for seg_axis_xlx_2_alt. (Conversion form Xilinx Segmented to Altera Segmented)

 Random packets are packed back to back (next sop in the segment right after the previous eop) in
 Xilinx style beats (ena/sop/eop/err/mty), with random idle segments between some packets, random
 input valid gaps between packets and random output ready. The Altera style output is used as the F-Tile
 does:
  - valid is the ready delayed by exactly READY_LATENCY cycles, whether there is something to send or not;
  - packets are delimited by inframe only (0->1 is sop, the segment where it goes back to 0 is the last one
    of the packet, eop_empty/error taken from it); an idle cycle is valid = 1 with inframe = 0.
 Every packet is compared with the one sent: data, size, error.
 The source never drops valid while a packet is open (the F-Tile would see that as the end of the packet);
 while its valid is low the other source signals carry random garbage.
 The last packet ends in the last segment of a beat, then the stream stays idle.

 Generics: NSEG, SEGB, NP (number of packets)
 */
module tb_seg_axis_xlx_2_alt #(
    parameter NSEG = 8,
    parameter SEGB = 16,
    parameter NP   = 300,
    parameter READY_LATENCY = 4
);

    localparam int MTYW  = $clog2(SEGB);
    localparam int SEGW  = SEGB*8;
    localparam int DW    = NSEG*SEGW;
    localparam int MAXSZ = 400;

    logic clk = 0, rst = 1;
    always #1.25 clk = ~clk;

    logic [DW-1:0]        s_tdata = '0;
    logic                 s_tvalid = 0;
    wire                  s_tready;
    logic [NSEG-1:0]      s_ena = '0, s_sop = '0, s_eop = '0, s_err = '0;
    logic [NSEG*MTYW-1:0] s_mty = '0;

    wire  [DW-1:0]        m_tdata;
    wire                  m_tvalid;
    logic                 m_tready = 0;
    wire  [NSEG-1:0]      m_inframe, m_error, m_skip_crc;
    wire  [NSEG*MTYW-1:0] m_empty;

    seg_axis_xlx_2_alt #(
        .NSEG(NSEG),
        .SEGB(SEGB),
        .READY_LATENCY(READY_LATENCY)
    ) dut (
        .clk(clk),
        .rst(rst),

        .s_axis_seg_tdata(s_tdata),
        .s_axis_seg_tvalid(s_tvalid),
        .s_axis_seg_tready(s_tready),
        .s_axis_seg_tuser_ena(s_ena),
        .s_axis_seg_tuser_sop(s_sop),
        .s_axis_seg_tuser_eop(s_eop),
        .s_axis_seg_tuser_err(s_err),
        .s_axis_seg_tuser_mty(s_mty),

        .m_axis_seg_tdata(m_tdata),
        .m_axis_seg_tvalid(m_tvalid),
        .m_axis_seg_tready(m_tready),
        .m_axis_seg_tuser_inframe(m_inframe),
        .m_axis_seg_tuser_eop_empty(m_empty),
        .m_axis_seg_tuser_error(m_error),
        .m_axis_seg_tuser_skip_crc(m_skip_crc)
    );

    // ---------------------------------------------------------------------------
    // Reference packets
    // ---------------------------------------------------------------------------
    byte unsigned pk_mem  [NP*MAXSZ];
    int           pk_size [NP];
    bit           pk_err  [NP];

    // beats to send
    logic [DW-1:0]        bq_data [$];
    logic [NSEG-1:0]      bq_ena  [$];
    logic [NSEG-1:0]      bq_sop  [$];
    logic [NSEG-1:0]      bq_eop  [$];
    logic [NSEG-1:0]      bq_err  [$];
    logic [NSEG*MTYW-1:0] bq_mty  [$];

    // beat under construction
    logic [DW-1:0]        c_data;
    logic [NSEG-1:0]      c_ena, c_sop, c_eop, c_err;
    logic [NSEG*MTYW-1:0] c_mty;
    int                   slot;

    task automatic clear_beat();
        c_data = '0;
        c_ena  = '0;
        c_sop  = '0;
        c_eop  = '0;
        c_err  = '0;
        c_mty  = '0;
        slot   = 0;
    endtask

    task automatic flush_beat();
        bq_data.push_back(c_data);
        bq_ena.push_back(c_ena);
        bq_sop.push_back(c_sop);
        bq_eop.push_back(c_eop);
        bq_err.push_back(c_err);
        bq_mty.push_back(c_mty);
        clear_beat();
    endtask

    task automatic push_seg(
        input bit ena,
        input bit sop,
        input bit eop,
        input bit err,
        input int mty,
        input logic [SEGW-1:0] d);
        c_data[slot*SEGW +: SEGW] = d;
        c_ena[slot] = ena;
        c_sop[slot] = sop;
        c_eop[slot] = eop;
        c_err[slot] = err;
        c_mty[slot*MTYW +: MTYW] = mty;
        slot++;
        if (slot == NSEG) flush_beat();
    endtask

    task automatic build_stream();
        int nseg_p, size, k;
        logic [SEGW-1:0] d;
        clear_beat();
        for (int p = 0; p < NP; p++) begin
            if (p == NP-1) begin
                // last packet fills whole beats, so it ends in the last segment
                if (slot != 0) flush_beat();
                size = NSEG*SEGB * 2;
            end else begin
                size = $urandom_range(SEGB+1, MAXSZ);
                if (p % 7 == 3) size = SEGB * $urandom_range(2, 12);
                if ($urandom_range(0, 3) == 0) begin
                    k = $urandom_range(1, NSEG);
                    repeat (k) push_seg(0, 0, 0, 0, 0, '0);
                end
            end
            pk_size[p] = size;
            pk_err[p]  = ($urandom_range(0, 9) == 0);
            for (int b = 0; b < size; b++) pk_mem[p*MAXSZ + b] = $urandom;
            nseg_p = (size + SEGB - 1) / SEGB;
            for (int sg = 0; sg < nseg_p; sg++) begin
                for (int b = 0; b < SEGB; b++)
                    d[b*8 +: 8] = (sg*SEGB + b < size) ? pk_mem[p*MAXSZ + sg*SEGB + b] : 8'($urandom);
                push_seg(1, sg == 0, sg == nseg_p-1, (sg == nseg_p-1) && pk_err[p],
                    (sg == nseg_p-1) ? nseg_p*SEGB - size : 0, d);
            end
        end
        if (slot != 0) flush_beat();
    endtask

    // ---------------------------------------------------------------------------
    // Driver
    // ---------------------------------------------------------------------------
    bit src_done = 0;
    bit pkt_open;

    // valid low, random garbage on everything else: none of it must reach the output as packet data
    task automatic drive_idle();
        s_tvalid <= 0;
        s_tdata  <= {(DW/32){$urandom}};
        s_ena    <= $urandom;
        s_sop    <= $urandom;
        s_eop    <= $urandom;
        s_err    <= $urandom;
        s_mty    <= {(NSEG*MTYW/32+1){$urandom}};
    endtask

    initial begin
        build_stream();
        repeat (10) @(posedge clk);
        rst <= 0;
        repeat (5) @(posedge clk);
        for (int i = 0; i < bq_data.size(); i++) begin
            // gaps only when the previous beat left no packet open
            pkt_open = (i > 0) && bq_ena[i-1][NSEG-1] && !bq_eop[i-1][NSEG-1];
            if (!pkt_open && $urandom_range(0, 3) == 0) begin
                repeat ($urandom_range(1, 4)) begin
                    drive_idle();
                    @(posedge clk);
                end
            end
            s_tdata  <= bq_data[i];
            s_ena    <= bq_ena[i];
            s_sop    <= bq_sop[i];
            s_eop    <= bq_eop[i];
            s_err    <= bq_err[i];
            s_mty    <= bq_mty[i];
            s_tvalid <= 1;
            @(posedge clk);
            while (!s_tready) @(posedge clk);
        end
        drive_idle();
        src_done = 1;
    end

    // Altera ready: mostly high with random single low cycles and some long low periods
    int low_cnt = 0;
    always @(posedge clk) begin
        if (low_cnt > 0) begin
            m_tready <= 0;
            low_cnt  <= low_cnt - 1;
        end else if ($urandom_range(0, 19) == 0) begin
            m_tready <= 0;
            low_cnt  <= $urandom_range(1, 12);
        end else begin
            m_tready <= ($urandom_range(0, 3) != 0);
        end
    end

    // ---------------------------------------------------------------------------
    // Monitor: decode the Altera style output
    // ---------------------------------------------------------------------------
    byte unsigned rx_buf [MAXSZ + NSEG*SEGB*4];
    int           rx_len = 0;
    int           rx_cnt = 0;
    int           errors = 0;
    bit                   prev_in = 0;
    logic [MTYW-1:0]      prev_empty = '0;
    bit                   prev_err = 0;

    task automatic finish_packet();
        int size;
        if (rx_cnt >= NP) begin
            $display("ERROR: extra packet received (len %0d)", rx_len);
            errors++;
        end else begin
            size = rx_len - prev_empty;
            if (size != pk_size[rx_cnt]) begin
                $display("ERROR: packet %0d size %0d, expected %0d", rx_cnt, size, pk_size[rx_cnt]);
                errors++;
            end else begin
                for (int b = 0; b < size; b++)
                    if (rx_buf[b] !== pk_mem[rx_cnt*MAXSZ + b]) begin
                        $display("ERROR: packet %0d byte %0d is %02x, expected %02x",
                            rx_cnt, b, rx_buf[b], pk_mem[rx_cnt*MAXSZ + b]);
                        errors++;
                        break;
                    end
                if (prev_err !== pk_err[rx_cnt]) begin
                    $display("ERROR: packet %0d error %0b, expected %0b", rx_cnt, prev_err, pk_err[rx_cnt]);
                    errors++;
                end
            end
            rx_cnt++;
        end
    endtask

    always @(posedge clk) begin
        if (!rst && m_tvalid) begin // every valid cycle is sampled, idle ones have inframe = 0
            if (m_skip_crc !== '0) begin
                $display("ERROR: skip_crc not 0");
                errors++;
            end
            for (int s = 0; s < NSEG; s++) begin
                // inframe = 1 : segment inside the packet (0 -> 1 is the sop)
                // inframe = 0 after 1 : last segment of the packet, it carries the last bytes,
                //                       eop_empty and error are valid here
                if (m_inframe[s] || prev_in) begin
                    if (rx_len + SEGB <= $size(rx_buf)) begin
                        for (int b = 0; b < SEGB; b++)
                            rx_buf[rx_len + b] = m_tdata[s*SEGW + b*8 +: 8];
                        rx_len += SEGB;
                    end
                end
                if (prev_in && !m_inframe[s]) begin
                    prev_empty = m_empty[s*MTYW +: MTYW];
                    prev_err   = m_error[s];
                    finish_packet();
                    rx_len = 0;
                end
                prev_in = m_inframe[s];
            end
        end
    end

    // ---------------------------------------------------------------------------
    // Protocol checks (ready latency):
    //  - valid at cycle c is equal to ready at cycle c - READY_LATENCY (packets to send or not)
    //  - while valid is low the buses keep the value of the previous cycle
    // ---------------------------------------------------------------------------
    logic [READY_LATENCY-1:0] rdy_hist = '0; // rdy_hist[k] = ready k+1 cycles ago
    logic [DW-1:0]        hold_tdata;
    logic [NSEG-1:0]      hold_inframe, hold_error;
    logic [NSEG*MTYW-1:0] hold_empty;
    bit                   seen_valid = 0;
    int                   valid_cycles = 0;
    int                   idle_cycles  = 0; // valid cycles carrying no packet data

    always @(posedge clk) begin
        if (!rst) begin
            if (m_tvalid !== rdy_hist[READY_LATENCY-1]) begin
                $display("ERROR @%0t: valid = %b, ready %0d cycles before was %b",
                    $time, m_tvalid, READY_LATENCY, rdy_hist[READY_LATENCY-1]);
                errors++;
            end
            if (m_tvalid) begin
                valid_cycles++;
                if (m_inframe === '0) idle_cycles++;
                seen_valid = 1;
            end else if (seen_valid) begin
                if (m_tdata !== hold_tdata || m_inframe !== hold_inframe ||
                m_empty !== hold_empty || m_error !== hold_error) begin
                    $display("ERROR @%0t: buses changed while valid is low", $time);
                    errors++;
                end
            end
        end
        rdy_hist     <= {rdy_hist, m_tready & ~rst}; // the DUT ignores ready in reset
        hold_tdata   <= m_tdata;
        hold_inframe <= m_inframe;
        hold_error   <= m_error;
        hold_empty   <= m_empty;
    end

    // ---------------------------------------------------------------------------
    // End of test
    // ---------------------------------------------------------------------------
    initial begin
        automatic int timeout = 0;
        wait (src_done);
        while (rx_cnt < NP && timeout < 2000) begin
            @(posedge clk);
            timeout++;
        end
        repeat (50) @(posedge clk);
        // the stream is idle now: valid has to keep following ready (checked above)
        if (idle_cycles == 0) begin
            $display("ERROR: no idle valid cycle seen");
            errors++;
        end
        if (rx_cnt != NP) begin
            $display("ERROR: received %0d packets, expected %0d", rx_cnt, NP);
            errors++;
        end
        if (prev_in) begin
            $display("ERROR: packet still open at the end of the test");
            errors++;
        end
        $display("NSEG=%0d SEGB=%0d RL=%0d packets=%0d valid=%0d idle=%0d errors=%0d",
            NSEG, SEGB, READY_LATENCY, rx_cnt, valid_cycles, idle_cycles, errors);
        if (errors == 0) $display("RESULT: PASS");
        else             $display("RESULT: FAIL");
        $finish;
    end

endmodule

`resetall
