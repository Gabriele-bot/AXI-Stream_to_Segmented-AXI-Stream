// SPDX-License-Identifier: CERN-OHL-P-2.0
// Copyright 2026 Gabriele Bortolato
// Source Location: https://github.com/Gabriele-bot/AXI-Stream_to_Segmented-AXI-Stream
// This source describes Open Hardware and is licensed under the CERN-OHL-P v2.
// You may redistribute and modify this documentation and make products using it
// under the terms of the CERN-OHL-P v2 (https://ohwr.org/cern_ohl_p_v2.txt).
// This documentation is distributed WITHOUT ANY EXPRESS OR IMPLIED WARRANTY,
// INCLUDING OF MERCHANTABILITY, SATISFACTORY QUALITY AND FITNESS FOR A PARTICULAR PURPOSE.
// Please see the CERN-OHL-P v2 for applicable conditions.
`resetall `timescale 1ns / 1ps `default_nettype none

/*
Altera style Segmented Stream (inframe, eop_empty, error, skip_crc) to
Xilinx style Segmented AXI-Stream (ena, sop, eop, err, mty).

No ready signal, as the input comes form the Altera F-Tile Ethernet, where backpressure is not handled.
Errors are mapped to a signle bit per segment, so it could mean fcs error, malformed packet (too long or too short) and so on
*/

module seg_axis_alt_2_xlx #(
    parameter NSEG       = 8,
    parameter SEGB       = 16 // bytes per segment
)(
    input wire clk,
    input wire rst,
    // Altera style segmented Stream
    input  wire [NSEG*SEGB*8-1:0]       s_axis_seg_tdata,
    input  wire                         s_axis_seg_tvalid,
    input  wire [NSEG-1:0]              s_axis_seg_tuser_inframe,
    input  wire [NSEG*$clog2(SEGB)-1:0] s_axis_seg_tuser_eop_empty,
    input  wire [2*NSEG-1:0]            s_axis_seg_tuser_error,
    input  wire [NSEG-1:0]              s_axis_seg_tuser_fcs_error,

    // Xilinx style segmented AXI-Stream
    output wire [NSEG*SEGB*8-1:0]       m_axis_seg_tdata,
    output wire                         m_axis_seg_tvalid,
    output wire [NSEG-1:0]              m_axis_seg_tuser_ena,
    output wire [NSEG-1:0]              m_axis_seg_tuser_sop,
    output wire [NSEG-1:0]              m_axis_seg_tuser_eop,
    output wire [NSEG-1:0]              m_axis_seg_tuser_err,
    output wire [NSEG*$clog2(SEGB)-1:0] m_axis_seg_tuser_mty

);

    reg                         s_axis_seg_tvalid_reg;   
    reg [NSEG-1:0]              s_axis_seg_tuser_inframe_reg;       
    reg [NSEG-1:0]              s_axis_seg_last_valid_tuser_inframe_reg;  

    reg [NSEG*SEGB*8-1:0]       m_axis_seg_tdata_reg;
    reg                         m_axis_seg_tvalid_reg;
    reg [NSEG-1:0]              m_axis_seg_tuser_ena_reg;
    reg [NSEG-1:0]              m_axis_seg_tuser_sop_reg;
    reg [NSEG-1:0]              m_axis_seg_tuser_eop_reg;
    reg [NSEG-1:0]              m_axis_seg_tuser_err_reg;
    reg [NSEG*$clog2(SEGB)-1:0] m_axis_seg_tuser_mty_reg;

    integer s;

    always @(posedge clk) begin
        if (rst) begin
            s_axis_seg_tvalid_reg                   <= 1'b0;
            s_axis_seg_tuser_inframe_reg            <= 'd0;
            s_axis_seg_last_valid_tuser_inframe_reg <= 'd0;

            m_axis_seg_tdata_reg     <= 'd0;
            m_axis_seg_tvalid_reg    <= 1'b0;
        end else begin
            s_axis_seg_tvalid_reg                   <= s_axis_seg_tvalid;
            s_axis_seg_tuser_inframe_reg            <= s_axis_seg_tuser_inframe;
            s_axis_seg_last_valid_tuser_inframe_reg <= s_axis_seg_tvalid ? s_axis_seg_tuser_inframe : s_axis_seg_last_valid_tuser_inframe_reg;

            m_axis_seg_tdata_reg     <= s_axis_seg_tdata;
            m_axis_seg_tvalid_reg    <= s_axis_seg_tvalid;
            for (s = 0; s < NSEG; s++) begin
                m_axis_seg_tuser_err_reg[s] <= |s_axis_seg_tuser_error[s*2+:2] | s_axis_seg_tuser_fcs_error[s];
                if (s == 0) begin
                    if (s_axis_seg_tvalid_reg) begin
                        if (!s_axis_seg_tuser_inframe_reg[NSEG-1]) begin // EOP happened in the last beat
                            if (s_axis_seg_tuser_inframe[0] &&  s_axis_seg_tvalid) begin // valid and valid segment, this is SOP
                                m_axis_seg_tuser_ena_reg[0] <= 1'b1;
                                m_axis_seg_tuser_sop_reg[0] <= 1'b1;
                                m_axis_seg_tuser_eop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_mty_reg[0+:$clog2(SEGB)] <= 'd0;
                            end else begin // invalid segment
                                m_axis_seg_tuser_ena_reg[0] <= 1'b0;
                                m_axis_seg_tuser_sop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_eop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_mty_reg[0+:$clog2(SEGB)] <= 'd0;
                            end
                        end else if (s_axis_seg_tuser_inframe_reg[NSEG-1]) begin // valid last segment in the last beat
                            if (!s_axis_seg_tuser_inframe[0] &&  s_axis_seg_tvalid) begin // not inframe and valid segment, this is EOP
                                m_axis_seg_tuser_ena_reg[0] <= 1'b1;
                                m_axis_seg_tuser_sop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_eop_reg[0] <= 1'b1;
                                m_axis_seg_tuser_mty_reg[0+:$clog2(SEGB)] <= s_axis_seg_tuser_eop_empty[0+:$clog2(SEGB)];
                            end else if (s_axis_seg_tuser_inframe[0] &&  s_axis_seg_tvalid) begin // inframe but not SOP
                                m_axis_seg_tuser_ena_reg[0] <= 1'b1;
                                m_axis_seg_tuser_sop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_eop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_mty_reg[0+:$clog2(SEGB)] <= 'd0;
                            end else begin // invalid segment
                                m_axis_seg_tuser_ena_reg[0] <= 1'b0;
                                m_axis_seg_tuser_sop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_eop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_mty_reg[0+:$clog2(SEGB)] <='d0;
                            end
                        end else begin // segment not valid
                            m_axis_seg_tuser_ena_reg[0] <= 1'b0;
                            m_axis_seg_tuser_sop_reg[0] <= 1'b0;
                            m_axis_seg_tuser_eop_reg[0] <= 1'b0;
                            m_axis_seg_tuser_mty_reg[0+:$clog2(SEGB)] <='d0;
                        end
                    end else begin // last beat was invalid
                        if (!s_axis_seg_last_valid_tuser_inframe_reg[NSEG-1]) begin // EOP happened in the last valid beat
                            if (s_axis_seg_tuser_inframe[0] &&  s_axis_seg_tvalid) begin // valid and valid segment, this is SOP
                                m_axis_seg_tuser_ena_reg[0] <= 1'b1;
                                m_axis_seg_tuser_sop_reg[0] <= 1'b1;
                                m_axis_seg_tuser_eop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_mty_reg[0+:$clog2(SEGB)] <= 'd0;
                            end else begin // invalid segment
                                m_axis_seg_tuser_ena_reg[0] <= 1'b0;
                                m_axis_seg_tuser_sop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_eop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_mty_reg[0+:$clog2(SEGB)] <= 'd0;
                            end
                        end else if (s_axis_seg_last_valid_tuser_inframe_reg[NSEG-1]) begin // valid last segment in the last valid beat
                            if (!s_axis_seg_tuser_inframe[0] &&  s_axis_seg_tvalid) begin // not inframe and valid segment, this is EOP
                                m_axis_seg_tuser_ena_reg[0] <= 1'b1;
                                m_axis_seg_tuser_sop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_eop_reg[0] <= 1'b1;
                                m_axis_seg_tuser_mty_reg[0+:$clog2(SEGB)] <= s_axis_seg_tuser_eop_empty[0+:$clog2(SEGB)];
                            end else if (s_axis_seg_tuser_inframe[0] &&  s_axis_seg_tvalid) begin // inframe but not SOP
                                m_axis_seg_tuser_ena_reg[0] <= 1'b1;
                                m_axis_seg_tuser_sop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_eop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_mty_reg[0+:$clog2(SEGB)] <= 'd0;
                            end else begin // invalid segment
                                m_axis_seg_tuser_ena_reg[0] <= 1'b0;
                                m_axis_seg_tuser_sop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_eop_reg[0] <= 1'b0;
                                m_axis_seg_tuser_mty_reg[0+:$clog2(SEGB)] <= 'd0;
                            end
                        end else begin // segment not valid
                            m_axis_seg_tuser_ena_reg[0] <= 1'b0;
                            m_axis_seg_tuser_sop_reg[0] <= 1'b0;
                            m_axis_seg_tuser_eop_reg[0] <= 1'b0;
                            m_axis_seg_tuser_mty_reg[0+:$clog2(SEGB)] <= 'd0;
                        end
                    end
                end else begin
                    if (!s_axis_seg_tuser_inframe[s-1] && s_axis_seg_tvalid) begin // EOP happened in the last segment or simply no data
                        if (s_axis_seg_tuser_inframe[s] &&  s_axis_seg_tvalid) begin // valid and valid segment, this is SOP
                            m_axis_seg_tuser_ena_reg[s] <= 1'b1;
                            m_axis_seg_tuser_sop_reg[s] <= 1'b1;
                            m_axis_seg_tuser_eop_reg[s] <= 1'b0;
                            m_axis_seg_tuser_mty_reg[s*$clog2(SEGB)+:$clog2(SEGB)]  <= 'd0;
                        end else begin // segment not valid, or completely invalid beat
                            m_axis_seg_tuser_ena_reg[s] <= 1'b0;
                            m_axis_seg_tuser_eop_reg[s] <= 1'b0;
                            m_axis_seg_tuser_sop_reg[s] <= 1'b0;
                            m_axis_seg_tuser_mty_reg[s*$clog2(SEGB)+:$clog2(SEGB)] <= 'd0;
                        end
                    end else if (s_axis_seg_tuser_inframe[s-1] && s_axis_seg_tvalid) begin // valid last segment
                        if (!s_axis_seg_tuser_inframe[s] &&  s_axis_seg_tvalid) begin // not inframe and valid segment, this is EOP
                            m_axis_seg_tuser_ena_reg[s] <= 1'b1;
                            m_axis_seg_tuser_sop_reg[s] <= 1'b0;
                            m_axis_seg_tuser_eop_reg[s] <= 1'b1;
                            m_axis_seg_tuser_mty_reg[s*$clog2(SEGB)+:$clog2(SEGB)] <= s_axis_seg_tuser_eop_empty[s*$clog2(SEGB)+:$clog2(SEGB)];
                        end else if (s_axis_seg_tuser_inframe[s] &&  s_axis_seg_tvalid) begin // inframe but not SOP
                            m_axis_seg_tuser_ena_reg[s] <= 1'b1;
                            m_axis_seg_tuser_eop_reg[s] <= 1'b0;
                            m_axis_seg_tuser_sop_reg[s] <= 1'b0;
                            m_axis_seg_tuser_mty_reg[s*$clog2(SEGB)+:$clog2(SEGB)] <= 'd0;
                        end
                    end else begin // segment not valid, or completely invalid beat
                        m_axis_seg_tuser_ena_reg[s] <= 1'b0;
                        m_axis_seg_tuser_eop_reg[s] <= 1'b0;
                        m_axis_seg_tuser_sop_reg[s] <= 1'b0;
                        m_axis_seg_tuser_mty_reg[s*$clog2(SEGB)+:$clog2(SEGB)] <= 'd0;
                    end
                end
            end
        end
    end

    axis_srl_register #(
        .DATA_WIDTH(NSEG*SEGB*8),
        .KEEP_ENABLE(0),
        .KEEP_WIDTH(1),
        .LAST_ENABLE(0),
        .ID_ENABLE(0),
        .ID_WIDTH(1),
        .DEST_ENABLE(0),
        .DEST_WIDTH(1),
        .USER_ENABLE(1),
        .USER_WIDTH(NSEG*4+NSEG*$clog2(SEGB))
    ) axis_srl_register_instance (
        .clk(clk),
        .rst(rst),

        .s_axis_tdata (m_axis_seg_tdata_reg),
        .s_axis_tkeep (0),
        .s_axis_tvalid(m_axis_seg_tvalid_reg),
        .s_axis_tready(),
        .s_axis_tlast (0),
        .s_axis_tid   (0),
        .s_axis_tdest (0),
        .s_axis_tuser ({
            m_axis_seg_tuser_ena_reg,
            m_axis_seg_tuser_sop_reg,
            m_axis_seg_tuser_eop_reg,
            m_axis_seg_tuser_err_reg & m_axis_seg_tuser_eop_reg,
            m_axis_seg_tuser_mty_reg
            }),

        .m_axis_tdata (m_axis_seg_tdata),
        .m_axis_tvalid(m_axis_seg_tvalid),
        .m_axis_tready(1'b1),
        .m_axis_tuser ({
            m_axis_seg_tuser_ena,
            m_axis_seg_tuser_sop,
            m_axis_seg_tuser_eop,
            m_axis_seg_tuser_err,
            m_axis_seg_tuser_mty
            })
    );

endmodule

`resetall
 