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
Xilinx style Segmented AXI-Stream (ena, sop, eop, err, mty) to
Altera style Segmented Stream (inframe, eop_empty, error, skip_crc).
Conversion before shift reg is purely combinational.
The ready-valid handshake for the Altera Segmented Stream is not like the AXI-Stream:
- if the ready is deasserted, the valid must follow after N number of cycels (1-7)
- when valid deasserted bus values must be kept constant

The latency is managed by a simple N-deep shift register, by spec it cannot have latency = 0
*/

module seg_axis_xlx_2_alt #(
  parameter NSEG       = 8,
  parameter SEGB       = 16, // bytes per segment
  // value of skip_crc (same for every segment)
  parameter SKIP_CRC   = 0,
  // valid-ready latency value
  parameter READY_LATENCY = 4
)(
  input wire clk,
  input wire rst,
  // Xilinx style segmented AXI-Stream
  input  wire [NSEG*SEGB*8-1:0]       s_axis_seg_tdata,
  input  wire                         s_axis_seg_tvalid,
  output wire                         s_axis_seg_tready,
  input  wire [NSEG-1:0]              s_axis_seg_tuser_ena,
  input  wire [NSEG-1:0]              s_axis_seg_tuser_sop,
  input  wire [NSEG-1:0]              s_axis_seg_tuser_eop,
  input  wire [NSEG-1:0]              s_axis_seg_tuser_err,
  input  wire [NSEG*$clog2(SEGB)-1:0] s_axis_seg_tuser_mty,

  // Altera style segmented Stream
  output wire [NSEG*SEGB*8-1:0]       m_axis_seg_tdata,
  output wire                         m_axis_seg_tvalid,
  input  wire                         m_axis_seg_tready,
  output wire [NSEG-1:0]              m_axis_seg_tuser_inframe,
  output wire [NSEG*$clog2(SEGB)-1:0] m_axis_seg_tuser_eop_empty,
  output wire [NSEG-1:0]              m_axis_seg_tuser_error,
  output wire [NSEG-1:0]              m_axis_seg_tuser_skip_crc
);

  reg [NSEG*SEGB*8-1:0]       data_shreg      [READY_LATENCY-1:0];
  reg [READY_LATENCY-1:0]     valid_shreg;
  reg [NSEG-1:0]              inframe_sherg   [READY_LATENCY-1:0] = {default:{'d0}};
  reg [NSEG*$clog2(SEGB)-1:0] eop_empty_sherg [READY_LATENCY-1:0] = {default:{'d0}};
  reg [NSEG-1:0]              error_sherg     [READY_LATENCY-1:0] = {default:{'d0}};

  integer i;

  initial begin
    if (READY_LATENCY == 0) begin
      $fatal(1, "[PARAM ERROR] READY_LATENCY (%0d) in %m must be greater than 0.", READY_LATENCY);
    end
  end

  always @(posedge clk) begin
    if (rst) begin
      valid_shreg <= 'd0;
    end else begin
      // need to maintain data when valid is not asserted
      data_shreg[0]      <= (s_axis_seg_tvalid & m_axis_seg_tready) ? s_axis_seg_tdata : data_shreg[0];
      valid_shreg[0]     <= (s_axis_seg_tvalid & m_axis_seg_tready);
      inframe_sherg[0]   <= (s_axis_seg_tvalid & m_axis_seg_tready) ?  (s_axis_seg_tuser_ena & ~s_axis_seg_tuser_eop) : inframe_sherg[0];
      eop_empty_sherg[0] <= (s_axis_seg_tvalid & m_axis_seg_tready) ?  s_axis_seg_tuser_mty : eop_empty_sherg[0];
      error_sherg[0]     <= (s_axis_seg_tvalid & m_axis_seg_tready) ?  s_axis_seg_tuser_err : error_sherg[0];
      for (i = 1; i < READY_LATENCY; i = i + 1) begin
        data_shreg[i]      <= data_shreg[i-1];
        valid_shreg[i]     <= valid_shreg[i-1];
        inframe_sherg[i]   <= inframe_sherg[i-1];
        eop_empty_sherg[i] <= eop_empty_sherg[i-1];
        error_sherg[i]     <= error_sherg[i-1];
      end
    end
  end

  assign m_axis_seg_tdata           = data_shreg[READY_LATENCY-1];
  assign m_axis_seg_tvalid          = valid_shreg[READY_LATENCY-1];
  assign s_axis_seg_tready          = m_axis_seg_tready;
  assign m_axis_seg_tuser_inframe   = inframe_sherg[READY_LATENCY-1];
  assign m_axis_seg_tuser_eop_empty = eop_empty_sherg[READY_LATENCY-1];
  assign m_axis_seg_tuser_error     = error_sherg[READY_LATENCY-1];
  assign m_axis_seg_tuser_skip_crc  = {NSEG{SKIP_CRC[0]}};

endmodule

`resetall
