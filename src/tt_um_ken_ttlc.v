/*
==============================================================================
tt_um_ken_ttlc.v:  Tiny Tapeout Logic Controller using MC14500B

Copyright 2024 by Ken Pettit <pettitkd@gmail.com>

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions
are met:
1. Redistributions of source code must retain the above copyright
   notice, this list of conditions and the following disclaimer.
2. Redistributions in binary form must reproduce the above copyright
   notice, this list of conditions and the following disclaimer in the
   documentation and/or other materials provided with the distribution.

THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
SUCH DAMAGE.

==============================================================================
*/

// ==============================================================================
// I/O Usage:
//
//
//                          +------------------------+
//                          |     tt_um_ttlc         |
//          On              |                        |
//         Reset            |ui_in             uo_out|
//           |          pa0 | 0                    0 | pb0
//           |          pa1 | 1                    1 | pb1
//     baud  |          pa2 | 2                    2 | pb2
//      div -+     rx / pa3 | 3                    3 | pb3
//           |          pa4 | 4                    4 | pb4 / tx
//           |          pa5 | 5                    5 | pb5
//           |          pa6 | 6                    6 | pb6
//           baud_set / pa7 | 7                    7 | pb7 / baud_ref
//                          |                        |
//                          |                   uio  |
//                          |                      0 | cs    / ce_latch
//                          |                      1 | mosi  / dq1 / ce0
//                          |                      2 | miso  / dq2 / ce1
//                          |                      3 | sclk
//                          |                      4 | scl / rx  / portc_io[0]
//                          |                      5 | sda / tx  / portc_io[1]
//                          |                      6 | scl / dq3 / portc_io[2] / rx
//                          |                      7 | sda / dp4 / portc_io[3]
//                          |                        |
//                          +------------------------+
//
//
//   ui: Sampled at reset
//      7: HIGH to sample ui[6:0] as BAUD divider at reset and disable AutoBaud
//    6-0: When [7] is HIGH at reset, sets the UART BAUD divider.
//
// ==============================================================================

module tt_um_ken_ttlc
(
`ifdef USE_POWER_PINS
    input                  VPWR,
    input                  VGND,
`endif
   input   wire [7:0]      ui_in,            // Connected to the input switches
   output  wire [7:0]      uo_out,           // Connected to the 7 segment display
   input   wire [7:0]      uio_in,
   output  wire [7:0]      uio_out,
   output  wire [7:0]      uio_oe,           // BIDIR Enable (0=input, 1=output)
   
   // Control inputs
   input   wire            ena,              // Will go high when the design is enabled
   input   wire            clk,              // System clock 
   input   wire            rst_n             // Active low reset
);
   // ==========================================================================
   // Debug bus signals
   // ==========================================================================
   wire                 debug_rx;
   wire                 debug_tx;
   wire                 baud_ref;

   reg  [2:0]           rst_n_r;
   reg  [2:0]           rst_async_n_r;

   // ==========================================================================
   // I/O mux control signals
   // ==========================================================================
   wire [15:0]          output_mux_bits;     // Output select bits per output
   wire [7:0]           io_mux_bits;         // I/O select bits per BIDIR

   // ==========================================================================
   // Debug signals
   // ==========================================================================
   wire   [7:0]         dbg_a;
   wire   [15:0]        dbg_di;
   wire   [15:0]        dbg_do;
//   wire   [15:0]        dbg_do_ttlc;
   wire   [15:0]        dbg_do_regs;
   wire                 dbg_we;
   wire                 dbg_rd;
   wire                 dbg_reset;
   wire                 dbg_ready;
//   wire                 dbg_ready_ttlc;
   wire                 dbg_ready_regs;
   wire                 dbg_halted;

   // ==========================================================================
   // UART signals
   // ==========================================================================
   wire    [7:0]        ttlc_tx_d;
   wire    [7:0]        ttlc_rx_d;
   wire                 ttlc_tx_wr;
   wire                 ttlc_rx_rd;
   wire                 ttlc_rx_data_avail;
   wire                 ttlc_tx_buf_empty;
   reg                  rx1_r1, rx1_r2;
   reg                  rx2_r1, rx2_r2;
   reg                  rx3_r1, rx3_r2;

   // ==========================================================================
   // Baud rate control signals
   // ==========================================================================
   wire    [6:0]        baud_div;
   wire                 baud_set;
   wire                 brg_wr;
   wire    [7:0]        brg_div;
   wire    [1:0]        rx_sel;

   // ==========================================================================
   // QSPI Arbiter debug signals
   // ==========================================================================
   wire [23:0]          debug_addr;          // 8Mx32
   wire [15:0]          debug_rdata;         // Read data
   wire [15:0]          debug_wdata;         // Data to write
   wire [1:0]           debug_wstrb;         // Which bytes in the 32-bits to write
   wire                 debug_ready;         // Next 32-bit value is ready
   wire                 debug_ready_ack;     // Next 32-bit value is ready
   wire                 debug_valid;         // Indicates a valid request 
   wire [3:0]           debug_xfer_len;      // Number of 32-bit words to transfer
   wire [1:0]           debug_ce_ctrl;
   wire [7:0]           cmd_quad_write;
   wire                 custom_spi_cmd;
   wire [7:0]           dbg_cmd_quad_write;
   wire                 dbg_custom_spi_cmd;
   wire [3:0]           plus_guard_time;
                        
   // ==========================================================================
   // QSPI Arbiter MC14500 instruction bus signals
   // ==========================================================================
   wire [23:0]          ttlc1_addr;          // 8Mx32
   wire [15:0]          ttlc1_rdata;         // Read data
   wire [15:0]          ttlc1_wdata;         // Data to write
   wire [1:0]           ttlc1_wstrb;         // Which bytes in the 32-bits to write
   wire                 ttlc1_ready;         // Next 32-bit value is ready
   wire                 ttlc1_ready_ack;     // Next 32-bit value is ready
   wire                 ttlc1_xfer_done;     // Total xfer_len transfer is done
   wire                 ttlc1_valid;         // Indicates a valid request 
   wire [3:0]           ttlc1_xfer_len;      // Number of 32-bit words to transfer
   wire [1:0]           ttlc1_ce_ctrl;
   wire [15:0]          ttlc1_base_addr;
                        
   // ==========================================================================
   // QSPI Arbiter MC14500 "address stack" bus signals
   // ==========================================================================
   wire [23:0]          ttlc2_addr;          // 8Mx32
   wire [15:0]          ttlc2_rdata;         // Read data
   wire [15:0]          ttlc2_wdata;         // Data to write
   wire [1:0]           ttlc2_wstrb;         // Which bytes in the 32-bits to write
   wire                 ttlc2_ready;         // Next 32-bit value is ready
   wire                 ttlc2_ready_ack;     // Next 32-bit value is ready
   wire                 ttlc2_xfer_done;     // Total xfer_len transfer is done
   wire                 ttlc2_valid;         // Indicates a valid request 
   wire [3:0]           ttlc2_xfer_len;      // Number of 32-bit words to transfer
   wire [1:0]           ttlc2_ce_ctrl;
   wire [15:0]          ttlc2_base_addr;
                        
   // ==========================================================================
   // QSPI module control signals
   // ==========================================================================
   wire [23:0]          addr;                // 8Mx32
   wire [15:0]          rdata;               // Read data
   wire [15:0]          wdata;               // Data to write
   wire [1:0]           wstrb;               // Which bytes in the 32-bits to write
   wire                 ready;               // Next 32-bit value is ready
   wire                 ready_ack;           // Next 32-bit write value is ready
   wire                 xfer_done;           // Total xfer_len transfer is done
   wire                 valid;               // Indicates a valid request 
   wire [3:0]           xfer_len;            // Number of 32-bit words to transfer

   // ==========================================================================
   // Chip select controls
   // ==========================================================================
   wire [1:0]           ce_ctrl;
   wire [1:0]           addr_16b;
   wire [1:0]           is_flash;
   wire [1:0]           quad_mode;
   wire [7:0]           dummy_read_cycles;
   wire [3:0]           spi_clk_div;
   wire [6:0]           spi_ce_delay;
   wire [1:0]           spi_mode;

   // ==========================================================================
   // The QSPI I/O signals
   // ==========================================================================
   wire                 sclk;
   wire                 sio0_si_mosi_i;
   wire                 sio1_so_miso_i;
   wire                 sio2_i;
   wire                 sio3_i;
   wire                 sio0_si_mosi_o;
   wire                 sio1_so_miso_o;
   wire                 sio2_o;
   wire                 sio3_o;
   wire [3:0]           sio_oe;
   wire [1:0]           ce;
                             
   // ==========================================================================
   // MC14500 interface signals
   // ==========================================================================
   wire                 mc14500_run;
   reg  [11:0]          mc14500_pc;
   reg  [12:0]          mc14500_stack[3:0];
   wire                 DATA;
   wire                 WRITE;
   wire                 DATA_OUT;
   wire                 RR;
   wire                 JMP;
   wire                 RTN;
   wire                 FLAG_O;
   wire                 FLAG_F;

   // ==========================================================================
   // MC14500 I/O signals
   // ==========================================================================
   wire [11:0]          address;       // 12-bit address bus
   wire                 mem_write;     // Memory write enable
   wire                 data_in;       // Data input for writes
   wire                 data_out;      // Data output pin, continuously assigned
   wire                 rr_value;      // RR output from MC14500B
   wire [63:0]          input_pins;    // External input pins
   reg  [63:1]          output_pins;   // Driven from internal registers, renumbered

   // The shift register I/O interface
   wire                 ttlc_io_latch;
   wire                 ttlc_io_shiftclk;
   wire                 ttlc_io_start;
   wire [3:0]           ttlc_out_data;
   wire [3:0]           ttlc_in_data;
   wire [1:0]           clk_div;             // Clock division factor control (00: /2, 01: /4, 10: /8, 11: /16)
   wire [1:0]           input_depth;
   wire [1:0]           output_depth;
   wire                 io_complete;

   // ==========================================================================
   // Processor Instruction RAM bus
   // ==========================================================================
   wire   [11:0]        ttlc_i_addr;
   wire   [15:0]        ttlc_inst;
   wire                 ttlc_i_ready;
   wire                 ttlc_i_fetch;

   // ==========================================================================
   // CACHE control signals
   // ==========================================================================
   wire                 stack_cache_flush;
   wire                 stack_cache_flush_ack;
   wire                 stack_cache_invalidate;
   wire                 stack_cache_invalidate_ack;
   wire                 inst_cache_invalidate;
   wire                 inst_cache_invalidate_ack;

   // ==========================================================================
   // Synchronous release async reset
   // ==========================================================================
   always @(posedge clk or negedge rst_n)
   begin
      if (~rst_n)
      begin
         rst_n_r <= 3'h0;
         rst_async_n_r <= 3'h0;
      end
      else
      begin
         rst_n_r <= {rst_n_r[1:0], 1'b1};
         rst_async_n_r <= {rst_async_n_r[1:0], 1'b1};
      end
   end

   // ==========================================================================
   // Implement the MC14500 PC
   // ==========================================================================
   always @(posedge clk)
   begin
      if (~rst_n)
      begin
         mc14500_pc <= 12'h0;
         mc14500_stack[0] <= 13'h0;
         mc14500_stack[1] <= 13'h0;
         mc14500_stack[2] <= 13'h0;
         mc14500_stack[3] <= 13'h0;
      end
      else
      begin
         // Only update if we are running
         if (mc14500_run)
         begin
            // The FLAG_F signal resets the PC
            if (FLAG_F)
               mc14500_pc <= 12'h0;
            else if (JMP)
            begin
               // Save the PC from the instruction
               mc14500_pc <= ttlc_inst[15:4];

               // Push the current mc14500_pc somewhere
               mc14500_stack[0] <= {1'b1, mc14500_pc};
               mc14500_stack[1] <= mc14500_stack[0];
               mc14500_stack[2] <= mc14500_stack[1];
               mc14500_stack[3] <= mc14500_stack[2];

               // TODO: Test if stack[3] 'valid' bit is 1.  If it is,
               //       then we need to implement a "deep" stack by
               //       pushing to QSPI and restoring later.
            end
            else if (RTN)
            begin
               // Pop mc14500_pc from the "stack"
               mc14500_pc       <= mc14500_stack[0][11:0];
               mc14500_stack[0] <= mc14500_stack[1];
               mc14500_stack[1] <= mc14500_stack[2];
               mc14500_stack[2] <= mc14500_stack[3];

               // TODO: Test if QSPI contains stack items. If it does
               //       then we need to restore from QSPI.
            end
         end
      end
   end

   // ==========================================================================
   // Instantiate the MC14500B core
   // ==========================================================================
   mc14500b i_mc14500b
   (
      .clk                       ( clk                       ),
      .RST                       ( !rst_n_r[2]               ),
      .DATA                      ( DATA                      ),
      .I0                        ( ttlc_inst[0]              ),
      .I1                        ( ttlc_inst[1]              ),
      .I2                        ( ttlc_inst[2]              ),
      .I3                        ( ttlc_inst[3]              ),
      .run                       ( mc14500_run               ),
      .WRITE                     ( WRITE                     ),
      .DATA_OUT                  ( DATA_OUT                  ),
      .RR                        ( RR                        ),
      .JMP                       ( JMP                       ),
      .RTN                       ( RTN                       ),
      .FLAG_O                    ( FLAG_O                    ),
      .FLAG_F                    ( FLAG_F                    )
   );

   // ==========================================================================
   // Instantiate the INST CACHE controller
   // ==========================================================================
   ttlc_inst_cache i_ttlc_inst_cache
   (
      .clk                       ( clk                       ),
      .rst_n                     ( rst_n_r[2]                ),
                                                             
      // Instruction bus                                     
      .ttlc_i_addr               ( ttlc_i_addr               ),
      .ttlc_inst                 ( ttlc_inst                 ),
      .ttlc_inst_i               ( 16'h0                     ),
      .ttlc_inst_we              ( 1'b0                      ),
      .ttlc_i_fetch              ( ttlc_i_fetch              ),
      .ttlc_i_ready              ( ttlc_i_ready              ),
                                                             
      // Interface to the QSPI controller 
      .qspi_rdata                ( ttlc1_rdata               ),
      .qspi_wdata                ( ttlc1_wdata               ),
      .qspi_wstrb                ( ttlc1_wstrb               ),
      .qspi_ready                ( ttlc1_ready               ),
      .qspi_ready_ack            ( ttlc1_ready_ack           ),
      .qspi_xfer_done            ( ttlc1_xfer_done           ),
      .qspi_valid                ( ttlc1_valid               ),
      .qspi_xfer_len             ( ttlc1_xfer_len            ),

      .inst_cache_invalidate     ( inst_cache_invalidate     ),
      .inst_cache_invalidate_ack ( inst_cache_invalidate_ack )
   );

   assign ttlc_i_fetch = 1'b1;
   assign ttlc_i_addr  = mc14500_pc;
   assign mc14500_run  = ttlc_i_ready && io_complete;

   // ==========================================================================
   // Instantiate the QSPI controller / arbiter
   // ==========================================================================
   ttlc_qspi_controller i_ttlc_qspi_controller
   (
      .clk                       ( clk                       ),
      .rst_n                     ( rst_n_r[2]                ),

      // Interface for debug
      .debug_addr                ( debug_addr                ), // 8Mx32
      .debug_rdata               ( debug_rdata               ), // Read data
      .debug_wdata               ( debug_wdata               ), // Data to write
      .debug_wstrb               ( debug_wstrb               ), // Which bytes in the 32-bits to write
      .debug_ready               ( debug_ready               ), // Next 32-bit value is ready
      .debug_ready_ack           ( debug_ready_ack           ), // Indicates a valid request
      .debug_valid               ( debug_valid               ), // Indicates a valid request
      .debug_xfer_len            ( debug_xfer_len            ), // Number of 32-bit words to transfer
      .debug_ce_ctrl             ( debug_ce_ctrl             ),
      .debug_custom_spi_cmd      ( dbg_custom_spi_cmd        ),
      .debug_cmd_quad_write      ( dbg_cmd_quad_write        ),

      // Interface for Lisa core instruction bus
      .ttlc1_addr                ( ttlc1_addr                ), // 8Mx32
      .ttlc1_rdata               ( ttlc1_rdata               ), // Read data
      .ttlc1_wdata               ( ttlc1_wdata               ), // Data to write
      .ttlc1_wstrb               ( ttlc1_wstrb               ), // Which bytes in the 32-bits to write
      .ttlc1_ready               ( ttlc1_ready               ), // Next 32-bit value is ready
      .ttlc1_ready_ack           ( ttlc1_ready_ack           ), // Next 32-bit value is ready
      .ttlc1_xfer_done           ( ttlc1_xfer_done           ), // Total xfer_len transfer is done
      .ttlc1_valid               ( ttlc1_valid               ), // Indicates a valid request
      .ttlc1_xfer_len            ( ttlc1_xfer_len            ), // Number of 32-bit words to transfer
      .ttlc1_ce_ctrl             ( ttlc1_ce_ctrl             ),

      // Interface for Lisa core data bus
      .ttlc2_addr                ( ttlc2_addr                ), // 8Mx32
      .ttlc2_rdata               ( ttlc2_rdata               ), // Read data
      .ttlc2_wdata               ( ttlc2_wdata               ), // Data to write
      .ttlc2_wstrb               ( ttlc2_wstrb               ), // Which bytes in the 32-bits to write
      .ttlc2_ready               ( ttlc2_ready               ), // Next 32-bit value is ready
      .ttlc2_ready_ack           ( ttlc2_ready_ack           ), // Next 32-bit value is ready
      .ttlc2_xfer_done           ( ttlc2_xfer_done           ), // Total xfer_len transfer is done
      .ttlc2_valid               ( ttlc2_valid               ), // Indicates a valid request
      .ttlc2_xfer_len            ( ttlc2_xfer_len            ), // Number of 32-bit words to transfer
      .ttlc2_ce_ctrl             ( ttlc2_ce_ctrl             ),

      // Interface to the qqspi controller
      .addr                      ( addr                      ), // 8Mx32
      .rdata                     ( rdata                     ), // Read data
      .wdata                     ( wdata                     ), // Data to write
      .wstrb                     ( wstrb                     ), // Which bytes in the 32-bits to write
      .ready                     ( ready                     ), // Next 32-bit value is ready
      .ready_ack                 ( ready_ack                 ), // Next 32-bit value is ready
      .xfer_done                 ( xfer_done                 ), // Total xfer_len transfer is done
      .valid                     ( valid                     ), // Indicates a valid request
      .xfer_len                  ( xfer_len                  ), // Number of 32-bit words to transfer
      .ce_ctrl                   ( ce_ctrl                   ),
      .custom_spi_cmd            ( custom_spi_cmd            ),
      .cmd_quad_write            ( cmd_quad_write            )
   );

   assign ttlc2_addr = 24'h0;          // 8Mx32
   assign ttlc2_wdata = 16'h0;         // Data to write
   assign ttlc2_wstrb = 2'h0;         // Which bytes in the 32-bits to write
   assign ttlc2_ready_ack = 1'b0;     // Next 32-bit value is ready
   assign ttlc2_valid = 1'b0;         // Indicates a valid request 
   assign ttlc2_xfer_len = 4'h0;      // Number of 32-bit words to transfer

   // ==========================================================================
   // Instantiate the QQSPI controller
   // ==========================================================================
   ttlc_qqspi i_ttlc_qqspi
   (
      .clk                       ( clk                       ),
      .rst_n                     ( rst_n_r[2]                ),
     
      // The control interface
      .addr                      ( addr                      ), // 8Mx32
      .rdata                     ( rdata                     ), // Read data
      .wdata                     ( wdata                     ), // Data to write
      .wstrb                     ( wstrb                     ), // Which bytes in the 32-bits to write
      .ready                     ( ready                     ), // Next 32-bit value is ready
      .ready_ack                 ( ready_ack                 ), // Next 32-bit value is ready
      .xfer_done                 ( xfer_done                 ), // Total xfer_len transfer is done
      .valid                     ( valid                     ), // Indicates a valid request
      .xfer_len                  ( xfer_len                  ), // Number of 32-bit words to transfer
     
      // Per chip-select controls
      .ce_ctrl                   ( ce_ctrl                   ),
      .addr_16b                  ( addr_16b                  ),
      .is_flash                  ( is_flash                  ),
      .quad_mode                 ( quad_mode                 ),
      .spi_clk_div               ( spi_clk_div               ),
      .spi_ce_delay              ( spi_ce_delay              ),
      .spi_mode                  ( spi_mode                  ),
     
      // The QSPI Pin interface
      .sclk                      ( sclk                      ),
      .sio0_si_mosi_i            ( sio0_si_mosi_i            ),
      .sio1_so_miso_i            ( sio1_so_miso_i            ),
      .sio2_i                    ( sio2_i                    ),
      .sio3_i                    ( sio3_i                    ),
      .sio0_si_mosi_o            ( sio0_si_mosi_o            ),
      .sio1_so_miso_o            ( sio1_so_miso_o            ),
      .sio2_o                    ( sio2_o                    ),
      .sio3_o                    ( sio3_o                    ),
      .sio_oe                    ( sio_oe                    ),
      .ce                        ( ce                        ),
      .dummy_read_cycles         ( dummy_read_cycles         ),
      .custom_spi_cmd            ( custom_spi_cmd            ),
      .cmd_quad_write            ( cmd_quad_write            )
   );

   // ==========================================================================
   // Instantiate the debug controller
   // ==========================================================================
   ttlc_debug_ctrl i_ttlc_debug_ctrl
   (
      .clk                       ( clk                       ),
      .rst_n                     ( rst_n_r[2]                ),
      .rst_async_n               ( rst_async_n_r[2]          ),
                                                             
      // UART signals                                        
      .debug_rx                  ( debug_rx                  ),
      .debug_tx                  ( debug_tx                  ),

      // Processor debug interface
      .debug_a                   ( dbg_a                     ),
      .debug_dout                ( dbg_di                    ),
      .debug_din                 ( dbg_do                    ),
      .debug_wr                  ( dbg_we                    ),
      .debug_rd                  ( dbg_rd                    ),
      .debug_reset               ( dbg_reset                 ),
      .debug_ready               ( dbg_ready                 ),
      .debug_halted              ( dbg_halted                ),
                                                
      // Baud rate manual set control
      .brg_wr                    ( brg_wr                    ),
      .brg_div                   ( brg_div                   ),
      .baud_set                  ( baud_set                  ),
      .baud_div                  ( baud_div                  ),
      .baud_ref                  ( baud_ref                  ),

      // Signals to share UART with Lisa core
      .plus_guard_time           ( plus_guard_time           ),
      .host_tx_d                 ( ttlc_tx_d                 ),
      .host_tx_wr                ( ttlc_tx_wr                ),
      .host_rx_rd                ( ttlc_rx_rd                ),
      .host_rx_d                 ( ttlc_rx_d                 ),
      .host_rx_data_avail        ( ttlc_rx_data_avail        ),
      .host_tx_buf_empty         ( ttlc_tx_buf_empty         )
   );

   assign ttlc_tx_d = 8'h0;
   assign ttlc_tx_wr = 1'b0;
   assign ttlc_rx_rd = 1'b0;

   // ==========================================================================
   // Instantiate the debug registers
   // ==========================================================================
   ttlc_debug_regs i_ttlc_debug_regs
   (
      // Timing and reset inputs
      .clk                        ( clk                        ), // System clock
      .rst_n                      ( rst_n_r[2]                 ), // Active low reset
                                                               
      // The Debug ctrl interface                              
      .dbg_a                      ( dbg_a                      ),
      .dbg_di                     ( dbg_di                     ),
      .dbg_do                     ( dbg_do_regs                ),
      .dbg_we                     ( dbg_we                     ),
      .dbg_rd                     ( dbg_rd                     ),
      .dbg_ready                  ( dbg_ready_regs             ),

      // The Debug ctrl interface
      .debug_addr                 ( debug_addr                 ), // 8Mx32
      .debug_rdata                ( debug_rdata                ), // Read data
      .debug_wdata                ( debug_wdata                ), // Data to write
      .debug_wstrb                ( debug_wstrb                ), // Which bytes in the 32-bits to write
      .debug_ready                ( debug_ready                ), // Next 32-bit value is ready
      .debug_valid                ( debug_valid                ), // Indicates a valid request
      .debug_xfer_len             ( debug_xfer_len             ), // Number of 16-bit words to transfer
      .debug_ce_ctrl              ( debug_ce_ctrl              ),
                                                               
      // Lisa core QSPI CE and base addresses                 
      .ttlc1_ce_ctrl              ( ttlc1_ce_ctrl              ),
      .ttlc1_base_addr            ( ttlc1_base_addr            ),
      .ttlc2_ce_ctrl              ( ttlc2_ce_ctrl              ),
      .ttlc2_base_addr            ( ttlc2_base_addr            ),
                                                               
      // QSPI Chip Enable options                              
      .addr_16b                   ( addr_16b                   ),
      .is_flash                   ( is_flash                   ),
      .quad_mode                  ( quad_mode                  ),
      .dummy_read_cycles          ( dummy_read_cycles          ),
                                                               
      .custom_spi_cmd             ( dbg_custom_spi_cmd         ),
      .cmd_quad_write             ( dbg_cmd_quad_write         ),
      .plus_guard_time            ( plus_guard_time            ),
      .spi_clk_div                ( spi_clk_div                ),
      .spi_ce_delay               ( spi_ce_delay               ),
      .spi_mode                   ( spi_mode                   ),
                                                               
      // I/O Mux Bits                                          
      .output_mux_bits            ( output_mux_bits            ),
      .io_mux_bits                ( io_mux_bits                ),
                                                               
      .stack_cache_flush          ( stack_cache_flush          ),
      .stack_cache_flush_ack      ( stack_cache_flush_ack      ),
      .stack_cache_invalidate     ( stack_cache_invalidate     ),
      .stack_cache_invalidate_ack ( stack_cache_invalidate_ack ),
      .inst_cache_invalidate      ( inst_cache_invalidate      ),
      .inst_cache_invalidate_ack  ( inst_cache_invalidate_ack  ),

      .clk_div                    ( clk_div                    ),             // Clock division factor control ( 00: /2, 01: /4, 10: /8, 11: /16 )
      .input_depth                ( input_depth                ),
      .output_depth               ( output_depth               )
   );

   //assign dbg_do         = dbg_do_ttlc | dbg_do_regs;
   assign dbg_do         = dbg_do_regs;
   //assign dbg_ready      = dbg_ready_ttlc | dbg_ready_regs;
   assign dbg_ready      = dbg_ready_regs;
   assign dbg_halted     = 1'b0;
   assign ttlc1_addr     = {ttlc1_base_addr, 8'h0} | {11'h0, mc14500_pc, 1'b0};
   assign baud_div       = ui_in[6:0];
   assign baud_set       = ui_in[7];
   assign debug_ready_ack= 1'b1;
   assign stack_cache_flush_ack = 1'b1;
   assign stack_cache_invalidate_ack = 1'b1;

   always @(posedge clk or negedge rst_async_n_r[2])
   begin
      if (~rst_async_n_r[2])
      begin
         rx1_r1 <= 1'b0;
         rx2_r1 <= 1'b0;
         rx3_r1 <= 1'b0;
         rx1_r2 <= 1'b0;
         rx2_r2 <= 1'b0;
         rx3_r2 <= 1'b0;
      end
      else
      begin
         rx1_r1 <= ui_in[3];
         rx1_r2 <= rx1_r1;
         rx2_r1 <= uio_in[6];
         rx2_r2 <= rx2_r1;
         rx3_r1 <= uio_in[4];
         rx3_r2 <= rx3_r1;
      end
   end

   // ==========================================================================
   // Instantiate the autobaud detector
   // ==========================================================================
   uart_autobaud i_uart_autobaud
   (
      // Timing and reset inputs
      .clk                       ( clk                       ), // System clock
      .rst_n                     ( rst_async_n_r[2]          ), // Active low reset
      .disabled                  ( ui_in[7]                  ), // Disabled if set externally
      .rx1                       ( rx1_r2                    ), // Input from the UART
      .rx2                       ( rx2_r2                    ), // Input from the UART
      .rx3                       ( rx3_r2                    ), // Input from the UART
      .wr                        ( brg_wr                    ), // Write the baud rate
      .div                       ( brg_div                   ), // The divisor
      .rx_sel                    ( rx_sel                    )  // Selected RX input
   );

   // ==========================================================================
   // I/O for the MC14500B
   // ==========================================================================
   ttlc_io i_ttlc_io
   (
      .clk                       ( clk                       ), // Clock signal
      .rst                       ( !rst_n_r[2]               ), // Synchronous reset input
      .address                   ( address                   ), // 12-bit address bus
      .mem_write                 ( mem_write                 ), // Memory write enable
      .data_in                   ( data_in                   ), // Data input for writes
      .rr_value                  ( rr_value                  ), // RR output from MC14500B
      .input_pins                ( input_pins                ), // External input pins
      .output_pins               ( output_pins               ), // Driven from internal registers, renumbered
      .data_out                  ( data_out                  )  // Data output pin, continuously assigned
   );

   assign rr_value  = RR;
   assign mem_write = WRITE;
   assign data_in   = DATA_OUT;
   assign DATA      = data_out;
   assign address   = ttlc_inst[15:4];

   // ==========================================================================
   // Instantiate the I/O shift register management module
   // ==========================================================================
   shift_reg_io i_shift_reg_io
   (
      .clk                       ( clk                       ), // System clock
      .rst_n                     ( rst_n_r[2]                ), // System reset
      .data_in                   ( ttlc_in_data              ), // Serial data inputs
      .output_buffer             ( output_pins               ), // Input to the module, drives the serial output
      .clk_div                   ( clk_div                   ), // Clock division factor control                              ( 00: /2, 01: /4, 10: /8, 11: /16 )
      .start                     ( ttlc_io_start             ), // Start the I/O transfer
      .input_depth               ( input_depth               ),
      .output_depth              ( output_depth              ),
      .complete                  ( io_complete               ), // Indicates I/O transfer complete
      .data_out                  ( ttlc_out_data             ), // Serial data outputs
      .latch                     ( ttlc_io_latch             ), // Latch signal for external register control
      .shift_clk                 ( ttlc_io_shiftclk          ), // Shift clock output for external shift registers
      .input_buffer              ( input_pins                )  // Output from the module, captures the serial input
   );

   assign ttlc_io_start = FLAG_O | FLAG_F;

   // ==========================================================================
   // Instantiate the Lisa I/O Mux module
   // ==========================================================================
   ttlc_io_mux i_ttlc_io_mux
   (
      .clk                       ( clk                       ),
      .rst_n                     ( rst_n_r[2]                ),
      .ena                       ( ena                       ),

      // Chip top I/O signals
      .ui_in                     ( ui_in                     ),
      .uo_out                    ( uo_out                    ),
      .uio_in                    ( uio_in                    ),
      .uio_out                   ( uio_out                   ),
      .uio_oe                    ( uio_oe                    ),

      // I/O mux controls
      .rx_sel                    ( rx_sel                    ),
      .output_mux_bits           ( output_mux_bits           ),
      .io_mux_bits               ( io_mux_bits               ),

      // Debug UART signals
      .rx1                       ( rx1_r2                    ), // Input from the UART
      .rx2                       ( rx2_r2                    ), // Input from the UART
      .rx3                       ( rx3_r2                    ), // Input from the UART

      // UART2 signals
`ifdef WANT_UART2
      .uart2_rx                  ( uart2_rx                  ),
      .uart2_tx                  ( uart2_tx                  ),
`endif

      // QSPI I/O signals
      .sclk                      ( sclk                      ),
      .ce                        ( ce                        ),
      .sio0_si_mosi_i            ( sio0_si_mosi_i            ),
      .sio1_so_miso_i            ( sio1_so_miso_i            ),
      .sio2_i                    ( sio2_i                    ),
      .sio3_i                    ( sio3_i                    ),
      .sio0_si_mosi_o            ( sio0_si_mosi_o            ),
      .sio1_so_miso_o            ( sio1_so_miso_o            ),
      .sio2_o                    ( sio2_o                    ),
      .sio3_o                    ( sio3_o                    ),
      .sio_oe                    ( sio_oe                    ),

      // Lisa parallel port signals
      .ttlc_io_latch             ( ttlc_io_latch             ),
      .ttlc_io_shiftclk          ( ttlc_io_shiftclk          ),
      .ttlc_out_data             ( ttlc_out_data             ),
      .ttlc_in_data              ( ttlc_in_data              ),

      .baud_ref                  ( baud_ref                  ),
      .debug_tx                  ( debug_tx                  ),
      .debug_rx                  ( debug_rx                  )
   );

endmodule // tt_um_ken_ttlc

