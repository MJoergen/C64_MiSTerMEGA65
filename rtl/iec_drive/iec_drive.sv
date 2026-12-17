//-------------------------------------------------------------------------------
//
// C1541/C1581 selector
// (C) 2021 Alexey Melnikov
//
// MEGA65 changes by sy2002 and MJoergen in 2021 - 2026: D81 images, custom DOS ROMs, the power
// LED of the 1581, and physical mode (the internal floppy drive of the MEGA65 as a 1581)
//
//-------------------------------------------------------------------------------
 
module iec_drive #(parameter PARPORT=1,DUALROM=1,DRIVES=2)
(
	//clk ports
	input         clk,
	input   [N:0] reset,
	input         ce,

	input         pause,

	input   [N:0] img_mounted,
	input         img_readonly,
	input  [31:0] img_size,
	
	// 00 - 1541 emulated GCR(D64)
	// 01 - 1541 real GCR mode (G64,D64)
	// 10 - 1581 (D81)
	input   [1:0] img_type,

	// MEGA65: physical mode, one bit per drive (MJoergen/C64MEGA65#90). A set bit runs the 1581
	// engine of the drive without an image, holds its 1541 engine in reset and masks its sd_rd and
	// sd_wr. There is one mechanism, so at most one bit may be set (main.vhd takes care of that).
	input   [N:0] physical_mode,

	output  [N:0] led,

	// MEGA65: the power LED of the 1581 engines (CIA PA5), one bit per drive, 0 for a 1541
	// (MJoergen/C64MEGA65#257). The 1581 DOS blinks it every 100 ms while an error is pending
	// (ROM $CE11) and leaves it as it is afterwards, so only the blinking means something.
	// The caller detects it. "led" is the activity LED.
	output  [N:0] pwr_led,

	input         iec_atn_i,
	input         iec_data_i,
	input         iec_clk_i,
	output        iec_data_o,
	output        iec_clk_o,

	// parallel bus
	input   [7:0] par_data_i,
	input         par_stb_i,
	output  [7:0] par_data_o,
	output        par_stb_o,

	//clk_sys ports
	input         clk_sys,

	output reg [31:0] sd_lba[NDR],
	output reg  [5:0] sd_blk_cnt[NDR],
	output reg  [N:0] sd_rd,
	output reg  [N:0] sd_wr,
	input   [N:0] sd_ack,
	input  [13:0] sd_buff_addr,
	input   [7:0] sd_buff_dout,
	output reg [7:0] sd_buff_din[NDR],
	input         sd_buff_wr,

	input  [15:0] rom_addr_i,
	input   [7:0] rom_data_i,
	output  [7:0] rom_data_o,
	input         rom_wr_i,
	input         rom_std_i,

	// ---------------------------------------------------------------------
	// MEGA65: physical mode, the signals between the 1581 whose physical_mode
	// bit is set (c1581_multi.sv selects it) and physical_1581_controller.vhd
	// in main.vhd. fdc1772.v explains them.
	// ---------------------------------------------------------------------
	// to the controller
	output        phys_active,
	output        phys_cia_motor_on,
	output        phys_cia_side,
	output        phys_step_req_tgl,
	output        phys_step_outward,
	output        phys_rd_req_tgl,
	output  [2:0] phys_rd_op,
	output  [7:0] phys_rd_track,
	output        phys_rd_side,
	output  [7:0] phys_rd_sector,
	output        phys_rd_cancel_tgl,
	output  [1:0] phys_rd_seq,       // sequence tag of the request
	output        phys_byte_ovf,
	output        phys_byte_rd_en,

	// from the controller
	input         phys_step_ack_tgl,
	input         phys_rd_done_tgl,
	input   [1:0] phys_rd_done_seq,  // tag of the request that the done belongs to
	input   [4:0] phys_rd_result,
	input         phys_rd_crc_err,
	input         phys_rd_rnf,
	input         phys_rd_deleted,
	input   [7:0] phys_rd_c,
	input   [7:0] phys_rd_h,
	input   [7:0] phys_rd_r,
	input   [7:0] phys_rd_n,
	input   [7:0] phys_byte_data,
	input         phys_byte_empty,
	input         phys_media_ready,
	input         phys_index,
	input         phys_track0,
	input         phys_wprot,
	input         phys_change,
	input         phys_motor_on,
	input         phys_head_settled,

	// MEGA65: write path (MJoergen/C64MEGA65#244). A write is a request on phys_rd_req_tgl with
	// phys_rd_op 100 or 101. phys_wr_byte_* and phys_wr_fifo_full/level are the write side of the
	// write FIFO on clk; feed, lost and busy are 50 MHz levels that fdc1772.v synchronizes.
	output        phys_wr_deleted,   // with the request: data mark F8
	output        phys_wr_precomp,   // with the request: precompensation on
	output        phys_wr_byte_wr,   // write-FIFO push strobe (one clk)
	output  [7:0] phys_wr_byte_data,
	input         phys_wr_fifo_full,
	input   [2:0] phys_wr_fifo_level,
	input         phys_wr_feed,
	input         phys_wr_lost,
	input         phys_wr_busy,

	// events for the diagnostic device. main.vhd synchronizes the toggles; pres_cnt is
	// stable from the fin toggle on and is taken without a synchronizer.
	output        phys_dbg_lost_tgl,
	output        phys_dbg_drain_tgl,
	output        phys_dbg_staledone_tgl,
	output        phys_dbg_busycmd_tgl,
	output        phys_dbg_fin_tgl,
	output [10:0] phys_dbg_pres_cnt,
	output        phys_dbg_wr_fin_tgl,   // a physical write finished
	output        phys_dbg_wr_wp_tgl,    // a write was refused, the disk is protected
	output        phys_dbg_wr_drop_tgl   // a write to the data register was dropped
);

localparam NDR = (DRIVES < 1) ? 1 : (DRIVES > 4) ? 4 : DRIVES;
localparam N   = NDR - 1;

// MEGA65: physical mode, one bit per drive (see the port)
wire [N:0] phys_mode_vec = physical_mode;

reg [N:0] dtype[2];
wire        c1541_iec_data, c1541_iec_clk, c1541_stb_o;
wire  [7:0] c1541_par_o;
wire  [N:0] c1541_led;
wire  [7:0] c1541_sd_buff_dout[NDR];
wire [31:0] c1541_sd_lba[NDR];
wire  [N:0] c1541_sd_rd, c1541_sd_wr;
wire  [5:0] c1541_sd_blk_cnt[NDR];

wire        c1581_iec_data, c1581_iec_clk, c1581_stb_o;
wire  [7:0] c1581_par_o;
wire  [N:0] c1581_led;
wire  [7:0] c1581_sd_buff_dout[NDR];
wire [31:0] c1581_sd_lba[NDR];
wire  [N:0] c1581_sd_rd, c1581_sd_wr;

// MEGA65: dtype is latched on clk, not on clk_sys as in MiSTer: in our port img_mounted, img_size
// and img_type come from vdrives.vhd in the core clock domain. dtype changes only with a mount or an
// unmount, so it is a safe select for the sd_* mux on clk_sys.
// An unmount (img_size = 0) makes the drive a 1541 again, the power-on value. Otherwise, with "Disk
// Image: Always", a drive that once had a D81 would stay an empty 1581, and a program that uploads
// code into a 1541 would not find one (MJoergen/C64MEGA65#88). The latch is level sensitive: the
// strobe lasts many cycles, and in its last cycle img_size and img_type have settled.
always @(posedge clk) for(int i=0; i<NDR; i=i+1) if(img_mounted[i]) {dtype[1][i],dtype[0][i]} <= (|img_size) ? img_type : 2'b00;

assign led          = c1581_led      | c1541_led;     // MEGA65: the 1581 engine is used
assign iec_data_o   = c1581_iec_data & c1541_iec_data;
assign iec_clk_o    = c1581_iec_clk  & c1541_iec_clk;
assign par_stb_o    = c1581_stb_o    & c1541_stb_o;
assign par_data_o   = c1581_par_o    & c1541_par_o;

// MEGA65: QNICE can read the custom DOS ROMs back: the 1541 ROM with rom_addr_i[15] = 0, the 1581
// ROM with 1. The ROMs answer on the falling edge of clk_sys, so the select is taken on that edge.
wire [7:0] c1541_rom_data_o, c1581_rom_data_o;
reg        rom_sel_d;
always @(negedge clk_sys) rom_sel_d <= rom_addr_i[15];
assign rom_data_o = rom_sel_d ? c1581_rom_data_o : c1541_rom_data_o;

always_comb for(int i=0; i<NDR; i=i+1) begin
	sd_buff_din[i] = (dtype[1][i] ? c1581_sd_buff_dout[i] : c1541_sd_buff_dout[i] );
	sd_lba[i]      = (dtype[1][i] ? c1581_sd_lba[i] << 1  : c1541_sd_lba[i]       );
	// MEGA65: in physical mode the drive has no image: mask sd_rd and sd_wr (vdrives.vhd acts
	// only on them)
	sd_rd[i]       = phys_mode_vec[i] ? 1'b0 : (dtype[1][i] ? c1581_sd_rd[i] : c1541_sd_rd[i]);
	sd_wr[i]       = phys_mode_vec[i] ? 1'b0 : (dtype[1][i] ? c1581_sd_wr[i] : c1541_sd_wr[i]);
	sd_blk_cnt[i]  = (dtype[1][i] ? 6'd1                  : c1541_sd_blk_cnt[i]   );
end

c1541_multi #(.PARPORT(PARPORT), .DUALROM(DUALROM), .DRIVES(DRIVES)) c1541
(
	.clk(clk),
	// MEGA65: physical mode holds the 1541 engine in reset, too (one engine on the IEC bus)
	.reset(reset | dtype[1] | phys_mode_vec),
	.ce(ce),

	.gcr_mode(dtype[0]),

	.iec_atn_i (iec_atn_i),
	.iec_data_i(iec_data_i & c1581_iec_data),
	.iec_clk_i (iec_clk_i  & c1581_iec_clk),
	.iec_data_o(c1541_iec_data),
	.iec_clk_o (c1541_iec_clk),

	.led(c1541_led),

	.par_data_i(par_data_i),
	.par_stb_i(par_stb_i),
	.par_data_o(c1541_par_o),
	.par_stb_o(c1541_stb_o),

	.clk_sys(clk_sys),
	.pause(pause),

	.rom_addr_i(rom_addr_i[14:0]),
	.rom_data_i(rom_data_i),
	.rom_data_o(c1541_rom_data_o),
	.rom_wr_i(~rom_addr_i[15] & rom_wr_i),
	.rom_std_i(rom_std_i),

	.img_mounted(img_mounted),
	.img_size(img_size),
	.img_readonly(img_readonly),

	.sd_lba(c1541_sd_lba),
	.sd_blk_cnt(c1541_sd_blk_cnt),
	.sd_rd(c1541_sd_rd),
	.sd_wr(c1541_sd_wr),
	.sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(c1541_sd_buff_dout),
	.sd_buff_wr(sd_buff_wr)
);


// MEGA65: the 1581 engine runs only while the drive has a D81 or is in physical mode. Otherwise it
// is held in reset, so that only one engine drives the IEC bus (a drive in reset puts '1' on the
// AND-wired lines). Bit 15 of rom_addr_i selects the 1581 ROM. iec_fclk_o stays open: the C64 has
// no fast serial line.
c1581_multi #(.PARPORT(PARPORT), .DUALROM(DUALROM), .DRIVES(DRIVES)) c1581
(
	.clk(clk),
	// MEGA65: runs with a D81 or in physical mode
	.reset(reset | ~(dtype[1] | phys_mode_vec)),
	.ce(ce),

	.iec_atn_i (iec_atn_i),
	.iec_data_i(iec_data_i & c1541_iec_data),
	.iec_clk_i (iec_clk_i  & c1541_iec_clk),
	.iec_fclk_i (1),
	.iec_data_o(c1581_iec_data),
	.iec_clk_o (c1581_iec_clk),

	.act_led(c1581_led),
	.pwr_led(pwr_led),

	.par_data_i(par_data_i),
	.par_stb_i(par_stb_i),
	.par_data_o(c1581_par_o),
	.par_stb_o(c1581_stb_o),

	.clk_sys(clk_sys),
	.pause(pause),

	.rom_addr(rom_addr_i[14:0]),
	.rom_data(rom_data_i),
	.rom_data_o(c1581_rom_data_o),
	.rom_wr(rom_addr_i[15] & rom_wr_i),
	.rom_std(rom_std_i),

	.img_mounted(img_mounted),
	.img_size(img_size),
	.img_readonly(img_readonly),

	.sd_lba(c1581_sd_lba),
	.sd_rd(c1581_sd_rd),
	.sd_wr(c1581_sd_wr),
	.sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr[8:0]),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(c1581_sd_buff_dout),
	.sd_buff_wr(sd_buff_wr),

	// MEGA65: physical mode, c1581_multi.sv connects the drive whose bit is set
	.phys_mode(phys_mode_vec),
	.phys_active(phys_active),
	.phys_cia_motor_on(phys_cia_motor_on),
	.phys_cia_side(phys_cia_side),
	.phys_step_req_tgl(phys_step_req_tgl),
	.phys_step_outward(phys_step_outward),
	.phys_rd_req_tgl(phys_rd_req_tgl),
	.phys_rd_op(phys_rd_op),
	.phys_rd_track(phys_rd_track),
	.phys_rd_side(phys_rd_side),
	.phys_rd_sector(phys_rd_sector),
	.phys_rd_cancel_tgl(phys_rd_cancel_tgl),
	.phys_rd_seq(phys_rd_seq),
	.phys_byte_ovf(phys_byte_ovf),
	.phys_byte_rd_en(phys_byte_rd_en),
	.phys_step_ack_tgl(phys_step_ack_tgl),
	.phys_rd_done_tgl(phys_rd_done_tgl),
	.phys_rd_done_seq(phys_rd_done_seq),
	.phys_rd_result(phys_rd_result),
	.phys_rd_crc_err(phys_rd_crc_err),
	.phys_rd_rnf(phys_rd_rnf),
	.phys_rd_deleted(phys_rd_deleted),
	.phys_rd_c(phys_rd_c),
	.phys_rd_h(phys_rd_h),
	.phys_rd_r(phys_rd_r),
	.phys_rd_n(phys_rd_n),
	.phys_byte_data(phys_byte_data),
	.phys_byte_empty(phys_byte_empty),
	.phys_media_ready(phys_media_ready),
	.phys_index(phys_index),
	.phys_track0(phys_track0),
	.phys_wprot(phys_wprot),
	.phys_change(phys_change),
	.phys_motor_on(phys_motor_on),
	.phys_head_settled(phys_head_settled),
	.phys_wr_deleted(phys_wr_deleted),
	.phys_wr_precomp(phys_wr_precomp),
	.phys_wr_byte_wr(phys_wr_byte_wr),
	.phys_wr_byte_data(phys_wr_byte_data),
	.phys_wr_fifo_full(phys_wr_fifo_full),
	.phys_wr_fifo_level(phys_wr_fifo_level),
	.phys_wr_feed(phys_wr_feed),
	.phys_wr_lost(phys_wr_lost),
	.phys_wr_busy(phys_wr_busy),
	.phys_dbg_lost_tgl(phys_dbg_lost_tgl),
	.phys_dbg_drain_tgl(phys_dbg_drain_tgl),
	.phys_dbg_staledone_tgl(phys_dbg_staledone_tgl),
	.phys_dbg_busycmd_tgl(phys_dbg_busycmd_tgl),
	.phys_dbg_fin_tgl(phys_dbg_fin_tgl),
	.phys_dbg_pres_cnt(phys_dbg_pres_cnt),
	.phys_dbg_wr_fin_tgl(phys_dbg_wr_fin_tgl),
	.phys_dbg_wr_wp_tgl(phys_dbg_wr_wp_tgl),
	.phys_dbg_wr_drop_tgl(phys_dbg_wr_drop_tgl)
);
endmodule
