//
// fdc1772.v
//
// Copyright (c) 2015 Till Harbaum <till@harbaum.org>
//
// This source file is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published
// by the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This source file is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.
//

// TODO: 
// - 30ms settle time after step before data can be read
// - implement sector size 0
//
// Discovery by sy2002 in March 2022:
// Vivado needs interpret this as SystemVerilog even though it is "just" a ".v" file
//
// MEGA65 changes by sy2002 and MJoergen in 2021 - 2026, licensed under GPL v3. Most of them are
// marked with "MEGA65":
// * The SD card side (label3, port A of the sector FIFO) runs on clk_sys, the clock of vdrives.vhd.
// * Physical mode (phys_mode): the 1581 works with the internal floppy drive of the MEGA65 instead
//   of a disk image. Below the registers of the WD1772, physical_1581_controller.vhd of C64MEGA65
//   moves the head and reads and writes the sectors. With phys_mode = 0 this is the WD1772 of MiSTer.
// * Image mode: Write Sector, DRQ, LOST DATA and the start of a read follow the real chip
//   (MJoergen/C64MEGA65#248).
// Details: C64MEGA65 repo, doc/developers/the-1581-book.md, section "The interface between the WD1772
// model and the controller"

// MEGA65: the parameters moved into the header, because the port list uses W and iverilog does not
// accept the forward reference. No change of logic.
module fdc1772 #(
	parameter CLK_EN           = 16'd8000, // in kHz
	parameter FD_NUM           = 1,    // number of supported floppies (changed by sy2002; should be a generic?)
	parameter MODEL            = 2,    // 0 - wd1770, 1 - fd1771, 2 - wd1772, 3 = wd1773/fd1793
	parameter SECTOR_SIZE_CODE = 2'd3, // sec size 0=128, 1=256, 2=512, 3=1024
	parameter SECTOR_BASE      = 1'b0, // number of first sector on track (archie 0, dos 1)
	parameter EXT_MOTOR        = 1'b0, // != 0 if motor is controlled externally by floppy_motor
	parameter INVERT_HEAD_RA   = 1'b0, // != 0 - invert head in READ_ADDRESS reply
	parameter W                = FD_NUM - 1  // MSB of the per-drive vectors
) (
	input            clkcpu, // system cpu clock.
	input            clk_sys, // MEGA65: QNICE clock, for the SD card interface (vdrives.vhd)
	input            clk8m_en,

	// external set signals
	input      [W:0] floppy_drive,
	input            floppy_side,
	input            floppy_reset,
	output           floppy_step,
	input            floppy_motor,
	output           floppy_ready,
	output           fdc_busy,     // MEGA65: BUSY of the WD1772, for the drive LED

	// interrupts
	output reg       irq,
	output reg       drq, // data request

	input      [1:0] cpu_addr,
	input            cpu_sel,
	input            cpu_rw,
	input      [7:0] cpu_din,
	output reg [7:0] cpu_dout,

	// place any signals that need to be passed up to the top after here.
	input      [W:0] img_mounted, // signaling that new image has been mounted
	input      [W:0] img_wp,      // write protect
	input            img_ds,      // double-sided image (for BBC Micro only)
	input     [31:0] img_size,    // size of image in bytes
	output reg[31:0] sd_lba,
	output reg [W:0] sd_rd,
	output reg [W:0] sd_wr,
	input            sd_ack,
	input      [8:0] sd_buff_addr,
	input      [7:0] sd_dout,
	output     [7:0] sd_din,
	input            sd_dout_strobe,

	// ---------------------------------------------------------------------
	// MEGA65: physical mode, the internal floppy drive as a 1581
	// (MJoergen/C64MEGA65#90). The other side is physical_1581_controller.vhd
	// on the 50 MHz clock of QNICE. Events cross as toggles, the parameters of
	// a request are stable before its toggle. With phys_mode = 0 none of this
	// has an effect.
	// ---------------------------------------------------------------------
	input            phys_mode,         // 1 = this drive works with the internal floppy drive

	// to the controller (it synchronizes them)
	output           phys_active,       // enable of the controller: phys_mode and not in reset
	output           phys_cia_motor_on, // motor request (CIA PA2)
	output           phys_cia_side,     // side select (CIA PA0)
	output reg       phys_step_req_tgl, // one step (toggle)
	output reg       phys_step_outward, // 1 = step toward track 0
	output reg       phys_rd_req_tgl,   // request of an operation (toggle)
	output reg [2:0] phys_rd_op,        // RDOP_* (Read Sector, Read Address, verify) or WROP_* (writes)
	output reg [7:0] phys_rd_track,     // track register at request time
	output reg       phys_rd_side,      // current head/side
	output reg [7:0] phys_rd_sector,    // sector register at request time
	output reg       phys_rd_cancel_tgl,// Force Interrupt (toggle)
	output reg [1:0] phys_rd_seq,       // sequence tag, a new one for every request
	output           phys_byte_ovf,     // tied to 0 (see below)

	// from the controller (synchronized into clkcpu below)
	input            phys_step_ack_tgl, // step done (toggle)
	input            phys_rd_done_tgl,  // operation done (toggle)
	input      [1:0] phys_rd_done_seq,  // tag of the request that the done belongs to
	input      [4:0] phys_rd_result,    // RES_* code of physical_1581_pkg.vhd
	input            phys_rd_crc_err,   // data/id CRC error
	input            phys_rd_rnf,       // record-not-found / not-ready family
	input            phys_rd_deleted,   // deleted data mark seen
	input      [7:0] phys_rd_c,         // ID field C/H/R/N (C -> sector reg on Read Address)
	input      [7:0] phys_rd_h,
	input      [7:0] phys_rd_r,
	input      [7:0] phys_rd_n,

	// read FIFO (its read side runs on clkcpu)
	output reg       phys_byte_rd_en,   // pop the FIFO head
	input      [7:0] phys_byte_data,    // FIFO head byte (first-word-fall-through)
	input            phys_byte_empty,   // FIFO empty

	// state of the mechanism, levels (synchronized below)
	input            phys_media_ready,
	input            phys_index,
	input            phys_track0,
	input            phys_wprot,
	input            phys_change,
	input            phys_motor_on,
	input            phys_head_settled,

	// MEGA65: Write Sector and Write Track use the request channel above (phys_rd_op 100 and 101)
	// (MJoergen/C64MEGA65#244). The bytes go through a write FIFO of 4 bytes whose write side
	// runs on clkcpu. Feed, lost and busy are levels of the 50 MHz domain.
	output reg       phys_wr_deleted,   // with the request: data mark F8 instead of FB (bit a0)
	output reg       phys_wr_precomp,   // with the request: precompensation (P = 0)
	output reg       phys_wr_byte_wr,   // one-clkcpu push strobe into the write FIFO
	output reg [7:0] phys_wr_byte_data, // the byte pushed with phys_wr_byte_wr
	input            phys_wr_fifo_full, // write FIFO full (clkcpu side): DRQ means "not full"
	input      [2:0] phys_wr_fifo_level,// fill level of the write FIFO (not used)
	input            phys_wr_feed,      // level: controller wants bytes (ID found / track op armed)
	input            phys_wr_lost,      // level: a slot was served from an empty FIFO (sticky per op)
	input            phys_wr_busy,      // level: writer not idle (gate open or tail draining)

	// events for the diagnostic device (physical_1581_diag.vhd counts them). One edge is one
	// event; the toggles are never reset.
	output reg        phys_dbg_lost_tgl,      // presentation overwrote an unconsumed byte (LOST DATA)
	output reg        phys_dbg_drain_tgl,     // the drain of the read FIFO started
	output reg        phys_dbg_staledone_tgl, // a done edge was ignored (seq mismatch / no op pending)
	output reg        phys_dbg_busycmd_tgl,   // a non-Force-Interrupt command write while busy was ignored
	output reg        phys_dbg_fin_tgl,       // a physical read op finalized (busy release)
	output reg [10:0] phys_dbg_pres_cnt,      // bytes presented by that op (stable after the toggle)
	output reg        phys_dbg_wr_fin_tgl,    // a physical write op finalized (busy release)
	output reg        phys_dbg_wr_wp_tgl,     // a write command was refused, the disk is protected
	output reg        phys_dbg_wr_drop_tgl    // a write to the data register was dropped
	                                          // (FIFO full, after the 512th byte, feed gone)
);

localparam SECTOR_SIZE = 11'd128 << SECTOR_SIZE_CODE;
localparam WIDX = $clog2(FD_NUM);

// -------------------------------------------------------------------------
// MEGA65: forward declarations. The signals below are used before the place
// where MiSTer declares them; Vivado accepts that, iverilog does not. Their
// original declarations further down became plain assigns.
// -------------------------------------------------------------------------
localparam FDC_REG_CMDSTATUS = 0;
localparam FDC_REG_TRACK     = 1;
localparam FDC_REG_SECTOR    = 2;
localparam FDC_REG_DATA      = 3;

reg  [7:0]  track /* verilator public */;
reg  [7:0]  sector;
reg  [7:0]  data_out;
reg         step_dir;
reg         data_lost;
reg  [7:0]  cmd /* verilator public */;
reg         cmd_rx /* verilator public */;
wire        cmd_type_1;
wire        cmd_type_2;
wire        cmd_type_3;
wire        cmd_type_4;
reg         s_odd;      // odd sector
reg  [10:0] fifo_cpuptr;
wire        fd_doubleside;
wire [4:0]  fd_spt;
reg         data_transfer_start;
reg         data_transfer_done;
// MEGA65: in image mode Write Sector waits for the first byte like the real WD1772
// (MJoergen/C64MEGA65#248): label4 waits, label2 ends the command on data_transfer_abort.
reg         data_transfer_abort = 1'b0;
reg         wr_first_wait       = 1'b0;   // data field deferred until the CPU loaded the data register
reg   [5:0] wr_first_grace      = 6'd0;   // byte-times left of the first-byte allowance
localparam  WR_FIRST_GRACE      = 6'd27;  // WD1772 (MFM): 22 byte times from ID CRC to write gate;
                                          // counted from the start of the header (6 byte times in
                                          // floppy.v), the abort comes on the 28th byte clock
reg         fd_hdr_d            = 1'b0;   // fd_sector_hdr of the last clk8m tick, for fd_hdr_rise
reg         sd_card_write;
reg         sd_card_read;
reg         cpu_rw_data;
wire        sd_done_tgl_c;

// -------------------------------------------------------------------------
// MEGA65: physical mode, clock domain crossing and state
// -------------------------------------------------------------------------
// levels from the controller, synchronized into clkcpu
wire       phys_media_ready_c, phys_index_c, phys_track0_c, phys_wprot_c;
wire       phys_change_c, phys_motor_on_c, phys_head_settled_c;
wire [4:0] phys_rd_result_c;
wire       phys_rd_crc_err_c, phys_rd_rnf_c, phys_rd_deleted_c;
wire [7:0] phys_rd_c_c;
wire [1:0] phys_rd_done_seq_c;
// toggles from the controller, compared with their *_serviced copy below
wire       phys_step_ack_c, phys_rd_done_c;

iecdrv_sync      phys_mrdy_sync    (clkcpu, phys_media_ready,  phys_media_ready_c);
iecdrv_sync      phys_index_sync   (clkcpu, phys_index,        phys_index_c);
iecdrv_sync      phys_trk0_sync    (clkcpu, phys_track0,       phys_track0_c);
iecdrv_sync      phys_wp_sync      (clkcpu, phys_wprot,        phys_wprot_c);
iecdrv_sync      phys_chg_sync     (clkcpu, phys_change,       phys_change_c);
iecdrv_sync      phys_mot_sync     (clkcpu, phys_motor_on,     phys_motor_on_c);
iecdrv_sync      phys_hs_sync      (clkcpu, phys_head_settled, phys_head_settled_c);
iecdrv_sync #(5) phys_res_sync     (clkcpu, phys_rd_result,    phys_rd_result_c);
iecdrv_sync      phys_crc_sync     (clkcpu, phys_rd_crc_err,   phys_rd_crc_err_c);
iecdrv_sync      phys_rnf_sync     (clkcpu, phys_rd_rnf,       phys_rd_rnf_c);
iecdrv_sync      phys_del_sync     (clkcpu, phys_rd_deleted,   phys_rd_deleted_c);
iecdrv_sync #(8) phys_c_sync       (clkcpu, phys_rd_c,         phys_rd_c_c);
iecdrv_sync #(2) phys_dseq_sync    (clkcpu, phys_rd_done_seq,  phys_rd_done_seq_c);
iecdrv_sync      phys_stepack_sync (clkcpu, phys_step_ack_tgl, phys_step_ack_c);
iecdrv_sync      phys_rddone_sync  (clkcpu, phys_rd_done_tgl,  phys_rd_done_c);

// MEGA65: the levels of the write path (full and level of the write FIFO are on clkcpu already)
wire       phys_wr_feed_c, phys_wr_lost_c, phys_wr_busy_c;
iecdrv_sync      phys_wfeed_sync   (clkcpu, phys_wr_feed,      phys_wr_feed_c);
iecdrv_sync      phys_wlost_sync   (clkcpu, phys_wr_lost,      phys_wr_lost_c);
iecdrv_sync      phys_wbusy_sync   (clkcpu, phys_wr_busy,      phys_wr_busy_c);

// MEGA65: the done toggle is used two clkcpu after its synchronizer. The controller changes the
// result fields together with the toggle, but each of them passes its own synchronizer and may
// arrive one cycle later. An old crc or rnf flag would report an error as a clean result.
reg phys_rd_done_c_d1 = 1'b0;
reg phys_rd_done_c_d2 = 1'b0;
always @(posedge clkcpu) begin
	phys_rd_done_c_d1 <= phys_rd_done_c;
	phys_rd_done_c_d2 <= phys_rd_done_c_d1;
end

// state of the physical engine (clkcpu)
reg         phys_step_busy;         // waiting for a step ack
reg         phys_rd_pending;        // a read op has been requested, not yet reported done
reg         phys_reading;           // enable byte pace (drain the FIFO)
reg         phys_done_latched;      // controller reported done; release clean FIFO / drain error
reg         phys_verify;            // the in-flight read op is a Type-I verify
reg         phys_reissue;           // deferred re-issue for a multiple-sector read
reg         phys_rnf_l, phys_crc_l, phys_del_l;   // latched result flags
reg  [7:0]  phys_c_l;               // latched ID C (Read Address -> sector reg)
reg         phys_step_ack_serviced; // last serviced step-ack toggle value
reg         phys_rd_done_serviced;  // last serviced rd-done toggle value
reg         phys_rd_start;          // 1-cycle "new op" strobe: re-arm pace, clear pres/lost
reg         phys_cmd_clear = 1'b0;  // 1-cycle: phys command accepted -> clear DRQ + LOST DATA
reg         phys_set_sector;        // Read Address: write phys_c_l into sector reg
reg  [7:0]  phys_step_tally;        // steps issued by the current command (RESTORE bound)

// MEGA65: a physical read presents its bytes at the pace of the disk, like the real WD1772 moves
// them from its shift register into the data register, whatever the CPU does. One byte on the disk
// is 32 us. PHYS_PACE_TICKS = 252 ticks of clk8m_en (8 MHz) are 31.5 us = 63 cycles of the 2 MHz
// CPU; the transfer loop of the 1581 ROM at $C969 needs at most 34 of them.
localparam [7:0] PHYS_PACE_TICKS = 8'd252;
reg  [7:0]  phys_pace_cnt = 8'd0;   // clk8m ticks until the next presentation (0 = expired)
reg  [10:0] phys_pres_cnt = 11'd0;  // bytes PRESENTED this op (diagnostics only)
reg         phys_lost_l   = 1'b0;   // phys LOST DATA flag (status bit 2, Type II/III)
reg         phys_draining = 1'b0;   // drain-episode tracker for phys_dbg_drain_tgl

// MEGA65: minimum BUSY time of a Type I command in physical mode. A Seek to the track where the
// head is, or a Restore on track 0, would end after three clk8m ticks. The 1581 ROM writes the
// command at $CBF4 and then waits until BUSY rises: it would miss such a short BUSY and hang. The
// real chip stays busy for about a millisecond without a step, so we keep BUSY for 12000 ticks
// (1.5 ms). The end of a physical write uses the same minimum.
localparam [13:0] PHYS_T1_MIN_TICKS = 14'd12000;
reg  [13:0] phys_t1_min_cnt = 14'd0; // clk8m ticks; Type-I may not finish before 0

// MEGA65: step rate of a Type I command in physical mode (MJoergen/C64MEGA65#257). As on a WD1772,
// the rate bits r1 r0 set the time from one step to the next and from the last step to the end of
// the command: 6, 12, 2 or 3 ms (the 1581 ROM uses 6 ms, 12 ms if its probe of the CIA at $C36A
// fails). phys_rate_cnt is loaded when a step is requested, and the Type I machine goes on only when
// it has run out AND the controller has acknowledged the step (3.03 ms, 4.03 ms after a change of
// direction). So the slower of the two sets the pace. Every accepted command clears the count, as on
// the real chip, where a Force Interrupt ends the rate time with the command. Same table as
// step_rate_clk of the image path, but 20 bits wide (step_rate_clk wraps at 12 ms and above).
// Details: C64MEGA65 repo, doc/developers/the-1581-book.md, section "The step rate"
wire [19:0] phys_rate_ticks =
           (cmd[1:0]==2'b00)               ? (20'd6 *CLK_EN):   //  6ms
           (cmd[1:0]==2'b01)               ? (20'd12*CLK_EN):   // 12ms
           (MODEL == 2 && cmd[1:0]==2'b10) ? (20'd2 *CLK_EN):   //  2ms
           (cmd[1:0]==2'b10)               ? (20'd20*CLK_EN):   // 20ms
           (MODEL == 2)                    ? (20'd3 *CLK_EN):   //  3ms
                                             (20'd30*CLK_EN);   // 30ms
reg  [19:0] phys_rate_cnt = 20'd0;   // clk8m ticks; the Type-I FSM waits while not 0

// MEGA65: physical Write Sector and Write Track (MJoergen/C64MEGA65#244). A write is a request on the
// channel of the reads (phys_rd_op 100 or 101) with the same tag, pending flag and done; nothing comes
// back through the read FIFO. Every write of the CPU to the data register while the write is active
// goes into the write FIFO. DRQ means "the FIFO has room": it rises only after the controller raised
// phys_wr_feed (ID found, or the track write armed). The FIFO holds four bytes, so the CPU has more
// slack than with the one data register of the real chip. A late byte is the business of the
// controller (it writes 00 and sets phys_wr_lost). The write ends with its done when the writer is
// idle, i.e. when the last cell is on the disk. A protected disk is refused before any request
// (status bit 6 alone), and like every end of a write BUSY stays up for PHYS_T1_MIN_TICKS.
// Details: C64MEGA65 repo, doc/developers/the-1581-book.md,
// section "From the data register to the pins"
localparam [4:0] PHYS_RES_WRITE_PROTECTED = 5'b01001;  // physical_1581_pkg RES_WRITE_PROTECTED
localparam [4:0] PHYS_RES_LOST_DATA       = 5'b01011;  // physical_1581_pkg RES_LOST_DATA
localparam [4:0] PHYS_RES_OK              = 5'b00000;  // physical_1581_pkg RES_OK
reg         phys_wr_op       = 1'b0; // the op in flight (until finalize) is a write
reg         phys_wr_active   = 1'b0; // a write op is issued and takes bytes (until its done / abort)
reg         phys_wr_active_d = 1'b0; // phys_wr_active one clkcpu late (DRQ clear on the falling edge)
reg         phys_wr_track_op = 1'b0; // the write op is Write Track (no 512-byte limit)
reg         phys_wr_wpterm   = 1'b0; // WP pre-check refusal in progress (BUSY held, then finish)
reg         phys_wr_wp_l     = 1'b0; // status bit 6 of a write command (pre-check or RES_WRITE_PROTECTED)
reg         phys_wr_lost_l   = 1'b0; // status bit 2 of a write command (lost level or RES_LOST_DATA)
reg         phys_wr_clean_l  = 1'b0; // latched at done: RES_OK without lost (m = 1 may continue)
reg         phys_wr_reissue  = 1'b0; // deferred re-issue for a multiple-sector write
reg  [10:0] phys_wr_cnt      = 11'd0;// data-register bytes accepted (pushed) by the current op
reg         phys_wr_fed      = 1'b0; // the controller's feed was seen high during this op

// MEGA65: a byte is taken while the write is active (Write Sector: up to the 512th) and, once the
// feed was up, only while it still is. The controller drops the feed when the write ends, and the
// 4E bytes that the DOS writes until BUSY falls after a Write Track must not stay in the FIFO for
// the next write (the real chip ignores them, too). A byte written before the first feed is taken.
// DRQ also needs room in the FIFO, no push in flight (full changes with the push) and no open
// access to the data register: the T65 keeps the select for the whole bus cycle of 16 clkcpu and
// writes at its end.
wire phys_wr_accept = phys_wr_active && (phys_wr_track_op || phys_wr_cnt < SECTOR_SIZE)
                      && !(phys_wr_fed && !phys_wr_feed_c);
wire phys_wr_drq_ok = phys_mode && phys_wr_accept && phys_wr_feed_c && !phys_wr_fifo_full
                      && !phys_wr_byte_wr && !(cpu_sel && cpu_addr == FDC_REG_DATA)
                      && !cpu_rw_data;

// MEGA65: never present a byte into an open read of the data register. The T65 keeps cpu_sel for the
// whole bus cycle (about 16 clkcpu) and takes cpu_dout at its end. A byte presented in that window
// would give the CPU one byte twice, swallow a DRQ (drq is clear-dominant) or report a false LOST
// DATA. The presentation waits until the access is over (about 0.5 us, against 31.5 us per byte), but
// never until the byte was fetched. The cpu_rw_data pulse is a second window, for a CPU that drops
// cpu_sel early.
wire phys_cpu_rd_data_open = cpu_sel && cpu_rw && (cpu_addr == FDC_REG_DATA);

// MEGA65: the read FIFO (512 bytes) is the quarantine: a byte from the disk is not valid until the
// controller has checked the CRC of the whole field. Presentation starts only after a clean done
// with the right tag. After an error done, phys_reading falls and the drain in label4 discards the
// FIFO without a DRQ. Once released, a byte is presented whenever the pace has run out and a byte is
// there; it never waits for the previous byte to be fetched.
// Details: C64MEGA65 repo, doc/developers/the-1581-book.md,
// section "The quarantine: delivery at disk pace"
wire phys_present_now = phys_mode && phys_reading
                        && phys_done_latched && !phys_rnf_l && !phys_crc_l
                        && (phys_pace_cnt == 8'd0) && !phys_byte_empty
                        && !phys_cpu_rd_data_open && !cpu_rw_data;

// MEGA65: EXT_MOTOR = 1 for the 1581, so fd_motor is floppy_motor. phys_byte_ovf is tied to 0:
// fdc1772 sees only the read side of the read FIFO; main.vhd connects its full flag to the controller.
assign phys_active       = phys_mode & floppy_reset;
assign phys_cia_motor_on = floppy_motor;
assign phys_cia_side     = floppy_side;
assign phys_byte_ovf     = 1'b0;

// MEGA65: the toggles are never reset by floppy_reset (that would be a phantom event for the
// controller), so they and the other outputs of physical mode get their start value from the
// configuration of the FPGA.
initial begin
	phys_step_req_tgl  = 1'b0;
	phys_rd_req_tgl    = 1'b0;
	phys_rd_cancel_tgl = 1'b0;
	phys_rd_seq        = 2'd0;
	phys_dbg_lost_tgl      = 1'b0;
	phys_dbg_drain_tgl     = 1'b0;
	phys_dbg_staledone_tgl = 1'b0;
	phys_dbg_busycmd_tgl   = 1'b0;
	phys_dbg_fin_tgl       = 1'b0;
	phys_dbg_pres_cnt      = 11'd0;
	// write path
	phys_wr_deleted        = 1'b0;
	phys_wr_precomp        = 1'b0;
	phys_wr_byte_wr        = 1'b0;
	phys_wr_byte_data      = 8'd0;
	phys_dbg_wr_fin_tgl    = 1'b0;
	phys_dbg_wr_wp_tgl     = 1'b0;
	phys_dbg_wr_drop_tgl   = 1'b0;
end

// -------------------------------------------------------------------------
// --------------------- IO controller image handling ----------------------
// -------------------------------------------------------------------------

// MEGA65: sd_lba_comb comes from track and sector (clkcpu, stable during a transfer); the SD state
// machine on clk_sys (label3) latches it into sd_lba at the start of each transfer.
reg [31:0] sd_lba_comb;
always @(*) begin
	case (SECTOR_SIZE_CODE)
	// archie
	3: sd_lba_comb = {(16'd0 + (fd_spt*track[6:0]) << fd_doubleside) + (floppy_side ? 5'd0 : fd_spt) + sector[4:0], s_odd };
	// st
	2: sd_lba_comb = ((fd_spt*track[6:0]) << fd_doubleside) + (floppy_side ? 5'd0 : fd_spt) + sector[4:0] - 1'd1;
	// bbc micro
	1: sd_lba_comb = (((fd_spt*track[6:0]) << fd_doubleside) + (floppy_side ? 5'd0 : fd_spt) + sector[4:0]) >> 1;
	default: sd_lba_comb = 0;
	endcase
end

reg  [10:0] fdn_sector_len[FD_NUM];
reg   [4:0] fdn_spt[FD_NUM];     // sectors/track
reg   [9:0] fdn_gap_len[FD_NUM]; // gap len/sector
reg         fdn_doubleside[FD_NUM];
reg         fdn_hd[FD_NUM];
reg         fdn_fm[FD_NUM];
reg         fdn_present[FD_NUM];

reg  [11:0] image_sectors;
reg  [11:0] image_sps; // sectors/side
reg   [4:0] image_spt; // sectors/track
reg   [9:0] image_gap_len;
reg         image_doubleside;
wire        image_hd = img_size[20];
reg         image_fm;

always @(*) begin
	case (SECTOR_SIZE_CODE)
	3: begin
		// archie, 1024 bytes/sector
		image_fm = 0;
		image_sectors = img_size[21:10];
		image_doubleside = 1'b1;
		image_spt = image_hd ? 5'd10 : 5'd5;
		image_gap_len = 10'd220;
	end
	2: begin
		// this block is valid for the .st format (or similar arrangement), 512 bytes/sector
		image_fm = 0;
		image_sectors = img_size[20:9];
		image_doubleside = 1'b0;
		image_sps = image_sectors;
		if (image_sectors > (85*12)) begin
			image_doubleside = 1'b1;
			image_sps = image_sectors >> 1'b1;
		end
		if (image_hd) image_sps = image_sps >> 1'b1;

		// spt : 9-12, tracks: 79-85
		case (image_sps)
			711,720,729,738,747,756,765   : image_spt = 5'd9;
			790,800,810,820,830,840,850   : image_spt = 5'd10;
			948,960,972,984,996,1008,1020 : image_spt = 5'd12;
			default : image_spt = 5'd11;
		endcase;

		if (image_hd) image_spt = image_spt << 1'b1;

		// SECTOR_GAP_LEN = BPT/SPT - (SECTOR_LEN + SECTOR_HDR_LEN) = 6250/SPT - (512+6)
		case (image_spt)
			5'd9, 5'd18: image_gap_len = 10'd176;
			5'd10,5'd20: image_gap_len = 10'd107;
			5'd11,5'd22: image_gap_len = 10'd50;
			default : image_gap_len = 10'd2;
		endcase;
	end
	1: begin
		// 256 bytes/sector single density (BBC SSD/DSD, TI99/4A)
		image_fm = 1;
		image_sectors = img_size[19:8];
		image_doubleside = img_ds;
		if (img_ds)
			image_sps = image_sectors >> 1'b1;
		else
			image_sps = image_sectors;
		case (image_sps)
			360: image_spt = 9; // TI99/4A
			default: image_spt = 10; // BBC Micro
		endcase
		image_gap_len = 10'd50;
	end
	default: begin
		image_fm = 0;
		image_sectors = 0;
		image_doubleside = 0;
		image_spt = 0;
		image_gap_len = 0;
	end

	endcase
end

always @(posedge clkcpu) begin : label0
	reg [W:0] img_mountedD;
	integer i;
	img_mountedD <= img_mounted;
	
	for(i = 0; i < FD_NUM; i = i+1'd1) begin
		if (~img_mountedD[i] && img_mounted[i]) begin
			fdn_present[i] <= |img_size;
			fdn_sector_len[i] <= SECTOR_SIZE;
			fdn_spt[i] <= image_spt;
			fdn_gap_len[i] <= image_gap_len;
			fdn_doubleside[i] <= image_doubleside;
			fdn_hd[i] <= image_hd;
			fdn_fm[i] <= image_fm;
		end
	end
end

// -------------------------------------------------------------------------
// ---------------------------- IRQ/DRQ handling ---------------------------
// -------------------------------------------------------------------------
reg cpu_selD;
reg cpu_rwD;
always @(posedge clkcpu) begin
	cpu_rwD <= cpu_sel & ~cpu_rw;
	cpu_selD <= cpu_sel;
end

wire cpu_we = cpu_sel & ~cpu_rw & ~cpu_rwD;

reg irq_set;

// floppy_reset and read of status register/write of command register clears irq
reg cpu_rw_cmdstatus;
always @(posedge clkcpu)
  cpu_rw_cmdstatus <= ~cpu_selD && cpu_sel && cpu_addr == FDC_REG_CMDSTATUS;

wire irq_clr = !floppy_reset || cpu_rw_cmdstatus;

always @(posedge clkcpu) begin
	if(irq_clr) irq <= 1'b0;
	else if(irq_set) irq <= 1'b1;
end

reg drq_set;

always @(posedge clkcpu)
	cpu_rw_data <= ~cpu_selD && cpu_sel && cpu_addr == FDC_REG_DATA;

// MEGA65: accepting a Type I, II or III command clears DRQ, as on the real chip: in physical mode
// through phys_cmd_clear, in image mode directly from cmd_rx (MJoergen/C64MEGA65#248). LOST DATA is
// sticky for the whole command, so a DRQ left over from an aborted command must not count as a missed
// byte of the new one. (cmd_rx falls two clkcpu after BUSY rose, before the first drq_set of the new
// command.) During a physical write, DRQ is held clear while phys_wr_drq_ok is false, so it follows
// feed, room and the 512-byte limit one clkcpu late.
wire drq_clr = !floppy_reset || cpu_rw_data || phys_cmd_clear
            || (!phys_mode && cmd_rx && !cmd_type_4)
            || (phys_mode && (phys_wr_active || phys_wr_active_d) && !phys_wr_drq_ok);

always @(posedge clkcpu) begin
	if(drq_clr) drq <= 1'b0;
	else if(drq_set) drq <= 1'b1;
end

// MEGA65: physical write, from the data register into the write FIFO. Every CPU write to the data
// register while phys_wr_accept is one push. A byte written before the controller feeds (a preload)
// is the first byte in the FIFO. A write while the FIFO is full, after the 512th byte or after the
// feed fell is dropped and counted (phys_dbg_wr_drop_tgl): normal for the 4E bytes that the DOS
// writes after the end of a Write Track. Count and fed flag are zero while no write is active.
always @(posedge clkcpu) begin : label_wr
	phys_wr_byte_wr  <= 1'b0;
	phys_wr_active_d <= phys_wr_active;
	if (!floppy_reset || !phys_wr_active)
		phys_wr_fed <= 1'b0;
	else if (phys_wr_feed_c)
		phys_wr_fed <= 1'b1;
	if (!floppy_reset || !phys_wr_active)
		phys_wr_cnt <= 11'd0;
	else if (phys_mode && cpu_we && cpu_addr == FDC_REG_DATA) begin
		if (phys_wr_accept && !phys_wr_fifo_full) begin
			phys_wr_byte_wr   <= 1'b1;
			phys_wr_byte_data <= cpu_din;
			if (phys_wr_cnt != 11'h7FF)
				phys_wr_cnt <= phys_wr_cnt + 11'd1;
		end else
			phys_dbg_wr_drop_tgl <= ~phys_dbg_wr_drop_tgl;
	end
end

// -------------------------------------------------------------------------
// -------------------- virtual floppy drive mechanics ---------------------
// -------------------------------------------------------------------------

wire       fdn_index[FD_NUM];
wire       fdn_ready[FD_NUM];
wire [6:0] fdn_track[FD_NUM];
wire [4:0] fdn_sector[FD_NUM];
wire       fdn_sector_hdr[FD_NUM];
wire       fdn_sector_data[FD_NUM];
wire       fdn_dclk[FD_NUM];

// MEGA65: CAUTION: everything that the generate block below uses has to be declared above it.
// Vivado binds a name that is declared later to a new, undriven net inside the generate block
// and only warns ("does not have driver"); then a D81 never becomes ready (MJoergen/C64MEGA65#91).
reg [WIDX:0] fdn;
always @(*) begin : label1
	integer i;

	fdn = 0;
	for(i = FD_NUM-1; i >= 0; i = i - 1) if(!floppy_drive[i]) fdn = i[WIDX:0];
end

wire       fd_any = ~&floppy_drive;

reg step_in, step_out;
reg motor_on /* verilator public */ = 1'b0;
wire fd_motor = EXT_MOTOR ? floppy_motor : motor_on;

generate
	genvar i;
	
	for(i=0; i < FD_NUM; i = i+1) begin :fdd

		floppy #(.CLK_EN(CLK_EN)) floppy
		(
			.clk         ( clkcpu             ),
			.clk8m_en    ( clk8m_en           ),

			// control signals into floppy
			.select      ( fd_any && fdn == i ),
			.motor_on    ( fd_motor           ),
			.step_in     ( step_in            ),
			.step_out    ( step_out           ),

			// physical parameters
			.sector_len  ( fdn_sector_len[i]  ),
			.spt         ( fdn_spt[i]         ),
			.sector_gap_len ( fdn_gap_len[i]  ),
			.sector_base ( SECTOR_BASE[0]     ),
			.hd          ( fdn_hd[i]          ),
			.fm          ( fdn_fm[i]          ),

			// status signals generated by floppy
			.dclk_en     ( fdn_dclk[i]        ),
			.track       ( fdn_track[i]       ),
			.sector      ( fdn_sector[i]      ),
			.sector_hdr  ( fdn_sector_hdr[i]  ),
			.sector_data ( fdn_sector_data[i] ),
			.ready       ( fdn_ready[i]       ),
			.index       ( fdn_index[i]       )
		);
	end
endgenerate

// -------------------------------------------------------------------------
// ----------------------------- floppy demux ------------------------------
// -------------------------------------------------------------------------

wire       fd_index       = fd_any ? fdn_index[fdn]       : 1'b0;
wire       fd_ready       = fd_any ? fdn_ready[fdn]       : 1'b0;
wire [6:0] fd_track       = fd_any ? fdn_track[fdn]       : 7'd0;
wire [4:0] fd_sector      = fd_any ? fdn_sector[fdn]      : 5'd0;
wire       fd_sector_hdr  = fd_any ? fdn_sector_hdr[fdn]  : 1'b0;
// MEGA65: Read Sector and Read Address start only on a sector header that begins after the command
// was accepted, because the real chip has to see the whole ID field (MJoergen/C64MEGA65#248). With the
// level, a command that comes in the middle of a header would leave the CPU less than a byte time
// for its first byte.
// Write Sector keeps the level: its data field waits for the first byte anyway (wr_first_wait), and
// waiting for the next header would cost a revolution.
wire       fd_hdr_rise    = fd_sector_hdr & ~fd_hdr_d;
//wire     fd_sector_data = fd_any ? fdn_sector_data[fdn] : 1'b0;
wire       fd_dclk_en     = fd_any ? fdn_dclk[fdn]        : 1'b0;
wire       fd_present     = fd_any ? fdn_present[fdn]     : 1'b0;
wire       fd_writeprot   = fd_any ? img_wp[fdn]          : 1'b1;

assign     fd_doubleside  = fdn_doubleside[fdn];   // MEGA65: declared above
assign     fd_spt         = fdn_spt[fdn];          // MEGA65: declared above

// MEGA65: in physical mode READY (CIA PA1) comes from the controller
assign floppy_ready = phys_mode ? phys_media_ready_c : (fd_ready && fd_present);

// MEGA65: the index that the WD1772 itself uses (motor timeout, spin-up, Force Interrupt on index):
// the one of the mechanism in physical mode, the one of the image model otherwise
wire fd_index_eff = phys_mode ? phys_index_c : fd_index;

// -------------------------------------------------------------------------
// ----------------------- internal state machines -------------------------
// -------------------------------------------------------------------------

// --------------------------- Motor handling ------------------------------

// if motor is off and type 1 command with "spin up sequnce" bit 3 set
// is received then the command is executed after the motor has
// reached full speed for 5 rotations (800ms spin-up time + 5*200ms =
// 1.8sec) If the floppy is idle for 10 rotations (2 sec) then the
// motor is switched off again
localparam MOTOR_IDLE_COUNTER = 4'd10;
reg [3:0] motor_timeout_index /* verilator public */;
reg indexD;
reg busy /* verilator public */;
reg [3:0] motor_spin_up_sequence /* verilator public */;

// consider spin up done either if the motor is not supposed to spin at all or
// if it's supposed to run and has left the spin up sequence
wire motor_spin_up_done = (!motor_on) || (motor_on && (motor_spin_up_sequence == 0));

// ---------------------------- step handling ------------------------------

localparam STEP_PULSE_LEN = 16'd1;
localparam STEP_PULSE_CLKS = STEP_PULSE_LEN * CLK_EN;
reg [15:0] step_pulse_cnt;

// the step rate is only valid for command type I
wire [15:0] step_rate_clk = 
           (cmd[1:0]==2'b00)               ? (16'd6 *CLK_EN-1'd1):   //  6ms
           (cmd[1:0]==2'b01)               ? (16'd12*CLK_EN-1'd1):   // 12ms
           (MODEL == 2 && cmd[1:0]==2'b10) ? (16'd2 *CLK_EN-1'd1):   //  2ms
           (cmd[1:0]==2'b10)               ? (16'd20*CLK_EN-1'd1):   // 20ms
           (MODEL == 2)                    ? (16'd3 *CLK_EN-1'd1):   //  3ms
                                             (16'd30*CLK_EN-1'd1);   // 30ms

reg [15:0] step_rate_cnt;
reg [23:0] delay_cnt;

assign floppy_step = step_in | step_out;
assign fdc_busy    = busy;   // MEGA65: for the drive LED (clkcpu domain)

// flag indicating that a "step" is in progress
wire step_busy = (step_rate_cnt != 0);
wire delaying = (delay_cnt != 0);

wire fd_track0 = (fd_track == 0);

reg [7:0] step_to;
reg RNF;
reg sector_inc_strobe;
reg track_inc_strobe;
reg track_dec_strobe;
reg track_clear_strobe;

always @(posedge clkcpu) begin : label2
	reg [1:0] seek_state;
	reg notready_wait;
	reg sector_not_found;
	reg irq_at_index;
	reg [1:0] data_transfer_state;
	reg       sd_io_idle;
	reg       sd_done_tgl_cD;

	sector_inc_strobe <= 1'b0;
	track_inc_strobe <= 1'b0;
	track_dec_strobe <= 1'b0;
	track_clear_strobe <= 1'b0;
	irq_set <= 1'b0;

	// MEGA65: strobes of physical mode
	phys_set_sector <= 1'b0;
	phys_rd_start   <= 1'b0;
	phys_cmd_clear  <= 1'b0;

	// MEGA65: sd_io_idle replaces the check sd_state == SD_IDLE, because sd_state is in clk_sys
	// now (label3). It is cleared in the branch that issues an SD request and set again when the
	// SD state machine toggles sd_done_tgl.
	sd_done_tgl_cD <= sd_done_tgl_c;
	if (sd_done_tgl_c ^ sd_done_tgl_cD) sd_io_idle <= 1'b1;

	if(!floppy_reset) begin
		motor_on <= 1'b0;
		busy <= 1'b0;
		step_in <= 1'b0;
		step_out <= 1'b0;
		sd_card_read <= 0;
		sd_card_write <= 0;
		sd_io_idle <= 1'b1;
		data_transfer_start <= 1'b0;
		seek_state <= 0;
		notready_wait <= 1'b0;
		sector_not_found <= 1'b0;
		irq_at_index <= 1'b0;
		data_transfer_state <= 2'b00;
		RNF <= 1'b0;

		// MEGA65: physical engine. The toggle outputs keep their value (no phantom edge), and the
		// *_serviced copies take the current value, so no old acknowledge or done counts.
		phys_step_busy    <= 1'b0;
		phys_rd_pending   <= 1'b0;
		phys_reading      <= 1'b0;
		phys_done_latched <= 1'b0;
		phys_verify       <= 1'b0;
		phys_reissue      <= 1'b0;
		phys_rnf_l <= 1'b0; phys_crc_l <= 1'b0; phys_del_l <= 1'b0;
		phys_step_tally <= 8'd0;
		phys_t1_min_cnt <= 14'd0;
		phys_rate_cnt   <= 20'd0;
		phys_step_ack_serviced <= phys_step_ack_c;
		phys_rd_done_serviced  <= phys_rd_done_c_d2;
		// MEGA65: physical write engine
		phys_wr_op       <= 1'b0;
		phys_wr_active   <= 1'b0;
		phys_wr_track_op <= 1'b0;
		phys_wr_wpterm   <= 1'b0;
		phys_wr_wp_l     <= 1'b0;
		phys_wr_lost_l   <= 1'b0;
		phys_wr_clean_l  <= 1'b0;
		phys_wr_reissue  <= 1'b0;
	end else if (clk8m_en) begin
		sd_card_read <= 0;
		sd_card_write <= 0;
		data_transfer_start <= 1'b0;
		fd_hdr_d <= fd_sector_hdr;   // MEGA65: see fd_hdr_rise

		// disable step signal after 1 msec
		if(step_pulse_cnt != 0) 
			step_pulse_cnt <= step_pulse_cnt - 16'd1;
		else begin
			step_in <= 1'b0;
			step_out <= 1'b0;
		end

		 // step rate timer
		if(step_rate_cnt != 0) 
			step_rate_cnt <= step_rate_cnt - 16'd1;

		// delay timer
		if(delay_cnt != 0)
			delay_cnt <= delay_cnt - 1'd1;

		// MEGA65: minimum BUSY time of a Type I command (see declaration)
		if(phys_t1_min_cnt != 0)
			phys_t1_min_cnt <= phys_t1_min_cnt - 14'd1;

		// MEGA65 (#257): rate time of the last physical step (see declaration)
		if(phys_rate_cnt != 0)
			phys_rate_cnt <= phys_rate_cnt - 20'd1;

		// just received a new command
		if(cmd_rx) begin
			busy <= 1'b1;
			notready_wait <= 1'b0;
			sector_not_found <= 1'b0;
			data_transfer_state <= 2'b00;

			// MEGA65: every command starts with a clean physical engine
			phys_rd_pending   <= 1'b0;
			phys_reading      <= 1'b0;
			phys_done_latched <= 1'b0;
			phys_verify       <= 1'b0;
			phys_step_busy    <= 1'b0;
			phys_reissue      <= 1'b0;
			phys_step_tally   <= 8'd0;
			// MEGA65: no rate time survives into the next command, and a Type I command starts in
			// state 0. A Force Interrupt can leave seek_state at 1, 2 or 3, and the next command would
			// step in the old direction or end without a step. Image mode keeps the MiSTer behavior.
			phys_rate_cnt     <= 20'd0;
			if (phys_mode) seek_state <= 2'd0;
			// ... and the physical write engine
			phys_wr_op        <= 1'b0;
			phys_wr_active    <= 1'b0;
			phys_wr_track_op  <= 1'b0;
			phys_wr_wpterm    <= 1'b0;
			phys_wr_reissue   <= 1'b0;

			if(cmd_type_1 || cmd_type_2 || cmd_type_3) begin
				RNF <= 1'b0;
				motor_on <= 1'b1;
				// 'h' flag '0' -> wait for spin up
				if (!motor_on && !cmd[3]) motor_spin_up_sequence <= 6;   // wait for 6 full rotations

				// MEGA65: as on the real chip, accepting a command clears DRQ, LOST DATA and the
				// result flags (phys_cmd_clear goes to drq_clr and to label4, which owns phys_lost_l)
				if (phys_mode) begin
					phys_cmd_clear <= 1'b1;
					phys_rnf_l <= 1'b0; phys_crc_l <= 1'b0; phys_del_l <= 1'b0;
					phys_wr_wp_l <= 1'b0; phys_wr_lost_l <= 1'b0;   // write status flags
					// minimum BUSY time (see PHYS_T1_MIN_TICKS)
					if (cmd_type_1) phys_t1_min_cnt <= PHYS_T1_MIN_TICKS;
				end
			end

			// handle "forced interrupt"
			if(cmd_type_4) begin
				busy <= 1'b0;
				if(cmd[3]) irq_set <= 1'b1;
				if(cmd[3:2] == 2'b01) irq_at_index <= 1'b1;
				// From Hatari: Starting a Force Int command when idle should set the motor bit and clear the spinup bit (verified on STF)
				if (!busy) motor_on <= 1'b1;

				// MEGA65: cancel a running physical operation
				if (phys_mode) begin
					phys_rd_cancel_tgl <= ~phys_rd_cancel_tgl;
					phys_rd_pending    <= 1'b0;
					phys_reading       <= 1'b0;
					phys_done_latched  <= 1'b0;
					phys_verify        <= 1'b0;
					phys_step_busy     <= 1'b0;
					phys_reissue       <= 1'b0;
					// a write as well: DRQ falls (drq_clr), the controller closes the write gate
					// and answers with a done of the old tag, which is ignored
					phys_wr_op         <= 1'b0;
					phys_wr_active     <= 1'b0;
					phys_wr_track_op   <= 1'b0;
					phys_wr_wpterm     <= 1'b0;
					phys_wr_reissue    <= 1'b0;
				end
			end
		end

		// execute command if motor is not supposed to be running or
		// wait for motor spinup to finish
		// MEGA65: in physical mode spin-up and READY are the business of the controller, so
		// motor_spin_up_done does not gate here
		if(busy && (phys_mode ? 1'b1 : motor_spin_up_done) && !step_busy && !delaying) begin

			// ------------------------ TYPE I -------------------------
			if(cmd_type_1) begin
				// MEGA65: in physical mode Type I commands run without READY, as on the real WD1772,
				// which has no READY input. The 1581 DOS answers a disk change with a Step In and a
				// Step Out before it looks at READY, and only a step clears the disk change latch.
				if(!phys_mode && !fd_present) begin
					// no image/disk selected -> send irq after 6 ms
					if (!notready_wait) begin
						delay_cnt <= 16'd6*CLK_EN;
						notready_wait <= 1'b1;
					end else begin
						RNF <= 1'b1;
						busy <= 1'b0;
						irq_set <= 1'b1; // emit irq when command done
					end
				end else
				if (phys_mode && phys_rate_cnt != 0) begin
					// MEGA65: wait for the rate time of the last step (see phys_rate_cnt)
				end else
				// evaluate command
				case (seek_state)
				0: begin
					// restore
					if(cmd[7:4] == 4'b0000) begin
						if (phys_mode ? phys_track0_c : fd_track0) begin
							track_clear_strobe <= 1'b1;
							seek_state <= 2;
						end else if (phys_mode && phys_step_tally == 8'd255) begin
							// MEGA65: as the real WD1772, give up after 255 steps without track 0
							// (no mechanism, broken sensor) with a seek error
							RNF <= 1'b1;
							seek_state <= 3;
						end else begin
							step_dir <= 1'b1;
							seek_state <= 1;
						end
					end

					// seek
					if(cmd[7:4] == 4'b0001) begin
						if (track == step_to) seek_state <= 2;
						else begin
							step_dir <= (step_to < track);
							seek_state <= 1;
						end
					end

					// step
					if(cmd[7:5] == 3'b001) seek_state <= 1;

					// step-in
					if(cmd[7:5] == 3'b010) begin
						step_dir <= 1'b0;
						seek_state <= 1;
					end

					// step-out
					if(cmd[7:5] == 3'b011) begin
						step_dir <= 1'b1;
						seek_state <= 1;
					end
				   end

				// do the step
				1: begin
					if (phys_mode) begin
						// MEGA65: one physical step; its acknowledge (handshake block below) moves
						// seek_state on. The rate time starts with the request. It is loaded 2 short:
						// with state 0 and then 1, the next request comes phys_rate_ticks ticks after
						// this one. (A Step with V = 1 requests its verify one tick early; state 2
						// waits 18 ms for the head to settle anyway.)
						if (!phys_step_busy) begin
							phys_step_outward <= step_dir;          // 1 = toward track 0
							phys_step_req_tgl <= ~phys_step_req_tgl;
							phys_step_busy    <= 1'b1;
							phys_rate_cnt     <= phys_rate_ticks - 20'd2;
							if (phys_step_tally != 8'd255)
								phys_step_tally <= phys_step_tally + 8'd1;
							// update the track register (same U-flag rules as the image path)
							if( (!cmd[6] && !cmd[5]) || ((cmd[6] || cmd[5]) && cmd[4]))
								if (step_dir)
									track_dec_strobe <= 1'b1;
								else
									track_inc_strobe <= 1'b1;
						end
					end else begin
						if (step_dir)
							step_in <= 1'b1;
						else
							step_out <= 1'b1;

						// update the track register if seek/restore or the update flag set
						if( (!cmd[6] && !cmd[5]) || ((cmd[6] || cmd[5]) && cmd[4]))
							if (step_dir)
								track_dec_strobe <= 1'b1;
							else
								track_inc_strobe <= 1'b1;

						step_pulse_cnt <= STEP_PULSE_CLKS - 1'd1;
						step_rate_cnt <= step_rate_clk;

						seek_state <= (!cmd[6] && !cmd[5]) ? 0 : 2; // loop for seek/restore
					end
				   end

				// verify
				2: begin
					if (phys_mode) begin
						if (cmd[2]) begin
							// MEGA65: wait for the head to settle, then send a verify request
							// (the finalize below ends the command)
							if (phys_head_settled_c && !phys_rd_pending && !phys_verify) begin
								phys_rd_op      <= 3'b010;    // RDOP_VERIFY (streams no bytes)
								phys_rd_track   <= track;
								phys_rd_side    <= floppy_side;
								phys_rd_sector  <= sector;
								phys_rd_seq     <= phys_rd_seq + 2'd1;
								phys_rd_req_tgl <= ~phys_rd_req_tgl;
								phys_rd_pending <= 1'b1;
								phys_verify     <= 1'b1;
								phys_rd_start   <= 1'b1;       // re-arm pace, clear pres/lost
							end
						end else
							seek_state <= 3;
					end else begin
						if (cmd[2]) begin
							delay_cnt <= 16'd3*CLK_EN; // TODO: implement verify, now just delay one more step
						end
						seek_state <= 3;
					end
				   end

				// finish
				3: begin
					// MEGA65: in physical mode BUSY stays up for the minimum time (PHYS_T1_MIN_TICKS)
					if (!phys_mode || phys_t1_min_cnt == 14'd0) begin
						busy <= 1'b0;
						irq_set <= 1'b1; // emit irq when command done
						seek_state <= 0;
					end
				   end
				endcase
			end // if (cmd_type_1)

			// ------------------------ TYPE II -------------------------
			if(cmd_type_2 && phys_mode) begin
				// MEGA65: physical Type II. Read Sector sends one read request; the bytes come
				// through the read FIFO. A request ends only with the done of the controller, the
				// WD1772 never gives up on its own (the controller ends a missing READY after 1.1 s
				// and a search after 5 index edges or 1.3 s). Otherwise the controller could still
				// run a request that the WD1772 has dropped, and its result would end the next
				// command. Write Sector is a write request on the same channel, fed through the
				// write FIFO.
				if (cmd[7:5] == 3'b100) begin
					// read sector
					if (!phys_rd_pending && !phys_done_latched && !phys_reissue) begin
						phys_rd_op      <= 3'b000;    // RDOP_READ_SECTOR
						phys_rd_track   <= track;
						phys_rd_side    <= floppy_side;
						phys_rd_sector  <= sector;
						phys_rd_seq     <= phys_rd_seq + 2'd1;
						phys_rd_req_tgl <= ~phys_rd_req_tgl;
						phys_rd_pending <= 1'b1;
						phys_reading    <= 1'b1;
						phys_rd_start   <= 1'b1;
					end
				end else if (cmd[7:5] == 3'b101) begin
					// MEGA65: physical Write Sector. On the first tick check write protect (the real
					// chip samples it at the start of the command), otherwise send the request like
					// a read. Every end of a write keeps BUSY for at least PHYS_T1_MIN_TICKS, so that
					// the ROM sees even an immediate refusal (a real write lasts 17 ms or more).
					if (!phys_rd_pending && !phys_done_latched && !phys_wr_reissue && !phys_wr_wpterm) begin
						phys_t1_min_cnt <= PHYS_T1_MIN_TICKS;
						if (phys_wprot_c) begin
							phys_wr_wpterm     <= 1'b1;   // status bit 6 alone, no request, no DRQ
							phys_wr_wp_l       <= 1'b1;
							phys_dbg_wr_wp_tgl <= ~phys_dbg_wr_wp_tgl;
						end else begin
							phys_rd_op       <= 3'b100;   // WROP_WRITE_SECTOR
							phys_rd_track    <= track;
							phys_rd_side     <= floppy_side;
							phys_rd_sector   <= sector;
							phys_wr_deleted  <= cmd[0];   // a0 = 1 -> DAM F8
							phys_wr_precomp  <= ~cmd[1];  // P  = 0 -> precomp on
							phys_rd_seq      <= phys_rd_seq + 2'd1;
							phys_rd_req_tgl  <= ~phys_rd_req_tgl;
							phys_rd_pending  <= 1'b1;
							phys_wr_op       <= 1'b1;
							phys_wr_active   <= 1'b1;
							phys_wr_track_op <= 1'b0;
						end
					end else if (phys_wr_wpterm && phys_t1_min_cnt == 14'd0) begin
						// WP refusal: minimum busy elapsed -> finish (INTRQ)
						phys_wr_wpterm <= 1'b0;
						busy           <= 1'b0;
						irq_set        <= 1'b1;
					end
				end
			end else
			if(cmd_type_2) begin
				if(!fd_present) begin
					// no image selected -> send irq after 6 ms
					if (!notready_wait) begin
						delay_cnt <= 16'd6*CLK_EN;
						notready_wait <= 1'b1;
					end else begin
						RNF <= 1'b1;
						busy <= 1'b0;
						irq_set <= 1'b1; // emit irq when command done
					end
				end else if (sector_not_found) begin
					busy <= 1'b0;
					irq_set <= 1'b1; // emit irq when command done
					RNF <= 1'b1;
				end else if (cmd[2] && !notready_wait) begin
					// e flag: 15 ms settling delay
					delay_cnt <= 16'd15*CLK_EN;
					notready_wait <= 1'b1;
					// read sector
				end else begin
					if(cmd[7:5] == 3'b100) begin
						if ((sector - SECTOR_BASE[0]) >= fd_spt) begin
							// wait 5 rotations (1 sec) before setting RNF
							sector_not_found <= 1'b1;
							delay_cnt <= 24'd1000 * CLK_EN;
						end else if (sd_io_idle) begin
							case (data_transfer_state)

							2'b00: if (fifo_cpuptr == 0) begin
								// SD Card phase
								sd_card_read <= 1;
								sd_io_idle <= 1'b0;   // MEGA65: mark SD busy in the same cycle (race-free)
								data_transfer_state <= 2'b01;
							end

							2'b01: begin
								// CPU phase
								// we are busy until the right sector header passes under 
								// the head and the sd-card controller indicates the sector
								// is in the fifo
								if(fd_ready && fd_hdr_rise && (fd_sector == sector)) data_transfer_start <= 1'b1;   // MEGA65: header start

								if(data_transfer_done) begin
									data_transfer_state <= 2'b00;
									if (cmd[4]) sector_inc_strobe <= 1'b1; // multiple sector transfer
									else begin
										busy <= 1'b0;
										irq_set <= 1'b1; // emit irq when command done
									end
								end
							end

							default :;
							endcase

						end
					end

					// write sector
					if(cmd[7:5] == 3'b101) begin
						if ((sector - SECTOR_BASE[0]) >= fd_spt) begin
							// wait 5 rotations (1 sec) before setting RNF
							sector_not_found <= 1'b1;
							delay_cnt <= 24'd1000 * CLK_EN;
						end else if (sd_io_idle) begin
							case (data_transfer_state)
							2'b00: begin
								// pre-read phase
									if (SECTOR_SIZE_CODE < 2) begin
										sd_card_read <= 1;
										sd_io_idle <= 1'b0;   // MEGA65: race-free SD-busy (size<2 pre-read only)
									end
									data_transfer_state <= 2'b10;
								end
							2'b10: begin
								// CPU phase
								if (fifo_cpuptr == 0 && fd_ready && fd_sector_hdr && (fd_sector == sector)) data_transfer_start <= 1'b1;
								// MEGA65: the first byte did not come in time (label4): end like the real
								// WD1772, with LOST DATA (set by label4), nothing written and no next
								// sector. Checked before data_transfer_done, so only one of them acts.
								if (data_transfer_abort) begin
									data_transfer_state <= 2'b00;
									busy <= 1'b0;
									irq_set <= 1'b1;
								end
								else if (data_transfer_done) begin
									sd_card_write <= 1;
									sd_io_idle <= 1'b0;   // MEGA65: mark SD busy in the same cycle (race-free)
									data_transfer_state <= 2'b11;
								end
							end

							2'b11: begin
								// SD Card phase
								data_transfer_state <= 2'b00;
								if (cmd[4]) sector_inc_strobe <= 1'b1; // multiple sector transfer
								else begin
									busy <= 1'b0;
									irq_set <= 1'b1; // emit irq when command done
								end
							end

							default: ;
							endcase

						end
					end
				end
			end

			// ------------------------ TYPE III -------------------------
			if(cmd_type_3 && phys_mode) begin
				// MEGA65: physical Type III. Read Address sends a request, the controller pushes the
				// six bytes C, H, R, N, CRC high, CRC low through the read FIFO, and at the end C goes
				// into the sector register. Like Type II it ends only with the done of the controller.
				// Write Track is a write request like Write Sector. Read Track is not supported and
				// ends at once, as in the image path.
				if (cmd[7:4] == 4'b1100) begin
					// read address
					if (!phys_rd_pending && !phys_done_latched) begin
						phys_rd_op      <= 3'b001;    // RDOP_READ_ADDRESS
						phys_rd_track   <= track;
						phys_rd_side    <= floppy_side;
						phys_rd_sector  <= sector;
						phys_rd_seq     <= phys_rd_seq + 2'd1;
						phys_rd_req_tgl <= ~phys_rd_req_tgl;
						phys_rd_pending <= 1'b1;
						phys_reading    <= 1'b1;
						phys_rd_start   <= 1'b1;
					end
				end else if (cmd[7:4] == 4'b1111) begin
					// MEGA65: physical Write Track, with the same checks and minimum BUSY as Write
					// Sector. The controller raises the feed at once and writes from index to index.
					// No 512-byte limit here: DRQ is FIFO room until the done.
					if (!phys_rd_pending && !phys_done_latched && !phys_wr_wpterm) begin
						phys_t1_min_cnt <= PHYS_T1_MIN_TICKS;
						if (phys_wprot_c) begin
							phys_wr_wpterm     <= 1'b1;
							phys_wr_wp_l       <= 1'b1;
							phys_dbg_wr_wp_tgl <= ~phys_dbg_wr_wp_tgl;
						end else begin
							phys_rd_op       <= 3'b101;   // WROP_WRITE_TRACK
							phys_rd_track    <= track;
							phys_rd_side     <= floppy_side;
							phys_rd_sector   <= sector;
							phys_wr_deleted  <= 1'b0;
							phys_wr_precomp  <= ~cmd[1];  // P = 0 -> precomp on
							phys_rd_seq      <= phys_rd_seq + 2'd1;
							phys_rd_req_tgl  <= ~phys_rd_req_tgl;
							phys_rd_pending  <= 1'b1;
							phys_wr_op       <= 1'b1;
							phys_wr_active   <= 1'b1;
							phys_wr_track_op <= 1'b1;
						end
					end else if (phys_wr_wpterm && phys_t1_min_cnt == 14'd0) begin
						phys_wr_wpterm <= 1'b0;
						busy           <= 1'b0;
						irq_set        <= 1'b1;
					end
				end else begin
					// read track: not physically supported -> finish
					busy    <= 1'b0;
					irq_set <= 1'b1;
				end
			end else
			if(cmd_type_3) begin
				if(!fd_present) begin
					// no image selected -> send irq immediately
					RNF <= 1'b1;
					busy <= 1'b0;
					irq_set <= 1'b1; // emit irq when command done
				end else begin
					// read track TODO: fake
					if(cmd[7:4] == 4'b1110) begin
						busy <= 1'b0;
						irq_set <= 1'b1; // emit irq when command done
					end

					// write track TODO: fake
					if(cmd[7:4] == 4'b1111) begin
						busy <= 1'b0;
						irq_set <= 1'b1; // emit irq when command done
					end

					// read address
					if(cmd[7:4] == 4'b1100) begin
						// we are busy until the next setor header passes under the head
						if(fd_ready && fd_hdr_rise)   // MEGA65: header start, see fd_hdr_rise
							data_transfer_start <= 1'b1;

						if(data_transfer_done) begin
							busy <= 1'b0;
							irq_set <= 1'b1; // emit irq when command done
						end
					end
				end
			end
		end

		// ---------------------------------------------------------------------
		// MEGA65: handshakes of physical mode: step acknowledge, done, end of an
		// operation. Runs on every clk8m tick, outside of the execute gate above.
		// A toggle counts when it differs from its *_serviced copy.
		// ---------------------------------------------------------------------
		if (phys_mode) begin
			// one physical STEP acknowledged -> advance the Type-I seek FSM
			if (phys_step_ack_c != phys_step_ack_serviced) begin
				phys_step_ack_serviced <= phys_step_ack_c;
				if (phys_step_busy) begin
					phys_step_busy <= 1'b0;
					// loop for seek/restore (cmd[6:5]==00), else go verify/finish
					seek_state <= (!cmd[6] && !cmd[5]) ? 2'd0 : 2'd2;
				end
			end

			// The controller reports a done: latch the result (phys_rd_done_c_d2, see the
			// synchronizers). The done has to carry the tag of the current request; a cancelled
			// request ends with its own tag. A done with another tag, or with no request pending,
			// is consumed and ignored (phys_dbg_staledone_tgl), so an old result can never end a
			// newer command.
			// Known hole: a reset of the QNICE domain alone in the middle of a request leaves the
			// WD1772 busy. In M2M a QNICE reset always comes with the reset of the core, which
			// clears this engine through floppy_reset.
			if (phys_rd_done_c_d2 != phys_rd_done_serviced) begin
				phys_rd_done_serviced <= phys_rd_done_c_d2;
				if (phys_rd_pending && phys_rd_done_seq_c == phys_rd_seq) begin
					phys_rnf_l <= phys_rd_rnf_c;
					phys_crc_l <= phys_rd_crc_err_c;
					phys_del_l <= phys_rd_deleted_c;
					phys_c_l   <= phys_rd_c_c;
					phys_rd_pending   <= 1'b0;
					phys_done_latched <= 1'b1;
					// an error: no presentation, the drain discards the bytes in the FIFO
					if (phys_rd_rnf_c || phys_rd_crc_err_c)
						phys_reading <= 1'b0;
					// a write stops taking bytes and latches its status. Write protect comes alone
					// (the table at $CD5A turns it together with CRC or RNF into wrong job codes);
					// LOST DATA is the lost level of the writer or RES_LOST_DATA.
					if (phys_wr_op) begin
						phys_wr_active  <= 1'b0;
						phys_wr_clean_l <= (phys_rd_result_c == PHYS_RES_OK) && !phys_wr_lost_c
						                   && !phys_rd_rnf_c && !phys_rd_crc_err_c;
						if (phys_rd_result_c == PHYS_RES_WRITE_PROTECTED) begin
							phys_wr_wp_l <= 1'b1;
							phys_rnf_l   <= 1'b0;
							phys_crc_l   <= 1'b0;
						end else
							phys_wr_lost_l <= phys_wr_lost_c || (phys_rd_result_c == PHYS_RES_LOST_DATA);
					end
				end else begin
					phys_dbg_staledone_tgl <= ~phys_dbg_staledone_tgl;
				end
			end

			// MEGA65: end of a physical read, at disk pace. It comes on the first clk8m tick at
			// which (a) the done has arrived with the right tag, (b) the read FIFO is empty (good
			// bytes presented, the bytes of an error drained unseen) and (c) the pace has run out
			// again without a presentation in this tick. So BUSY outlives the last DRQ by at least
			// one byte time, as on the real chip (and in the image path). The 1581 ROM polls BUSY
			// before DRQ ($CD17) and would otherwise leave the last byte in the register. The end
			// never depends on the CPU: a CPU that is too slow gets LOST DATA, not a hanging WD1772.
			// A verify is a Type I command and waits for the minimum BUSY time as well.
			if (phys_done_latched && !phys_wr_op && phys_byte_empty && phys_pace_cnt == 8'd0
			    && !phys_present_now
			    && (!phys_verify || phys_t1_min_cnt == 14'd0)) begin
				phys_done_latched <= 1'b0;
				phys_reading      <= 1'b0;
				RNF               <= phys_rnf_l;
				phys_dbg_pres_cnt <= phys_pres_cnt;      // diagnostics: bytes presented
				phys_dbg_fin_tgl  <= ~phys_dbg_fin_tgl;  // by the op finalized right here
				if (phys_verify) begin
					// Type-I verify: seek error mirrors RNF; finish the command
					phys_verify <= 1'b0;
					busy        <= 1'b0;
					irq_set     <= 1'b1;
					seek_state  <= 2'd0;
				end else if (cmd[7:5] == 3'b100 && cmd[4] && !phys_rnf_l && !phys_crc_l) begin
					// multiple-sector read: next sector, new request in the next tick.
					// Only a clean result goes on, an error ends the command (else below).
					sector_inc_strobe <= 1'b1;
					phys_reissue      <= 1'b1;
				end else begin
					if (cmd[7:4] == 4'b1100)  // Read Address: WD writes C into sector reg
						phys_set_sector <= 1'b1;
					busy    <= 1'b0;
					irq_set <= 1'b1;
				end
			end

			// The new request of a multiple-sector read (the sector is incremented already), with a
			// new tag; phys_rd_start re-arms the pace and clears LOST DATA and the byte counter.
			// CAUTION: the gate !cmd_rx keeps a Force Interrupt (the only command taken while BUSY)
			// from launching a phantom request on its own tick: its cancel clears phys_reissue only
			// for the next tick. This needs cmd_rx to last two clk8m ticks for a Force Interrupt
			// while BUSY: a finalize in the first tick can set phys_reissue again, and the second
			// tick clears it. Do not shorten cmd_rx to one tick without checking this again.
			if (phys_reissue && !cmd_rx) begin
				phys_reissue    <= 1'b0;
				phys_rd_op      <= 3'b000;    // RDOP_READ_SECTOR
				phys_rd_track   <= track;
				phys_rd_side    <= floppy_side;
				phys_rd_sector  <= sector;    // incremented by sector_inc_strobe last cycle
				phys_rd_seq     <= phys_rd_seq + 2'd1;
				phys_rd_req_tgl <= ~phys_rd_req_tgl;
				phys_rd_pending <= 1'b1;
				phys_reading    <= 1'b1;
				phys_rd_start   <= 1'b1;
			end

			// MEGA65: end of a physical write, on the first clk8m tick at which the done has arrived
			// with the right tag, the writer is idle (the last cell is on the disk) and the minimum
			// BUSY time is over. Status bits 6, 4, 3 and 2 come from the flags latched at the done.
			// A clean Write Sector with m = 1 goes on with the next sector, like the read above.
			if (phys_done_latched && phys_wr_op && !phys_wr_busy_c
			    && phys_t1_min_cnt == 14'd0) begin
				phys_done_latched   <= 1'b0;
				phys_wr_op          <= 1'b0;
				RNF                 <= phys_rnf_l;
				phys_dbg_wr_fin_tgl <= ~phys_dbg_wr_fin_tgl;
				if (!phys_wr_track_op && cmd[7:5] == 3'b101 && cmd[4] && phys_wr_clean_l) begin
					sector_inc_strobe <= 1'b1;
					phys_wr_reissue   <= 1'b1;
				end else begin
					busy    <= 1'b0;
					irq_set <= 1'b1;
				end
			end

			// MEGA65: the new request of a multiple-sector write, with the same !cmd_rx gate as above
			if (phys_wr_reissue && !cmd_rx) begin
				phys_wr_reissue  <= 1'b0;
				phys_t1_min_cnt  <= PHYS_T1_MIN_TICKS;
				phys_rd_op       <= 3'b100;   // WROP_WRITE_SECTOR
				phys_rd_track    <= track;
				phys_rd_side     <= floppy_side;
				phys_rd_sector   <= sector;   // incremented by sector_inc_strobe last tick
				phys_wr_deleted  <= cmd[0];
				phys_wr_precomp  <= ~cmd[1];
				phys_rd_seq      <= phys_rd_seq + 2'd1;
				phys_rd_req_tgl  <= ~phys_rd_req_tgl;
				phys_rd_pending  <= 1'b1;
				phys_wr_op       <= 1'b1;
				phys_wr_active   <= 1'b1;
				phys_wr_track_op <= 1'b0;
			end
		end

		// stop motor if there was no command for 10 index pulses.
		// MEGA65: this block also counts down the spin-up (status bit 5 of Type I) and fires the
		// interrupt of a Force Interrupt on index; in physical mode with the index of the mechanism.
		indexD <= fd_index_eff;
		if(indexD && !fd_index_eff) begin
			irq_at_index <= 1'b0;
			if (irq_at_index) irq_set <= 1'b1;

			// let motor timeout run once fdc is not busy anymore
			if(!busy && motor_spin_up_done) begin
				if(motor_timeout_index != 0)
					motor_timeout_index <= motor_timeout_index - 4'd1;
				else if(motor_on)
					motor_timeout_index <= MOTOR_IDLE_COUNTER;

				if(motor_timeout_index == 1)
					motor_on <= 1'b0;
			end

			if(motor_spin_up_sequence != 0)
				motor_spin_up_sequence <= motor_spin_up_sequence - 4'd1;
		end
		if(busy) motor_timeout_index <= 0;
	end
end

// floppy delivers data at a floppy generated rate (usually 250kbit/s), so the start and stop
// signals need to be passed forth and back from cpu clock domain to floppy data clock domain
// MEGA65: data_transfer_start and data_transfer_done are declared above.

// ==================================== FIFO ==================================

// 0.5/1 kB buffer used to receive a sector as fast as possible from from the io
// controller. The internal transfer afterwards then runs at 250000 Bit/s
// MEGA65: fifo_cpuptr and s_odd are declared above.
reg  [9:0] fifo_cpuptr_adj;
wire [7:0] fifo_q;
reg  [9:0] fifo_sdptr;
reg  [7:0] data_in;
reg        data_in_strobe;

always @(*) begin
	if (SECTOR_SIZE_CODE == 3)
		fifo_sdptr = { s_odd, sd_buff_addr };
	else
		fifo_sdptr = { 1'b0, sd_buff_addr };

	if (SECTOR_SIZE_CODE == 1)
		fifo_cpuptr_adj = { 1'b0, sector[0], fifo_cpuptr[7:0] };
	else
		fifo_cpuptr_adj = fifo_cpuptr[9:0];
end

// MEGA65: the FIFO has two clocks. Port A (SD card side) runs on clk_sys like vdrives.vhd, port B
// (drive side) on clkcpu. The dual-port RAM carries the data across the clock domains.
fdc1772_dpram #(8, 10) fifo
(
	.clock_a(clk_sys),
	.address_a(fifo_sdptr),
	.data_a(sd_dout),
	.wren_a(sd_dout_strobe & sd_ack),
	.q_a(sd_din),

	.clock_b(clkcpu),
	.address_b(fifo_cpuptr_adj),
	.data_b(data_in),
	.wren_b(data_in_strobe),
	.q_b(fifo_q)
);

// ------------------ SD card control ------------------------
//
// MEGA65: the SD request state machine (label3) runs on clk_sys, the clock of vdrives.vhd, as in
// c1541_track.sv. So sd_rd, sd_wr, sd_lba, sd_ack and sd_buff_* are all in the clock domain of
// vdrives.vhd. The command state machine (label2, clkcpu) hands over like this:
//   request:  the pulses sd_card_read and sd_card_write become toggles, synchronized into clk_sys
//   done:     sd_done_tgl goes back to clkcpu and sets sd_io_idle of label2
//   sd_lba:   latched here from sd_lba_comb
// The reset term (floppy_reset, synchronized) clears sd_rd and sd_wr after an unmount in the middle
// of a transfer; the state machine of MiSTer has none and could leave sd_rd set.
localparam SD_IDLE = 0;
localparam SD_READ = 1;
localparam SD_WRITE = 2;

reg [1:0] sd_state = SD_IDLE;
// MEGA65: sd_card_write and sd_card_read are declared above.

// clkcpu: the request pulses of label2 become toggles, which can cross into clk_sys (a pulse of
// one cycle could be missed)
reg sd_rd_req_tgl = 1'b0;
reg sd_wr_req_tgl = 1'b0;
always @(posedge clkcpu) begin : label_sdreq
	reg sd_card_readD, sd_card_writeD;
	sd_card_readD  <= sd_card_read;
	sd_card_writeD <= sd_card_write;
	if (~sd_card_readD  & sd_card_read)  sd_rd_req_tgl <= ~sd_rd_req_tgl;
	if (~sd_card_writeD & sd_card_write) sd_wr_req_tgl <= ~sd_wr_req_tgl;
end

// request toggles + reset synchronized INTO clk_sys; done toggle synchronized BACK to clkcpu
wire sd_rd_req_s, sd_wr_req_s, floppy_reset_s;
reg  sd_done_tgl = 1'b0;
// MEGA65: sd_done_tgl_c is declared above.
iecdrv_sync sd_rdreq_sync (clk_sys, sd_rd_req_tgl, sd_rd_req_s);
iecdrv_sync sd_wrreq_sync (clk_sys, sd_wr_req_tgl, sd_wr_req_s);
iecdrv_sync sd_frst_sync  (clk_sys, floppy_reset,  floppy_reset_s);
iecdrv_sync sd_done_sync  (clkcpu,  sd_done_tgl,   sd_done_tgl_c);

always @(posedge clk_sys) begin : label3
	reg sd_ackD;
	reg sd_rd_req_sD, sd_wr_req_sD;

	sd_ackD      <= sd_ack;
	sd_rd_req_sD <= sd_rd_req_s;
	sd_wr_req_sD <= sd_wr_req_s;
	if (sd_ack) {sd_rd, sd_wr} <= 0;

	case (sd_state)
	SD_IDLE:
	begin
		s_odd <= 1'b0;
		if (sd_rd_req_s ^ sd_rd_req_sD) begin
			sd_rd[fdn] <= 1;
			sd_lba     <= sd_lba_comb;
			sd_state   <= SD_READ;
		end
		else if (sd_wr_req_s ^ sd_wr_req_sD) begin
			sd_wr[fdn] <= 1;
			sd_lba     <= sd_lba_comb;
			sd_state   <= SD_WRITE;
		end
	end

	SD_READ:
	if (sd_ackD & ~sd_ack) begin
		if (s_odd || SECTOR_SIZE_CODE != 3) begin
			sd_state    <= SD_IDLE;
			sd_done_tgl <= ~sd_done_tgl;
		end else begin
			s_odd      <= 1;
			sd_rd[fdn] <= 1;
			sd_lba     <= sd_lba_comb;   // re-sample for the odd half-sector (size code 3)
		end
	end

	SD_WRITE:
	if (sd_ackD & ~sd_ack) begin
		if (s_odd || SECTOR_SIZE_CODE != 3) begin
			sd_state    <= SD_IDLE;
			sd_done_tgl <= ~sd_done_tgl;
		end else begin
			s_odd      <= 1;
			sd_wr[fdn] <= 1;
			sd_lba     <= sd_lba_comb;
		end
	end

	default: ;
	endcase

	if (!floppy_reset_s) begin
		sd_rd    <= 0;
		sd_wr    <= 0;
		sd_state <= SD_IDLE;
		s_odd    <= 1'b0;
	end
end

// -------------------- CPU data read/write -----------------------
reg data_in_valid;

function [15:0] crc;
	input [15:0] curcrc;
	input  [7:0] val;
	reg    [3:0] i;
	begin
		crc = {curcrc[15:8] ^ val, 8'h00};
		for (i = 0; i < 8; i=i+1'd1) begin
			if(crc[15]) begin
				crc = crc << 1;
				crc = crc ^ 16'h1021;
			end
			else crc = crc << 1;
		end
		crc = {curcrc[7:0] ^ crc[15:8], crc[7:0]};
	end
endfunction

always @(posedge clkcpu) begin : label4
	reg        data_transfer_startD;
	reg [10:0] data_transfer_cnt;
	reg [15:0] crcval;
	reg        crc_en;

	crc_en <= 0;
	if(crc_en) crcval <= crc(crcval, data_out);

	// MEGA65: in physical mode the data register reads back what was written into it, as on the
	// real WD1772: the 1581 ROM checks that at power-on. Image mode keeps data_in (the previous
	// value here, data_in is written on the same edge), on which loading D81 images depends.
	// tb_fdc1772_image_golden.sv guards that.
	if (cpu_we && cpu_addr == FDC_REG_DATA) begin
		data_out <= phys_mode ? cpu_din : data_in;
		data_in_valid <= 1;
	end

	// reset fifo read pointer on reception of a new command or 
	// when multi-sector transfer increments the sector number
	if(cmd_rx || sector_inc_strobe) begin
		data_in_valid <= 0;
		data_transfer_cnt <= 0;
		fifo_cpuptr <= 0;
		wr_first_wait <= 1'b0;      // MEGA65: end a pending wait for the first byte
	end

	drq_set <= 1'b0;

	// MEGA65: physical write, DRQ is room in the FIFO (phys_wr_drq_ok, drq_clr)
	if (phys_wr_drq_ok) drq_set <= 1'b1;

	// MEGA65: physical read, presentation of the bytes (only after a clean done, see
	// phys_present_now). Every PHYS_PACE_TICKS (31.5 us) the head of the read FIFO goes into the
	// data register and DRQ rises. A byte that was not fetched yet is overwritten and LOST DATA is
	// set. The pace starts expired, so the first byte comes as soon as it is there, and the pace
	// runs from the last real presentation. The read side of the FIFO is on clkcpu, no sync needed.
	phys_byte_rd_en <= 1'b0;
	if (phys_cmd_clear || phys_rd_start) phys_lost_l <= 1'b0;
	if (phys_rd_start) begin
		phys_pace_cnt <= 8'd0;
		phys_pres_cnt <= 11'd0;
	end else if (clk8m_en) begin
		if (phys_present_now) begin
			data_out        <= phys_byte_data;
			phys_byte_rd_en <= 1'b1;
			drq_set         <= 1'b1;
			phys_pace_cnt   <= PHYS_PACE_TICKS - 8'd1;
			if (phys_pres_cnt != 11'h7FF)
				phys_pres_cnt <= phys_pres_cnt + 11'd1;
			if (drq) begin
				// previous byte never consumed -> real-WD1772 LOST DATA
				phys_lost_l       <= 1'b1;
				phys_dbg_lost_tgl <= ~phys_dbg_lost_tgl;
			end
		end else if (phys_pace_cnt != 8'd0)
			phys_pace_cnt <= phys_pace_cnt - 8'd1;
	end

	// MEGA65: while no read presents bytes, the drain pops and discards what is in the read FIFO:
	// what is left of a cancelled or failed read (Force Interrupt, disk change, reset, CRC error).
	// The controller pushes only while a read runs, and phys_reading spans that, so the drain never
	// eats good data, and every request starts with an empty FIFO. Presentation and drain exclude
	// each other through phys_reading. The drain also runs while a done is latched: a stray byte
	// after a verify would otherwise have no way out (presentation needs phys_reading, the finalize
	// an empty FIFO) and BUSY would hang for ever.
	if (phys_mode && !phys_reading && !phys_byte_empty) begin
		phys_byte_rd_en <= 1'b1;
		if (!phys_draining) phys_dbg_drain_tgl <= ~phys_dbg_drain_tgl;
		phys_draining <= 1'b1;
	end else
		phys_draining <= 1'b0;

	if (clk8m_en) data_transfer_done <= 0;
	if (clk8m_en) data_transfer_abort <= 1'b0;   // MEGA65: same lifetime as data_transfer_done
	data_transfer_startD <= data_transfer_start;
	// received request to read data
	if(~data_transfer_startD & data_transfer_start) begin

		// read_address command has 6 data bytes
		if(cmd[7:4] == 4'b1100) begin
			crcval <= 16'hB230;
			data_transfer_cnt <= 11'd6+11'd1;
		end

		// read sector has SECTOR_SIZE data bytes, starting at the next byte clock
		if(cmd[7:5] == 3'b100)
			data_transfer_cnt <= SECTOR_SIZE + 1'd1;

		// write sector asserts drq earlier to fill up the data register in time
		//
		// MEGA65: image mode follows the real WD1772 here (MJoergen/C64MEGA65#248). The chip raises
		// DRQ after the ID field and counts off the gap (22 byte times in MFM); if the CPU has not
		// loaded the data register by then, the command ends with LOST DATA and nothing is written.
		// The data field starts with the byte clock after the data register was loaded (below).
		// MiSTer starts it at the next byte clock and writes whatever the register holds, which
		// shifts the sectors of the 1581 DOS by one byte (it needs about 37 us for its first byte).
		// data_transfer_start comes from the image path only; the phys_mode branch keeps the MiSTer code.
		if(cmd[7:5] == 3'b101) begin
			drq_set <= !data_in_valid;
			if (phys_mode) data_transfer_cnt <= SECTOR_SIZE + 1'd1;
			else begin
				data_transfer_cnt <= 11'd0;   // no older transfer may overlap the wait
				wr_first_wait     <= 1'b1;
				wr_first_grace    <= WR_FIRST_GRACE;
			end
		end
	end

	// advance fifo pointer when the write sector data consumed
	data_in_strobe <= 1'b0;
	if(cmd[7:5] == 3'b101 && data_in_strobe) fifo_cpuptr <= fifo_cpuptr + 1'd1;

	if(fd_dclk_en) begin
		// MEGA65: image mode Write Sector waits for the first byte
		if (wr_first_wait && !cmd_rx) begin
			if (data_in_valid) begin
				// data register loaded: the data field starts with the next byte clock
				wr_first_wait     <= 1'b0;
				data_transfer_cnt <= SECTOR_SIZE + 1'd1;
			end else if (wr_first_grace == 0) begin
				// allowance elapsed without a byte: terminate like the real chip (label2)
				wr_first_wait       <= 1'b0;
				data_lost           <= 1'b1;
				data_transfer_abort <= 1'b1;
			end else
				wr_first_grace <= wr_first_grace - 1'd1;
		end
		if(data_transfer_cnt != 0) begin
			if(data_transfer_cnt != 1) begin
				if (drq) data_lost <= 1'b1;   // MEGA65: sticky, see the cmd_rx clear below
				// raise drq, except when the last byte is already taken from the CPU for write
				if (cmd[7:5] != 3'b101 || data_transfer_cnt != 2) drq_set <= 1'b1;

				// read_address
				if(cmd[7:4] == 4'b1100) begin
					case(data_transfer_cnt)
						7: begin data_out <= fd_track; crc_en <= 1; end
						6: begin data_out <= { 7'b0000000, (INVERT_HEAD_RA != 0) ^ floppy_side }; crc_en <= 1; end
						5: begin data_out <= fd_sector; crc_en <= 1; end
						4: begin data_out <= SECTOR_SIZE_CODE[1:0]; crc_en <= 1; end // TODO: sec size 0=128, 1=256, 2=512, 3=1024
						3: data_out <= crcval[15:8];
						2: data_out <= crcval[7:0];
					endcase // case (data_read_cnt)
				end

				// read sector
				if(cmd[7:5] == 3'b100 && fifo_cpuptr != SECTOR_SIZE) begin
					data_out <= fifo_q;
					fifo_cpuptr <= fifo_cpuptr + 1'd1;
				end
				// write sector
				if(cmd[7:5] == 3'b101 && fifo_cpuptr != SECTOR_SIZE) begin
					data_in_strobe <= 1;
					data_in_valid <= 0;
				end

			end

			// count down and stop after last byte
			data_transfer_cnt <= data_transfer_cnt - 11'd1;
			if(data_transfer_cnt == 1)
				data_transfer_done <= 1'b1;
		end
	end

	// MEGA65: LOST DATA belongs to the command, as on the real chip: cleared when a Type I, II or
	// III command is accepted, then sticky (MiSTer rewrites it at every byte clock, so an early slip
	// in a sector reads back clean). Force Interrupt leaves it alone. This comes after the byte-clock
	// block, so that a command accepted in the same cycle starts clean.
	if (cmd_rx && !cmd_type_4) data_lost <= 1'b0;

	// MEGA65: reset of the first-byte state (the last assignment wins)
	if (!floppy_reset) begin
		wr_first_wait       <= 1'b0;
		data_transfer_abort <= 1'b0;
		data_lost           <= 1'b0;
	end
end

// the status byte
// MEGA65: in physical mode the bits come from the controller (synchronized levels, latched result
// flags); with phys_mode = 0 every bit is the one of MiSTer. For the write commands bit 6 is the
// write protect result of the write (always alone), and bit 2 includes the LOST DATA of the write.
wire [7:0] status = { (MODEL == 1 || MODEL == 3) ? !floppy_ready : (phys_mode ? phys_motor_on_c : motor_on),
		      phys_mode ? ( ((cmd[7:5] == 3'b101) || (cmd[7:4] == 4'b1111)) ? phys_wr_wp_l
		                    : (cmd_type_1 ? phys_wprot_c : 1'b0) )
		                : ((cmd[7:5] == 3'b101 || cmd[7:4] == 4'b1111 || cmd_type_1) && fd_writeprot), // wrprot (only for write!)
		      cmd_type_1 ? motor_spin_up_done : ((phys_mode && cmd[7:5] == 3'b100) ? phys_del_l : 1'b0), // data mark / deleted
		      // seek error / record not found. MEGA65: in physical mode RNF is suppressed while
		      // the CRC bit is set: the 1581 DOS turns CRC and RNF together into "success"
		      // (its table at $CD5A), CRC alone into error 23.
		      phys_mode ? (RNF & ~phys_crc_l) : RNF,
		      phys_mode ? phys_crc_l : 1'b0,       // crc error (real in phys_mode)
		      // track0 (Type I) / lost data. MEGA65: in physical mode a byte was overwritten
		      // before the CPU fetched it, or a byte of a write came too late.
		      cmd_type_1 ? (phys_mode ? phys_track0_c : fd_track0)
		                 : (phys_mode ? (phys_lost_l | phys_wr_lost_l) : data_lost),
		      cmd_type_1 ? (phys_mode ? ~phys_index_c : ~fd_index) : drq,       // index mark/drq
		      busy } /* synthesis keep */;

// MEGA65: track, sector, data_out, step_dir, data_lost, cmd, cmd_rx, the FDC_REG_* and the
// cmd_type_* wires are declared at the top.
assign cmd_type_1 = (cmd[7] == 1'b0);
assign cmd_type_2 = (cmd[7:6] == 2'b10);
assign cmd_type_3 = (cmd[7:5] == 3'b111) || (cmd[7:4] == 4'b1100);
assign cmd_type_4 = (cmd[7:4] == 4'b1101);

// CPU register read
always @(*) begin
	cpu_dout = 8'h00;

	if(cpu_sel && cpu_rw) begin
		case(cpu_addr)
			FDC_REG_CMDSTATUS: cpu_dout = status;
			FDC_REG_TRACK:     cpu_dout = track;
			FDC_REG_SECTOR:    cpu_dout = sector;
			FDC_REG_DATA:      cpu_dout = data_out;
		endcase
	end
end

// cpu register write
// MEGA65: cmd_rx is declared above.
reg cmd_rx_i;

always @(posedge clkcpu) begin
	if(!floppy_reset) begin
		// clear internal registers
		cmd <= 8'h00;
		track <= 8'h00;
		sector <= 8'h00;

		// reset state machines and counters
		cmd_rx_i <= 1'b0;
		cmd_rx <= 1'b0;
	end else begin

		// cmd_rx is delayed to make sure all signals (the cmd!) are stable when
		// cmd_rx is evaluated
		cmd_rx <= cmd_rx_i;

		// command reception is ack'd by fdc going busy
		if((!cmd_type_4 && busy) || (clk8m_en && cmd_type_4 && !busy)) cmd_rx_i <= 1'b0;

		// only react if stb just raised
		if(cpu_we) begin
			if(cpu_addr == FDC_REG_CMDSTATUS) begin       // command register
				// MEGA65: in physical mode a command write while BUSY is ignored unless it is
				// Force Interrupt, as on the real WD1772 (image mode keeps the MiSTer behavior)
				if (phys_mode && busy && cpu_din[7:4] != 4'b1101) begin
					phys_dbg_busycmd_tgl <= ~phys_dbg_busycmd_tgl;
				end else begin
				cmd <= cpu_din;
				cmd_rx_i <= 1'b1;
				// ------------- TYPE I commands -------------
				if(cpu_din[7:4] == 4'b0000) begin               // RESTORE
					step_to <= 8'd0;
					track <= 8'hff;
				end

				if(cpu_din[7:4] == 4'b0001) begin               // SEEK
					step_to <= data_in;
				end

				if(cpu_din[7:5] == 3'b001) begin                // STEP
				end

				if(cpu_din[7:5] == 3'b010) begin                // STEP-IN
				end

				if(cpu_din[7:5] == 3'b011) begin                // STEP-OUT
				end

				// ------------- TYPE II commands -------------
				if(cpu_din[7:5] == 3'b100) begin                // read sector
				end

				if(cpu_din[7:5] == 3'b101) begin                // write sector
				end

				// ------------- TYPE III commands ------------
				if(cpu_din[7:4] == 4'b1100) begin               // read address
				end

				if(cpu_din[7:4] == 4'b1110) begin               // read track
				end

				if(cpu_din[7:4] == 4'b1111) begin               // write track
				end

				// ------------- TYPE IV commands -------------
				if(cpu_din[7:4] == 4'b1101) begin               // force intrerupt
				end
				end // MEGA65: end of the branch above
			end

			if(cpu_addr == FDC_REG_TRACK)                    // track register
				track <= cpu_din;

			if(cpu_addr == FDC_REG_SECTOR)                   // sector register
				sector <= cpu_din;

			if(cpu_addr == FDC_REG_DATA) begin               // data register
				data_in <= cpu_din;
			end
		end

		if (sector_inc_strobe) sector <= sector + 1'd1;
		if (track_inc_strobe) track <= track + 1'd1;
		if (track_dec_strobe) track <= track - 1'd1;
		if (track_clear_strobe) track <= 8'd0;
		// MEGA65: Read Address writes the track byte C of the ID into the sector register
		// (WD1772 data sheet)
		if (phys_set_sector) sector <= phys_c_l;
	end
end

endmodule

// MEGA65: dual-port RAM with two clocks (MiSTer has one): port A on clk_sys, port B on clkcpu.
// Vivado infers a true dual-port BRAM.
module fdc1772_dpram #(parameter DATAWIDTH=8, ADDRWIDTH=9)
(
	input                   clock_a,
	input   [ADDRWIDTH-1:0] address_a,
	input   [DATAWIDTH-1:0] data_a,
	input                   wren_a,
	output reg [DATAWIDTH-1:0] q_a,

	input                   clock_b,
	input   [ADDRWIDTH-1:0] address_b,
	input   [DATAWIDTH-1:0] data_b,
	input                   wren_b,
	output reg [DATAWIDTH-1:0] q_b
);

reg [DATAWIDTH-1:0] ram[0:(1<<ADDRWIDTH)-1];

always @(posedge clock_a) begin
	if(wren_a) begin
		ram[address_a] <= data_a;
		q_a <= data_a;
	end else begin
		q_a <= ram[address_a];
	end
end

always @(posedge clock_b) begin
	if(wren_b) begin
		ram[address_b] <= data_b;
		q_b <= data_b;
	end else begin
		q_b <= ram[address_b];
	end
end

endmodule
