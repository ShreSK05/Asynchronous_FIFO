`timescale 1ns / 1ps
// ============================================================================
// Self-checking testbench for fifo_controller (async FIFO, 8-bit, 64 entries)
//   - Scoreboard with reference queue model
//   - Directed tests + constrained-random test
//   - Procedural checkers (flags, overflow, underflow, reset)
//   - Functional coverage (manual bins, works on every simulator)
//   - Optional: covergroup + SVA   -> compile with +define+FULL_SV
// ============================================================================
`define ERR(msg) begin errors = errors + 1; if (errors <= 20) $display msg; end

module tb_async_fifo;

  // ---------------- DUT signals ----------------
  reg        write_clk;
  reg        write_rst, read_rst;
  reg        write_en, read_en;
  reg  [7:0] write_data;
  wire [6:0] seg;
  wire [7:0] read_data;
  wire       dp;
  wire [3:0] an;
  wire       full, empty;

  fifo_controller dut (
    .write_clk(write_clk), .write_rst(write_rst), .read_rst(read_rst),
    .write_en(write_en),   .read_en(read_en),     .write_data(write_data),
    .seg(seg), .read_data(read_data), .dp(dp), .an(an),
    .full(full), .empty(empty)
  );

  // read clock is generated INSIDE the DUT (write_clk / 12)
  wire read_clk = dut.read_clk;

  localparam DEPTH = 63;   // usable depth: 6-bit pointers, one slot kept free

  // ---------------- write clock: 100 MHz ----------------
  initial write_clk = 0;
  always #5 write_clk = ~write_clk;

  // ---------------- scoreboard ----------------
  reg [7:0] model_q [$];
  integer   errors     = 0;
  integer   checks     = 0;
  integer   wr_accept  = 0;
  integer   rd_accept  = 0;
  integer   wr_blocked = 0;  // write attempted while full
  integer   rd_blocked = 0;  // read attempted while empty

  // WRITE monitor: sample pre-edge values at posedge write_clk
  always @(posedge write_clk) begin
    if (!write_rst && write_en) begin
      if (!full) begin
        model_q.push_back(write_data);
        wr_accept = wr_accept + 1;
      end else begin
        wr_blocked = wr_blocked + 1;
      end
    end
  end

  // READ monitor: sample pre-edge values at posedge read_clk, check data after edge
  reg [7:0] exp_data;
  reg       do_pop;
  always @(posedge read_clk) begin
    if (!read_rst && read_en) begin
      if (!empty) begin
        if (model_q.size() == 0) begin
          `ERR(("[%0t] ERROR UNDERFLOW: DUT popped but model is empty", $time))
        end else begin
          exp_data = model_q.pop_front();
          rd_accept = rd_accept + 1;
          #1;
          checks = checks + 1;
          if (read_data !== exp_data) begin
            `ERR(("[%0t] ERROR DATA MISMATCH: expected %02h got %02h", $time, exp_data, read_data))
          end
        end
      end else begin
        rd_blocked = rd_blocked + 1;
      end
    end
  end

  // ---------------- checker: no state change on blocked ops ----------------
  // wptr must not move when write attempted while full; rptr must not move when empty
  reg [5:0] wptr_prev, rptr_prev;
  reg       wblk, rblk;
  always @(posedge write_clk) begin
    wptr_prev <= dut.wptr_bin;
    wblk      <= (write_en && full && !write_rst);
  end
  always @(posedge read_clk) begin
    rptr_prev <= dut.rptr_bin;
    rblk      <= (read_en && empty && !read_rst);
  end
  always @(negedge write_clk) if (wblk && dut.wptr_bin !== wptr_prev) begin
    `ERR(("[%0t] ERROR OVERFLOW: wptr moved while full", $time)) end
  always @(negedge read_clk)  if (rblk && dut.rptr_bin !== rptr_prev) begin
    `ERR(("[%0t] ERROR UNDERFLOW: rptr moved while empty", $time)) end

  // level check: model never exceeds DEPTH
  reg ovf_reported = 0;
  always @(posedge write_clk) if (model_q.size() > DEPTH && !ovf_reported) begin
    ovf_reported = 1;
    `ERR(("[%0t] ERROR FULL FLAG: model holds %0d entries (> DEPTH %0d); wptr=%0d rptr_sync=%0d full=%b",
             $time, model_q.size(), DEPTH, dut.wptr_bin, dut.rptr_bin_sync, full))
  end

  // ================== FUNCTIONAL COVERAGE (manual bins) ==================
  reg cov_empty_seen, cov_full_seen, cov_wr_when_full, cov_rd_when_empty;
  reg cov_simul_rw, cov_wptr_wrap, cov_rptr_wrap, cov_reset_with_data;
  reg cov_d00, cov_dFF, cov_dAA, cov_d55;
  reg cov_lvl_empty, cov_lvl_low, cov_lvl_mid, cov_lvl_high, cov_lvl_full;
  reg [5:0] wp_last, rp_last;
  integer lvl;

  initial begin
    cov_empty_seen=0; cov_full_seen=0; cov_wr_when_full=0; cov_rd_when_empty=0;
    cov_simul_rw=0; cov_wptr_wrap=0; cov_rptr_wrap=0; cov_reset_with_data=0;
    cov_d00=0; cov_dFF=0; cov_dAA=0; cov_d55=0;
    cov_lvl_empty=0; cov_lvl_low=0; cov_lvl_mid=0; cov_lvl_high=0; cov_lvl_full=0;
  end

  always @(posedge write_clk) if (!write_rst) begin
    if (empty) cov_empty_seen = 1;
    if (full)  cov_full_seen  = 1;
    if (write_en &&  full) cov_wr_when_full = 1;
    if (write_en && read_en && !full && !empty) cov_simul_rw = 1;
    if (write_en && !full) begin
      if (write_data == 8'h00) cov_d00 = 1;
      if (write_data == 8'hFF) cov_dFF = 1;
      if (write_data == 8'hAA) cov_dAA = 1;
      if (write_data == 8'h55) cov_d55 = 1;
    end
    if (wp_last == 6'd63 && dut.wptr_bin == 6'd0) cov_wptr_wrap = 1;
    wp_last = dut.wptr_bin;
    lvl = model_q.size();
    if      (lvl == 0)            cov_lvl_empty = 1;
    else if (lvl <= 15)           cov_lvl_low   = 1;
    else if (lvl <= 47)           cov_lvl_mid   = 1;
    else if (lvl <  DEPTH)        cov_lvl_high  = 1;
    else                          cov_lvl_full  = 1;
  end
  always @(posedge read_clk) if (!read_rst) begin
    if (read_en && empty) cov_rd_when_empty = 1;
    if (rp_last == 6'd63 && dut.rptr_bin == 6'd0) cov_rptr_wrap = 1;
    rp_last = dut.rptr_bin;
  end

  // ---------------- stimulus helpers ----------------
  task do_reset;
    begin
      if (model_q.size() > 0) cov_reset_with_data = 1;
      write_en = 0; read_en = 0;
      #1 write_rst = 1; read_rst = 1;
      repeat (4) @(posedge write_clk);
      #1 write_rst = 0; read_rst = 0;
      model_q.delete();
      repeat (30) @(posedge write_clk);      // let synchronizers/flags settle
      if (empty !== 1'b1 || full !== 1'b0) begin
        `ERR(("[%0t] ERROR RESET: empty=%b full=%b after reset", $time, empty, full))
      end
    end
  endtask

  task write_burst(input integer n, input integer mode); // mode 0=random, 1=incrementing
    integer i;
    begin
      for (i = 0; i < n; i = i + 1) begin
        @(negedge write_clk);
        write_en   = 1;
        write_data = (mode == 1) ? (i[7:0] + 8'h01) : $urandom;
      end
      @(negedge write_clk); write_en = 0;
    end
  endtask

  task read_burst(input integer n);
    integer i;
    begin
      for (i = 0; i < n; i = i + 1) begin
        @(negedge read_clk);
        read_en = 1;
      end
      @(negedge read_clk); read_en = 0;
    end
  endtask

  task drain;  // read until the model is empty (bounded, recovers via reset on failure)
    integer guard;
    begin
      guard = 0;
      while (model_q.size() > 0 && guard < 40) begin read_burst(8); guard = guard + 1; end
      if (model_q.size() > 0) begin
        `ERR(("ERROR DRAIN: DUT reports empty but model still holds %0d entries - resetting to recover", model_q.size()))
        do_reset;
      end
      repeat (4) @(negedge read_clk);
    end
  endtask

  // ---------------- tests ----------------
  integer k, n_before;
  initial begin
    write_clk = 0; write_en = 0; read_en = 0; write_data = 0;
    write_rst = 0; read_rst = 0;
    #1;
    do_reset;
    $display("\n=== TEST 1: reset state ===");
    if (empty === 1 && full === 0) $display("PASS: empty=1 full=0 after reset");

    $display("\n=== TEST 2: basic write then read (8 entries) ===");
    write_burst(8, 1);
    repeat (20) @(posedge write_clk);
    drain;

    $display("\n=== TEST 3: underflow (read from empty FIFO) ===");
    read_burst(5);
    $display("blocked reads so far: %0d", rd_blocked);

    $display("\n=== TEST 4a: fill from fresh reset (wptr=0, rptr=0) + overflow attempts ===");
    do_reset;
    n_before = wr_accept;
    write_burst(80, 0);                    // 80 attempts into a 63-deep FIFO
    repeat (30) @(posedge write_clk);
    $display("accepted writes: %0d (expected %0d)", wr_accept - n_before, DEPTH);
    if (wr_accept - n_before != DEPTH)
      `ERR(("ERROR FULL FLAG: accepted %0d writes, expected %0d", wr_accept - n_before, DEPTH))
    if (full !== 1'b1)
      `ERR(("ERROR FULL FLAG: full not asserted after filling"))
    drain;
    if (empty !== 1'b1)
      `ERR(("ERROR EMPTY FLAG: empty not asserted after drain"))

    $display("\n=== TEST 4b: fill again with pointers at a non-zero offset ===");
    write_burst(8, 1);  repeat (20) @(posedge write_clk);  drain;
    n_before = wr_accept;
    write_burst(80, 0);
    repeat (30) @(posedge write_clk);
    $display("accepted writes: %0d (expected %0d)", wr_accept - n_before, DEPTH);
    if (wr_accept - n_before != DEPTH)
      `ERR(("ERROR FULL FLAG: accepted %0d writes, expected %0d", wr_accept - n_before, DEPTH))
    drain;

    $display("\n=== TEST 5: pointer wrap-around (3 x 40 write/read) ===");
    for (k = 0; k < 3; k = k + 1) begin
      write_burst(40, 0);
      repeat (20) @(posedge write_clk);
      drain;
    end

    $display("\n=== TEST 6: simultaneous read and write ===");
    write_burst(10, 0);
    repeat (20) @(posedge write_clk);
    fork
      write_burst(100, 0);
      read_burst(20);
    join
    repeat (20) @(posedge write_clk);
    drain;

    $display("\n=== TEST 7: reset while FIFO holds data ===");
    write_burst(20, 0);
    repeat (20) @(posedge write_clk);
    do_reset;

    $display("\n=== TEST 8: special data patterns ===");
    @(negedge write_clk); write_en = 1; write_data = 8'h00;
    @(negedge write_clk);                write_data = 8'hFF;
    @(negedge write_clk);                write_data = 8'hAA;
    @(negedge write_clk);                write_data = 8'h55;
    @(negedge write_clk); write_en = 0;
    repeat (20) @(posedge write_clk);
    drain;

    $display("\n=== TEST 9: constrained-random traffic (6000 write cycles) ===");
    fork
      begin : wr_rand
        integer i, duty;
        duty = 10;
        for (i = 0; i < 6000; i = i + 1) begin
          @(negedge write_clk);
          if (i % 300 == 0) duty = 2 + ($urandom % 30);   // re-pick write duty 2..31 %
          write_en   = ($urandom % 100) < duty;
          write_data = $urandom;
        end
        @(negedge write_clk); write_en = 0;
      end
      begin : rd_rand
        integer j;
        for (j = 0; j < 500; j = j + 1) begin
          @(negedge read_clk);
          read_en = ($urandom % 100) < 70;                // 70 % read duty
        end
        @(negedge read_clk); read_en = 0;
      end
    join
    repeat (20) @(posedge write_clk);
    drain;

    // ---------------- final report ----------------
    #200;
    $display("\n==================== SUMMARY ====================");
    $display("Writes accepted: %0d | Reads accepted: %0d | Data checks: %0d", wr_accept, rd_accept, checks);
    $display("Blocked writes (full): %0d | Blocked reads (empty): %0d", wr_blocked, rd_blocked);
    report_coverage;
    report_covergroups;
    if (errors == 0) $display("RESULT: ALL TESTS PASSED (0 errors)");
    else             $display("RESULT: FAILED with %0d error(s)", errors);
    $display("=================================================");
    $finish;
  end

  // ---------------- coverage report ----------------
  task report_coverage;
    integer hit, total;
    begin
      hit = cov_empty_seen + cov_full_seen + cov_wr_when_full + cov_rd_when_empty +
            cov_simul_rw + cov_wptr_wrap + cov_rptr_wrap + cov_reset_with_data +
            cov_d00 + cov_dFF + cov_dAA + cov_d55 +
            cov_lvl_empty + cov_lvl_low + cov_lvl_mid + cov_lvl_high + cov_lvl_full;
      total = 17;
      $display("--- Functional coverage bins ---");
      $display(" empty seen        : %0d   full seen          : %0d", cov_empty_seen, cov_full_seen);
      $display(" write when full   : %0d   read when empty    : %0d", cov_wr_when_full, cov_rd_when_empty);
      $display(" simultaneous R/W  : %0d   reset with data    : %0d", cov_simul_rw, cov_reset_with_data);
      $display(" wptr wrap         : %0d   rptr wrap          : %0d", cov_wptr_wrap, cov_rptr_wrap);
      $display(" data 00/FF/AA/55  : %0d/%0d/%0d/%0d", cov_d00, cov_dFF, cov_dAA, cov_d55);
      $display(" level empty/low/mid/high/full: %0d/%0d/%0d/%0d/%0d",
               cov_lvl_empty, cov_lvl_low, cov_lvl_mid, cov_lvl_high, cov_lvl_full);
      $display(" FUNCTIONAL COVERAGE = %0d/%0d bins = %0.1f%%", hit, total, 100.0*hit/total);
    end
  endtask


`ifdef FULL_SV
  // ======================================================================
  // OPTIONAL (commercial simulators: VCS / Questa / Xcelium / Riviera-PRO)
  // Enable with compile option:  +define+FULL_SV
  // ======================================================================

  // ---------------- SystemVerilog Assertions ----------------
  // 1) write pointer must hold when a write is attempted while FULL
  a_no_overflow: assert property (
      @(posedge write_clk) disable iff (write_rst)
      (write_en && full) |=> $stable(dut.wptr_bin))
    else $error("SVA: wptr moved while FIFO full (overflow)");

  // 2) read pointer must hold when a read is attempted while EMPTY
  a_no_underflow: assert property (
      @(posedge read_clk) disable iff (read_rst)
      (read_en && empty) |=> $stable(dut.rptr_bin))
    else $error("SVA: rptr moved while FIFO empty (underflow)");

  // 3) Gray-coded pointers change by at most 1 bit per clock (safe for CDC)
  a_gray_wptr: assert property (
      @(posedge write_clk) disable iff (write_rst)
      $countones(dut.wptr_gray ^ $past(dut.wptr_gray)) <= 1)
    else $error("SVA: wptr_gray changed more than 1 bit");

  a_gray_rptr: assert property (
      @(posedge read_clk) disable iff (read_rst)
      $countones(dut.rptr_gray ^ $past(dut.rptr_gray)) <= 1)
    else $error("SVA: rptr_gray changed more than 1 bit");

  // ---------------- Functional covergroups ----------------
  integer cg_level;

  covergroup cg_wr;
    option.per_instance = 1;
    cp_level : coverpoint cg_level {
      bins empty = {0};
      bins low   = {[1:15]};
      bins mid   = {[16:47]};
      bins high  = {[48:62]};
      bins full  = {63};
    }
    cp_wen  : coverpoint write_en;
    cp_full : coverpoint full;
    cp_ren  : coverpoint read_en;
    cp_data : coverpoint write_data {
      bins zero  = {8'h00};
      bins ones  = {8'hFF};
      bins alt_a = {8'hAA};
      bins alt_5 = {8'h55};
      bins other = default;
    }
    x_wr_when_full : cross cp_wen, cp_full;   // includes write-while-full
    x_simul_rw     : cross cp_wen, cp_ren;    // simultaneous read/write enables
  endgroup

  covergroup cg_rd;
    option.per_instance = 1;
    cp_ren   : coverpoint read_en;
    cp_empty : coverpoint empty;
    x_rd_when_empty : cross cp_ren, cp_empty; // includes read-while-empty
  endgroup

  cg_wr cg_wr_i = new();
  cg_rd cg_rd_i = new();

  always @(posedge write_clk) if (!write_rst) begin
    cg_level = model_q.size();
    cg_wr_i.sample();
  end
  always @(posedge read_clk) if (!read_rst) cg_rd_i.sample();

  task report_covergroups;
    begin
      $display("--- Covergroup coverage ---");
      $display(" cg_wr (write side) : %0.2f%%", cg_wr_i.get_inst_coverage());
      $display(" cg_rd (read side)  : %0.2f%%", cg_rd_i.get_inst_coverage());
    end
  endtask
`else
  task report_covergroups; begin end endtask
`endif

  // ---------------- waveform dump (EPWave) ----------------
  initial begin
    $dumpfile("dump.vcd");
    $dumpvars(0, tb_async_fifo);
  end

  // watchdog
  initial begin
    #5_000_000;
    $display("TIMEOUT"); $finish;
  end

endmodule
