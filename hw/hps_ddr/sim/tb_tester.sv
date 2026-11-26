// Run: make sim  (verilator --binary --timing -Wno-fatal --top-module tb_tester -Mdir build/tb sim/tb_tester.sv rtl/ddr_tester.sv && build/tb/Vtb_tester)
// Behavioural f2sdram model: random waitrequest on both ports, read data
// returned in order after a random latency, memory as a sparse array.
`timescale 1ns/1ps
module tb_tester;
    logic clk = 0, rst = 1;
    always #3.333 clk = ~clk;

    logic start = 0;
    logic [1:0] mode; logic [2:0] burst; logic [1:0] size; logic [7:0] seed;
    logic [26:0] rd_address, wr_address;
    logic [7:0] rd_burstcount, wr_burstcount;
    logic rd_read, rd_waitrequest, rd_readdatavalid;
    logic [255:0] rd_readdata, wr_writedata;
    logic wr_write, wr_waitrequest;
    logic [31:0] wr_byteenable;
    logic busy, done, timed_out;
    logic [31:0] errors, rd_beats, wr_beats, cycles, wr_cycles, rd_cycles;
    logic [31:0] first_err_idx, first_err_got, first_err_exp;
    logic [7:0] max_rd_pending;
    bit stuck = 0;     // hold waitrequest high (ports in reset)
    int corrupt = -1;  // word address whose read data gets a bit flipped

    ddr_tester #(.TIMEOUT_LOG2(12)) dut (
        .clk, .rst, .start, .cfg_mode(mode), .cfg_burst(burst), .cfg_size(size), .cfg_seed(seed),
        .rd_address, .rd_burstcount, .rd_read, .rd_waitrequest, .rd_readdata, .rd_readdatavalid,
        .wr_address, .wr_burstcount, .wr_write, .wr_writedata, .wr_byteenable, .wr_waitrequest,
        .busy, .done, .timed_out, .errors, .rd_beats, .wr_beats, .cycles, .wr_cycles, .rd_cycles,
        .first_err_idx, .first_err_got, .first_err_exp, .max_rd_pending);

    logic [255:0] mem [int];
    // write port
    int wleft = 0; int waddr;
    always @(posedge clk) begin
        wr_waitrequest <= stuck | ($urandom % 4 == 0);
    end
    always @(posedge clk) if (wr_write && !wr_waitrequest) begin
        if (wleft == 0) begin waddr = wr_address; wleft = wr_burstcount; end
        if (wr_byteenable != '1) $fatal(1, "byteenable");
        mem[waddr] = wr_writedata; waddr++; wleft--;
    end
    // read port: queue of word addresses, returned after latency
    int q[$]; int lat = 0;
    always @(posedge clk) begin
        rd_waitrequest <= stuck | ($urandom % 3 == 0) | (q.size() > 600);
        rd_readdatavalid <= 0;
        if (rd_read && !rd_waitrequest)
            for (int i = 0; i < rd_burstcount; i++) q.push_back(rd_address + i);
        if (lat > 0) lat--;
        else if (q.size() > 0 && ($urandom % 5 != 0)) begin
            automatic int a = q.pop_front();
            rd_readdatavalid <= 1;
            rd_readdata <= mem.exists(a) ? mem[a] : '0;
            if (a == corrupt) rd_readdata[100] <= ~mem[a][100];
            if ($urandom % 50 == 0) lat = $urandom % 20;
        end
    end

    task run(input [1:0] m, input [2:0] b, input [7:0] s);
        @(posedge clk); mode <= m; burst <= b; size <= 0; seed <= s; start <= 1;
        @(posedge clk); start <= 0;
        @(posedge clk); while (busy) @(posedge clk);
        $display("mode %0d burst %0d seed %02x: done=%0d to=%0d err=%0d rd=%0d wr=%0d cyc=%0d wcyc=%0d rcyc=%0d first=%0d maxpend=%0d",
                 m, 1 << b, s, done, timed_out, errors, rd_beats, wr_beats, cycles, wr_cycles, rd_cycles,
                 $signed(first_err_idx), max_rd_pending);
    endtask

    initial begin
        repeat (5) @(posedge clk); rst <= 0;
        stuck = 1; run(0, 5, 8'hA5); stuck = 0;
        if (!timed_out) $fatal(1, "expected timeout");
        run(0, 5, 8'hA5);   if (!done || errors || rd_beats != 32768 || wr_beats != 32768) $fatal(1, "full");
        run(1, 0, 8'hA5);   if (!done || errors) $fatal(1, "read b1");
        run(1, 7, 8'hA5);   if (!done || errors) $fatal(1, "read b128");
        run(1, 3, 8'h11);   if (!done || errors != 32768) $fatal(1, "wrong seed should fail every beat");
        run(2, 0, 8'h11);   if (!done || wr_beats != 32768) $fatal(1, "write b1");
        run(1, 4, 8'h11);   if (!done || errors) $fatal(1, "read after write b1");
        run(3, 4, 8'h11);   if (!done || errors || rd_beats != 32768 || wr_beats != 32768) $fatal(1, "both");
        corrupt = (32'h2000_0000 >> 5) + 1234;
        run(1, 2, 8'h11);   if (errors != 1 || first_err_idx != 1234) $fatal(1, "corrupt detect");
        $display("PASS");
        $finish;
    end
endmodule
