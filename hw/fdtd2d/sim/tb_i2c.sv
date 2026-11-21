// Testbench for adv7513_init: a minimal ADV7513 I2C slave model that ACKs
// address 0x72/0x73, records register writes and answers reads of 0x42.
// Checks that the full register list arrives in order and that a hot-plug
// (HPD 0 -> 1 in register 0x42) triggers a second init pass.
`timescale 1ns/1ps
module tb_i2c;
    logic clk = 0, rst = 1;
    always #5 clk = ~clk;   // 100 MHz; CLK_HZ set so the I2C runs fast

    wire scl, sda;
    logic scl_lo, sda_lo, slave_sda_lo = 0;
    assign scl = scl_lo ? 1'b0 : 1'b1;              // pull-ups
    assign sda = (sda_lo || slave_sda_lo) ? 1'b0 : 1'b1;

    logic init_ok;
    logic [7:0] nack_count, init_count, status_reg, vic_reg, pll_reg;
    adv7513_init #(.CLK_HZ(4_000_000), .I2C_HZ(100_000)) dut (
        .clk, .rst, .tx_int_n(1'b1), .scl_in(scl), .sda_in(sda),
        .scl_lo, .sda_lo, .init_ok, .nack_count, .init_count, .status_reg, .vic_reg, .pll_reg);

    // ---- slave model ----
    // bitn counts SCL rising edges in the current byte (1..9, 9 = ACK clock).
    logic [7:0] regs [256];
    logic [7:0] sh, sub, rdata;
    int bitn = 0, byten = 0;
    logic addressed = 0, rd_mode = 0, sending = 0;
    int nwrites = 0;
    logic [15:0] log_ [$];

    always @(negedge sda) if (scl) begin bitn = 0; byten = 0; addressed = 0; rd_mode = 0; sending = 0; end
    always @(posedge sda) if (scl) begin bitn = 0; byten = 0; sending = 0; end   // STOP

    always @(posedge scl) begin
        if (bitn < 8) sh = {sh[6:0], sda};
        bitn++;
    end

    always @(negedge scl) begin
        slave_sda_lo <= 0;
        if (bitn == 8 && !sending) begin               // byte from master complete: ACK it
            if (byten == 0) begin
                addressed = (sh[7:1] == 7'h39);
                rd_mode = sh[0];
                if (addressed) slave_sda_lo <= 1;
            end else if (addressed) begin
                if (byten == 1) sub = sh;
                else begin regs[sub] = sh; nwrites++; log_.push_back({sub, sh}); sub++; end
                slave_sda_lo <= 1;
            end
            byten++;
        end else if (bitn == 9) begin                  // ACK clock done
            bitn = 0;
            if (sending) sending = 0;                  // master NACKed our byte
            else if (addressed && rd_mode && byten == 1) begin
                sending = 1;
                rdata = regs[sub];
                slave_sda_lo <= !rdata[7];
            end
        end else if (sending && bitn < 8) begin
            slave_sda_lo <= !rdata[7 - bitn];
        end
    end

    initial begin
        regs[8'h42] = 8'h00;   // no monitor yet
        regs[8'h3E] = 8'h10;   // VIC 4
        regs[8'h9E] = 8'h10;   // PLL locked
        repeat (5) @(posedge clk);
        rst = 0;
        wait (init_count == 1);
        $display("init pass 1: %0d writes, init_ok=%0d nacks=%0d", nwrites, init_ok, nack_count);
        if (nwrites != 30 || !init_ok || log_[0] != 16'h9803 || log_[1] != 16'h4110
            || log_[29] != 16'h4110 || regs[8'h15] != 8'h00 || regs[8'h16] != 8'h30
            || regs[8'hAF] != 8'h16) begin
            $display("FAIL: register writes wrong (first %h %h last %h)", log_[0], log_[1], log_[29]);
            $finish;
        end
        // wait for a poll, then plug in a monitor
        wait (dut.qs == dut.Q_POLL);
        wait (dut.qs == dut.Q_WAIT);
        $display("poll read 0x42 = %h", status_reg);
        regs[8'h42] = 8'h60;
        regs[8'h41] = 8'h50;   // chip powered itself down while unplugged
        wait (init_count == 2);
        $display("init pass 2 after hot-plug: status_reg=%h reg41=%h total writes=%0d nacks=%0d",
                 status_reg, regs[8'h41], nwrites, nack_count);
        $display("vic_reg=%h pll_reg=%h", vic_reg, pll_reg);
        if (status_reg != 8'h60 || regs[8'h41] != 8'h10 || nwrites != 60 || nack_count != 0
            || vic_reg != 8'h10 || pll_reg != 8'h10)
            $display("FAIL");
        else
            $display("PASS");
        $finish;
    end

    initial begin
        #400ms $display("FAIL: timeout"); $finish;
    end
endmodule
