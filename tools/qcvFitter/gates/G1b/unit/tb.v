`timescale 1ns/1ps
// Random stimulus into each RTL memory and its netlist (<name>_syn), compared
// every cycle. Collisions the hardware leaves undefined are avoided: the
// dual-clock reader reads the half the writer is not writing; tdp2's two
// ports use disjoint address halves (but may read what the other wrote).
// Reads of never-written RTL words (x) are not compared.
module tb;
  reg wclk=0, rclk=0, clk=0; always #3.5 wclk=~wclk; always #5.65 rclk=~rclk; always #5 clk=~clk;
  reg half = 0, chk = 0;
  integer i, n1=0, x1=0, e1=0, n2=0, e2=0, n3=0, e3=0;
  // dc
  reg we; reg [9:0] wa, ra; reg [383:0] wd; wire [383:0] q1, q2;
  dc     d1(.wclk(wclk),.we(we),.wa(wa),.wd(wd),.rclk(rclk),.ra(ra),.q(q1));
  dc_syn d2(.wclk(wclk),.we(we),.wa(wa),.wd(wd),.rclk(rclk),.ra(ra),.q(q2));
  always @(posedge wclk) begin we <= $random; wa <= {half, 9'($random)}; for (i=0;i<12;i=i+1) wd[i*32+:32] <= $random; end
  always @(posedge rclk) ra <= {~half, 9'($random)};
  always @(negedge rclk) if (chk) begin
    n1=n1+1; if ($isunknown(q1)) x1=x1+1;
    else if (q1 !== q2) begin e1=e1+1; if (e1<5) $display("dc mismatch t=%0t ra=%0d", $time, ra); end
  end
  // tdp
  reg [9:0] aa, ab; reg wea, web; reg [63:0] wda, wdb; wire [63:0] qa1, qb1, qa2, qb2;
  tdp     t1(.clk(clk),.addr_a(aa),.we_a(wea),.wd_a(wda),.q_a(qa1),.addr_b(ab),.q_b(qb1));
  tdp_syn t2(.clk(clk),.addr_a(aa),.we_a(wea),.wd_a(wda),.q_a(qa2),.addr_b(ab),.q_b(qb2));
  always @(posedge clk) begin aa <= 10'($random) & 10'h3f; ab <= 10'($random) & 10'h3f; wea <= $random; web <= $random;
                              wda <= {$random,$random}; wdb <= {$random,$random}; end
  always @(negedge clk) if (chk) begin
    n2=n2+1; if (!$isunknown({qa1,qb1}) && (qa1 !== qa2 || qb1 !== qb2)) begin e2=e2+1; if (e2<5) $display("tdp mismatch t=%0t", $time); end
  end
  // tdp2: port A addresses 0..31, port B 32..63
  wire [39:0] ra1, rb1, ra2, rb2;
  tdp2     u1(.clk(clk),.addr_a(aa & 10'h1f),.we_a(wea),.wd_a(wda[39:0]),.q_a(ra1),.addr_b((ab & 10'h1f) | 10'h20),.we_b(web),.wd_b(wdb[39:0]),.q_b(rb1));
  tdp2_syn u2(.clk(clk),.addr_a(aa & 10'h1f),.we_a(wea),.wd_a(wda[39:0]),.q_a(ra2),.addr_b((ab & 10'h1f) | 10'h20),.we_b(web),.wd_b(wdb[39:0]),.q_b(rb2));
  always @(negedge clk) if (chk) begin
    n3=n3+1; if (!$isunknown({ra1,rb1}) && (ra1 !== ra2 || rb1 !== rb2)) begin e3=e3+1; if (e3<5) $display("tdp2 mismatch t=%0t", $time); end
  end
  initial begin
    #20000 half = 1; #20000 half = 0; #200 chk = 1;
    #200000 half = 1; #200000 half = 0; #200000;
    $display("dc: %0d reads (%0d of never-written words), %0d mismatches", n1, x1, e1);
    $display("tdp: %0d cycles, %0d mismatches", n2, e2);
    $display("tdp2: %0d cycles, %0d mismatches", n3, e3);
    $display("%s", (e1 || e2 || e3) ? "FAIL" : "PASS");
    $finish;
  end
endmodule
