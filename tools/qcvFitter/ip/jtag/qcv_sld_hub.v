// SLD hub for the Cyclone V soft JTAG fabric: qcvFitter's reimplementation of
// what Quartus generates as sld_hub / sld_jtag_hub (encrypted in the Quartus
// install). Written from the protocol as observed on the hub that Quartus
// put into hw/fdtd2d's base.rbf, decoded by `qcvfitter unfit` and read register
// by register (docs/jtag.md, section 3); no vendor source is used.
//
// The hub shadows the hard TAP (TCKUTAP/TMSUTAP/TDIUTAP of the cyclonev_jtag
// block): its own TAP state machine, the 10-bit instruction register, the
// USER0 (0x00C) and USER1 (0x00E) decodes. USER1 data scans shift the virtual
// IR {address, instruction}; USER0 data scans go to the addressed node, or to
// the hub itself at address 0. TDO leaves on the falling edge of TCK.
//
// Hub instructions (address 0, low three bits of the instruction field; the
// bits above them name a node for instruction 3):
//   0  hub ROM: 32-bit hub info word, one 32-bit word per node, 4 bits per
//      USER0 capture (the SLD enumeration), then a zero nibble
//   1  enter "shadow" mode: no node is enabled, and (more than one node)
//      virtual IR writes go to shadow registers; 2 copies the shadows into
//      the nodes' IRs and leaves the mode; 4, 5 and 6 leave it too
//   3  the next USER1 capture returns the IR (ir_out) of the named node
//   4  a 4-bit register that captures 5 (the hub's minor version)
//   5  identity ROM: the op6 register, 11 zero nibbles, the 80-bit design hash
//   6  shift a 4-bit value in; Update-DR stores it (read back by instruction 5)
//   7  pulse the node clear (clr) while in Run-Test/Idle
// Others give a one-bit bypass (TDI delayed by one TCK).
module qcv_sld_hub #(
    parameter integer N = 1,                  // nodes, at addresses 1..N
    parameter integer AW = 1,                 // address bits: clog2(N + 1)
    parameter integer IRF = 4,                // instruction field: max(AW + 3, node IR widths)
    parameter integer IRT = 4,                // sum of the node IR widths
    parameter [N*8-1:0] NODE_IRW = 8'd4,      // IR width of node k at [8k +: 8]
    parameter [N*32-1:0] NODE_INFO = 32'h00486E00,
    parameter [79:0] HASH = 80'h0
) (
    input  wire tck, tms, tdi,
    output reg  tdo,
    // to the nodes
    output wire [15:0] st,                    // TAP state, one-hot: TLR RTI SDRS CDR SDR E1DR PDR E2DR UDR SIRS CIR SIR E1IR PIR E2IR UIR
    output reg  usr1,
    output reg  clr,
    output reg  [N-1:0] ena,
    output reg  [IRT-1:0] ir_in,
    // from the nodes
    input  wire [N-1:0] node_tdo,
    input  wire [IRT-1:0] ir_out
);
    localparam integer VW = AW + IRF;         // USER1 data register length
    localparam integer HIRW = AW + 3;
    localparam integer NROM = 8 * (N + 1) + 1;   // info ROM nibbles
    localparam integer CW = $clog2(NROM);

    function integer iro(input integer k);
        integer j;
        begin
            iro = 0;
            for (j = 0; j < k; j = j + 1) iro = iro + NODE_IRW[8*j +: 8];
        end
    endfunction

    // ---- shadow TAP state machine (power-up in Test-Logic-Reset)
    localparam TLR = 0, RTI = 1, SDRS = 2, CDR = 3, SDR = 4, E1DR = 5, PDR = 6, E2DR = 7, UDR = 8,
               SIRS = 9, CIR = 10, SIR = 11, E1IR = 12, PIR = 13, E2IR = 14, UIR = 15;
    reg [3:0] s = TLR, sn;
    always @*
        case (s)
            TLR:  sn = tms ? TLR : RTI;
            RTI:  sn = tms ? SDRS : RTI;
            SDRS: sn = tms ? SIRS : CDR;
            CDR:  sn = tms ? E1DR : SDR;
            SDR:  sn = tms ? E1DR : SDR;
            E1DR: sn = tms ? UDR : PDR;
            PDR:  sn = tms ? E2DR : PDR;
            E2DR: sn = tms ? UDR : SDR;
            UDR:  sn = tms ? SDRS : RTI;
            SIRS: sn = tms ? TLR : CIR;
            CIR:  sn = tms ? E1IR : SIR;
            SIR:  sn = tms ? E1IR : SIR;
            E1IR: sn = tms ? UIR : PIR;
            PIR:  sn = tms ? E2IR : PIR;
            E2IR: sn = tms ? UIR : SIR;
            default: sn = tms ? SDRS : RTI;
        endcase
    always @(posedge tck) s <= sn;
    // The state lines to the nodes and the hub's own asynchronous clear (tlr)
    // come from a registered one-hot copy of the state (st_q[k] == (s == k)
    // at all times), as in Quartus's hub (docs/jtag.md 3). A decode of the
    // binary state is not glitch-free: RTI (0001) -> Select-DR-Scan (0010)
    // can pass through 0000 = TLR while the bits settle, and as an async
    // clear that pulse resets usr1 and the IR shadow in the middle of a scan
    // (T1: the full-size 8703173 hub did not enumerate on the board while
    // the zero-delay simulation of the same bitstream did; docs/board.md 7).
    reg [15:0] st_q = 16'h0001;
    always @(posedge tck) st_q <= 16'h0001 << sn;
    genvar g;
    assign st = st_q;
    wire tlr = st_q[TLR];
    wire to_udr = (s == E1DR || s == E2DR) && tms;   // the edge into Update-DR
    wire to_uir = (s == E1IR || s == E2IR) && tms;

    // ---- instruction register shadow and the user instruction decodes
    reg [9:0] jir = 0;
    reg usr0 = 0;
    initial usr1 = 0;
    always @(posedge tck or posedge tlr)
        if (tlr) jir <= 0;
        else if (s == SIR) jir <= {tdi, jir[9:1]};
    always @(posedge tck or posedge tlr)
        if (tlr) begin
            usr0 <= 0;
            usr1 <= 0;
        end else if (to_uir) begin
            usr0 <= jir == 10'h00C;
            usr1 <= jir == 10'h00E;
        end

    // ---- virtual IR shift register {address, instruction field}
    reg [VW-1:0] irsr = 0;
    wire [AW-1:0] addr = irsr[VW-1:IRF];
    wire hub_sel = addr == 0;
    wire [2:0] op = irsr[2:0];
    wire [AW-1:0] opnode = irsr[HIRW-1:3];
    reg capmode = 0, shmode = 0, clrpend = 0;

    // ir_out of every node, zero-extended to the instruction field; index 0 is the hub
    wire [IRF-1:0] irout_a [0:(1<<AW)-1];
    assign irout_a[0] = 0;
    generate
        for (g = 0; g < (1 << AW) - 1; g = g + 1) begin : g_irout
            if (g < N) begin : g_node
                localparam integer W = NODE_IRW[8*g +: 8];
                localparam integer O = iro(g);
                assign irout_a[g+1] = {{IRF{1'b0}}, ir_out[O +: W]};
            end else begin : g_none
                assign irout_a[g+1] = 0;
            end
        end
    endgenerate

    reg [VW-1:0] cap;
    always @* begin
        cap = irsr;
        cap[VW-1] = 1'b0;                                 // as Quartus: MSB cleared, other address bits kept
        if (!hub_sel) cap[IRF-1:0] = irout_a[addr];
        else if (capmode) begin
            cap[HIRW-1:3] = 0;
            if (opnode != 0) cap[IRF-1:0] = irout_a[opnode];
        end
    end
    always @(posedge tck or posedge clr)
        if (clr) irsr <= 0;
        else if (usr1 && s == CDR) irsr <= cap;
        else if (usr1 && s == SDR) irsr <= {tdi, irsr[VW-1:1]};

    always @(posedge tck or posedge clr)
        if (clr) begin
            capmode <= 0;
            shmode <= 0;
        end else if (usr1 && to_udr) begin
            capmode <= hub_sel && op == 3;
            if (hub_sel && op == 1) shmode <= 1;
            else if (hub_sel && (op == 2 || op == 4 || op == 5 || op == 6)) shmode <= 0;
        end

    // clear: armed by instruction 7, then applied while in Run-Test/Idle
    always @(posedge tck or negedge usr1)
        if (!usr1) clrpend <= 0;
        else if (to_udr) clrpend <= hub_sel && op == 7 && !shmode;
    initial clr = 0;
    always @(posedge tck) clr <= clrpend && s == RTI;

    // ---- node enables: recomputed in Update-IR and on the last bit of a
    // USER1 scan, dropped on the way into an IR scan
    wire [VW-1:0] irsr_sh = {tdi, irsr[VW-1:1]};
    wire [AW-1:0] addr_next = irsr_sh[VW-1:IRF];
    initial ena = 0;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_ena
            always @(posedge tck or posedge clr)
                if (clr) ena[g] <= 0;
                else if (s == UIR) ena[g] <= (usr0 || usr1) && addr == g + 1 && !shmode;
                else if (usr1 && s == SDR && tms) ena[g] <= addr_next == g + 1 && !shmode;
                else if (s == SDRS && tms) ena[g] <= 0;
        end
    endgenerate

    // ---- node instruction registers and their shadows
    reg [IRT-1:0] shadow = 0;
    initial ir_in = 0;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_ir
            localparam integer W = NODE_IRW[8*g +: 8];
            localparam integer O = iro(g);
            always @(posedge tck or posedge clr)
                if (clr) begin
                    ir_in[O +: W] <= 0;
                    shadow[O +: W] <= 0;
                end else if (usr1) begin
                    if (s == CDR && !shmode) shadow[O +: W] <= ir_in[O +: W];
                    if (to_udr && addr == g + 1) begin
                        // One node: no shadow registers (as Quartus's hub in
                        // ddr_test.rbf); the IR is written in either mode.
                        if (shmode && N > 1) shadow[O +: W] <= irsr[W-1:0];
                        else ir_in[O +: W] <= irsr[W-1:0];
                    end
                    if (to_udr && shmode && hub_sel && op == 2) ir_in[O +: W] <= shadow[O +: W];
                end
        end
    endgenerate

    // ---- hub info ROM (instruction 0): info word, one word per node, then a
    // zero nibble; four bits per USER0 capture from the first, restarted by
    // every USER1 Update-DR
    function [3:0] rom(input integer i);
        reg [31:0] w;
        begin
            if (i < 8) w = {5'd1, N[7:0], 11'd110, IRF[7:0]};
            else if (i < NROM - 1) w = NODE_INFO[32*(i/8-1) +: 32];
            else w = 0;
            rom = w[4*(i%8) +: 4];
        end
    endfunction
    reg [CW-1:0] rcnt = 0;
    reg [3:0] rsr = 0;
    always @(posedge tck)
        if (usr1 && s == UDR) rcnt <= 0;
        else if (usr0 && s == CDR) begin
            rsr <= rom(rcnt);
            rcnt <= rcnt == NROM - 1 ? 0 : rcnt + 1'b1;
        end else if (usr0 && s == SDR) rsr <= {tdi, rsr[3:1]};

    // ---- identity ROM (instruction 5): 32 nibbles, 11 zeros, the 80-bit
    // design hash most significant nibble first, then the op6 register; the
    // first capture after a USER1 Update-DR reads the last one
    reg [3:0] op6_sr = 0, op6_reg = 0;
    function [3:0] irom(input integer i);
        irom = i == 31 ? op6_reg : i < 11 ? 4'd0 : HASH[79 - 4*(i-11) -: 4];
    endfunction
    reg [4:0] icnt = 5'd31;
    reg [3:0] isr = 0;
    always @(posedge tck) begin
        if (usr1 && s == UDR) icnt <= 5'd31;
        else if (usr0 && s == CDR) begin
            isr <= irom(icnt);
            icnt <= icnt + 1'b1;
        end else if (usr0 && s == SDR) isr <= {tdi, isr[3:1]};
        if (usr0 && s == SDR && hub_sel && op == 6) op6_sr <= {tdi, op6_sr[3:1]};
        if (usr0 && s == UDR && hub_sel && op == 6) op6_reg <= op6_sr;
    end

    // ---- minor version register (instruction 4): captures 5 in every scan
    reg [3:0] ver = 0;
    always @(posedge tck)
        if (s == CDR) ver <= 4'b0101;
        else if (s == SDR) ver <= {tdi, ver[3:1]};

    // ---- one-bit bypass: TDI, taken in Shift-DR
    reg byp = 0;
    always @(posedge tck)
        if (s == SDR) byp <= tdi;

    // ---- TDO, on the falling edge
    wire [(1<<AW)-1:0] ntdo_a;              // per address: the node's TDO (not gated by its enable), else bypass
    assign ntdo_a[0] = byp;
    generate
        for (g = 1; g < (1 << AW); g = g + 1) begin : g_ntdo
            if (g <= N) begin : g_node
                assign ntdo_a[g] = node_tdo[g-1];
            end else begin : g_none
                assign ntdo_a[g] = byp;
            end
        end
    endgenerate
    reg tdo_n;
    always @* begin
        tdo_n = byp;
        if (usr1) tdo_n = irsr[0];
        else if (usr0) begin
            if (hub_sel)
                case (op)
                    3'd0: tdo_n = rsr[0];
                    3'd4: tdo_n = ver[0];
                    3'd5: tdo_n = isr[0];
                    default: tdo_n = byp;
                endcase
            else tdo_n = ntdo_a[addr];
        end
    end
    initial tdo = 0;
    always @(negedge tck) tdo <= tdo_n;
endmodule
