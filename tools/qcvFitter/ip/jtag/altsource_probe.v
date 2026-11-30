// In-System Sources and Probes node, with the module name, parameters and
// ports of Quartus's altsource_probe (megafunctions/altsource_probe.v), so
// designs instantiate it unedited. Behaviour as altsource_probe_impl in the
// vendor's altsource_probe_body.vhd (readable source) with the info ROM shift
// register (sld_rom_sr, encrypted there) as the ROM decoded from base.rbf
// behaves. Written for qcvFitter, no vendor text copied. Checked against the
// vendor VHDL in simulation (tests/b5, docs/jtag.md).
//
// Node info word: manufacturer 110, type 9, version 0, instance
// sld_instance_index. Virtual IR (4 bits, one-hot): 0001 info ROM, 0010 read
// probe, 0100 read source, 1000 write source (loaded in Exit1-DR); anything
// else is a one-bit bypass.
module altsource_probe #(
    parameter lpm_type = "altsource_probe",
    parameter lpm_hint = "UNUSED",
    parameter sld_auto_instance_index = "YES",
    parameter integer sld_instance_index = 0,
    parameter integer SLD_NODE_INFO = 4746752 + sld_instance_index,
    parameter integer sld_ir_width = 4,
    parameter instance_id = "UNUSED",
    parameter integer probe_width = 1,
    parameter integer source_width = 1,
    parameter source_initial_value = "0",
    parameter enable_metastability = "NO"
) (
    input  [(probe_width > 0 ? probe_width : 1)-1:0] probe,
    output [(source_width > 0 ? source_width : 1)-1:0] source,
    input  source_clk,
    input  source_ena
);
    localparam integer PW = probe_width > 0 ? probe_width : 1;
    localparam integer SW = source_width > 0 ? source_width : 1;
    localparam integer SHW = probe_width > source_width ? probe_width : source_width;

    // ---- constants from the string parameters
    localparam [8*64-1:0] ID = instance_id;
    localparam [8*64-1:0] SIV = source_initial_value;
    function integer slen(input [8*64-1:0] s);
        integer i;
        begin
            slen = 0;
            for (i = 0; i < 64; i = i + 1)
                if (s[8*i +: 8] != 0) slen = i + 1;
        end
    endfunction
    // The last four characters, first one in the most significant byte; a
    // shorter string is left-justified (as the VHDL's serialisation).
    function [31:0] id_word(input [8*64-1:0] s);
        integer n;
        begin
            n = slen(s);
            id_word = n >= 4 ? s[31:0] : s[31:0] << (8 * (4 - n));
        end
    endfunction
    function [3:0] hexval(input [7:0] c);
        hexval = (c >= "0" && c <= "9") ? c - "0" : (c >= "a" && c <= "f") ? c - "a" + 10 :
                 (c >= "A" && c <= "F") ? c - "A" + 10 : 4'd0;
    endfunction
    function [SW-1:0] hexbits(input [8*64-1:0] s);
        integer i, n, b;
        begin
            hexbits = 0;
            n = slen(s);
            for (i = 0; i < n; i = i + 1)
                for (b = 0; b < 4; b = b + 1)
                    if (4 * i + b < SW) hexbits[4*i+b] = hexval(s[8*i +: 8]) >> b;
        end
    endfunction
    localparam integer IDLEN = slen(ID);
    localparam HAS_ID = IDLEN > 0 && instance_id != "UNUSED" && instance_id != "NONE" && instance_id != "00";
    localparam [7:0] PWC = probe_width == 0 ? 8'd0 : probe_width > 256 ? probe_width - 256 : probe_width - 1;
    localparam [7:0] SWC = source_width == 0 ? 8'd0 : source_width > 256 ? source_width - 256 : source_width - 1;
    localparam [3:0] MODE = {1'b0, source_width == 0 || source_width > 256, probe_width == 0 || probe_width > 256, HAS_ID ? 1'b1 : 1'b0};
    localparam [51:0] ROM = {HAS_ID ? id_word(ID) : 32'd0, SWC, PWC, MODE};
    localparam integer NW = HAS_ID ? 13 : 5;             // ROM nibbles
    localparam [SW-1:0] INV = hexbits(SIV);

    // ---- hub side
    wire tck, tms, tdi, usr1, clr, ena;
    wire [15:0] st;
    wire [3:0] ir;
    reg tdo_r;
    wire qcv_sld_tdo = tdo_r;
    wire [3:0] qcv_sld_ir_out = 4'b0;
    wire qcv_sld_tck, qcv_sld_tms, qcv_sld_tdi, qcv_sld_usr1, qcv_sld_clr, qcv_sld_ena;
    wire [15:0] qcv_sld_st;
    wire [3:0] qcv_sld_ir_in;
    qcv_sld_node #(
        .NODE_INFO(SLD_NODE_INFO),
        .IR_WIDTH(4),
        .AUTO_INDEX(sld_auto_instance_index == "YES" ? 1 : 0)
    ) qcv_sld_node (
        .tck(qcv_sld_tck), .tms(qcv_sld_tms), .tdi(qcv_sld_tdi), .usr1(qcv_sld_usr1),
        .clr(qcv_sld_clr), .ena(qcv_sld_ena), .ir_in(qcv_sld_ir_in), .st(qcv_sld_st),
        .tdo(qcv_sld_tdo), .ir_out(qcv_sld_ir_out)
    );
    assign {tck, tms, tdi, usr1, clr, ena, st, ir} =
        {qcv_sld_tck, qcv_sld_tms, qcv_sld_tdi, qcv_sld_usr1, qcv_sld_clr, qcv_sld_ena, qcv_sld_st, qcv_sld_ir_in};

    wire dr_scan = !usr1 && ena, ir_scan = usr1 && ena;
    wire v_cdr = st[3] && dr_scan, v_sdr = st[4] && dr_scan, v_e1dr = st[5] && dr_scan;
    wire v_uir = st[8] && ir_scan;
    wire tlr = st[0];

    // ---- info ROM, four bits per capture (NW nibbles and a zero nibble, then
    // again), restarted by a virtual IR update
    reg [3:0] wcnt = 0, wsr = 0;
    always @(posedge tck)
        if (v_uir) begin
            wcnt <= 0;
            wsr <= 0;
        end else if (v_cdr) begin
            wsr <= wcnt < NW ? ROM[4*wcnt +: 4] : 4'd0;     // then one zero nibble, as Quartus's
            wcnt <= wcnt == NW ? 4'd0 : wcnt + 1'b1;
        end else if (v_sdr)
            wsr <= {tdi, wsr[3:1]};

    // ---- probe/source shift register, source hold register
    reg [SHW-1:0] sr = 0;
    reg byp = 0;
    reg [SW-1:0] hold = 0;
    wire [SW-1:0] src_int;
    always @(posedge tck or posedge tlr)
        if (tlr) begin
            sr <= 0;
            byp <= 0;
        end else begin
            byp <= tdi;
            if (v_cdr && ir[2]) sr <= src_int;
            else if (v_cdr && ir[1]) sr[PW-1:0] <= probe;
            if (v_sdr) sr <= SHW > 1 ? {tdi, sr[SHW-1:1]} : tdi;
        end
    always @(posedge tck)
        if (v_e1dr && ir[3]) hold <= sr[SW-1:0] ^ INV;

    generate
        if (enable_metastability == "YES") begin : g_meta
            reg [SW-1:0] m1 = 0, m2 = 0;
            always @(posedge source_clk) begin
                m1 <= hold;
                if (source_ena) m2 <= m1;
            end
            assign src_int = m2 ^ INV;
        end else begin : g_nometa
            assign src_int = hold ^ INV;
        end
    endgenerate
    assign source = src_int;

    always @* tdo_r = (ir[2] || ir[1] || ir[3]) ? sr[0] : ir[0] ? wsr[0] : byp;
endmodule
