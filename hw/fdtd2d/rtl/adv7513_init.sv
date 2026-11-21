// ADV7513 HDMI transmitter setup over I2C (~100 kHz, open drain).
//
// 1. Writes the register list below (24-bit RGB 4:4:4 in, separate syncs, HDMI out).
// 2. Every ~84 ms reads registers 0x42 (bit 6 = hot-plug detect, bit 5 = monitor
//    sense), 0x3E (bits 7:2 = video format ID the chip detected from our syncs;
//    720p60 is VIC 4) and 0x9E (bit 4 = ADV7513 internal PLL locked).
// 3. Re-runs the whole list when a monitor is plugged in (HPD rising) or when
//    the chip raises its interrupt line, because the ADV7513 resets its power
//    and video registers while HPD is low.
module adv7513_init #(
    parameter int CLK_HZ = 50_000_000,
    parameter int I2C_HZ = 100_000
) (
    input  logic       clk,
    input  logic       rst,
    input  logic       tx_int_n,     // HDMI_TX_INT, active low
    input  logic       scl_in,
    input  logic       sda_in,
    output logic       scl_lo,       // 1 = pull SCL low
    output logic       sda_lo,       // 1 = pull SDA low
    output logic       init_ok,      // last init pass got an ACK for every byte
    output logic [7:0] nack_count,   // total NACKs seen (saturating)
    output logic [7:0] init_count,   // number of completed init passes
    output logic [7:0] status_reg,   // last value read from register 0x42
    output logic [7:0] vic_reg,      // last value read from register 0x3E
    output logic [7:0] pll_reg       // last value read from register 0x9E
);
    localparam logic [7:0] ADDR_W = 8'h72;
    localparam logic [7:0] ADDR_R = 8'h73;

    // {register, value}. Mostly the Terasic DE10-Nano HDMI_TX demo list, which is
    // known to work on this board, plus HPD override and 16:9 aspect for 720p.
    localparam int NW = 30;
    function automatic logic [15:0] write_entry(input logic [4:0] i);
        unique case (i)
            5'd0 : write_entry = 16'h9803;  // fixed: must be 0x03
            5'd1 : write_entry = 16'h4110;  // power up (bit 6 = 0)
            5'd2 : write_entry = 16'hD6C0;  // HPD control: treat HPD as always high
            5'd3 : write_entry = 16'h1500;  // input ID 0: 24-bit RGB 4:4:4, separate syncs
            5'd4 : write_entry = 16'h1630;  // output 4:4:4, 8 bits per channel
            5'd5 : write_entry = 16'h1702;  // 16:9 aspect
            5'd6 : write_entry = 16'h1846;  // colour-space converter off
            5'd7 : write_entry = 16'h4080;  // general control packet enable
            5'd8 : write_entry = 16'h49A8;  // dither / truncation for 8-bit
            5'd9 : write_entry = 16'h5510;  // AVI infoframe: RGB, active format info present
            5'd10: write_entry = 16'h5628;  // AVI infoframe: 16:9 picture, active format = picture
            5'd11: write_entry = 16'h96F6;  // clear interrupts
            5'd12: write_entry = 16'h0100;  // audio N = 6144 (harmless without audio)
            5'd13: write_entry = 16'h0218;  // audio N = 6144 (harmless without audio)
            5'd14: write_entry = 16'h0300;  // audio N = 6144 (harmless without audio)
            5'd15: write_entry = 16'h9902;  // fixed
            5'd16: write_entry = 16'h9AE0;  // fixed
            5'd17: write_entry = 16'h9C30;  // fixed: PLL filter
            5'd18: write_entry = 16'h9D61;  // fixed: input clock divide = 1
            5'd19: write_entry = 16'hA2A4;  // fixed
            5'd20: write_entry = 16'hA3A4;  // fixed
            5'd21: write_entry = 16'hA504;  // fixed
            5'd22: write_entry = 16'hAB40;  // fixed
            5'd23: write_entry = 16'hAF16;  // HDMI (not DVI) mode
            5'd24: write_entry = 16'hBA60;  // no input clock delay
            5'd25: write_entry = 16'hD1FF;  // fixed
            5'd26: write_entry = 16'hDE10;  // fixed
            5'd27: write_entry = 16'hE460;  // fixed
            5'd28: write_entry = 16'hFA7D;  // fixed: phase search count
            5'd29: write_entry = 16'h4110;  // power up again, last
            default: write_entry = 16'h0000;
        endcase
    endfunction

    // ------------------------------------------------------------------
    // Bit engine: 4 quarter-periods per SCL cycle
    // ------------------------------------------------------------------
    localparam int QDIV = CLK_HZ / (4 * I2C_HZ);
    logic [$clog2(QDIV)-1:0] qcnt;
    wire qtick = (qcnt == 0);
    always_ff @(posedge clk) qcnt <= (rst || qcnt == 0) ? $bits(qcnt)'(QDIV - 1) : qcnt - 1'b1;

    typedef enum logic [2:0] {OP_START, OP_WRITE, OP_READ, OP_STOP, OP_END} op_t;

    typedef enum logic [2:0] {E_IDLE, E_START, E_BITS, E_STOP} estate_t;
    estate_t     es;
    logic [1:0]  ph;
    logic [3:0]  bitn;            // 0..8 (8 = ACK/NACK bit)
    logic [7:0]  sh;
    logic        rd;              // current byte is a read
    logic        got_ack;
    logic        e_done;          // 1-cycle pulse when an op finishes
    logic        e_go;
    op_t         e_op;
    logic [7:0]  e_data;

    always_ff @(posedge clk) begin
        e_done <= 1'b0;
        if (rst) begin
            es <= E_IDLE; ph <= '0; scl_lo <= 1'b0; sda_lo <= 1'b0;
        end else if (es == E_IDLE) begin
            if (e_go) begin
                ph <= '0;
                unique case (e_op)
                    OP_START: es <= E_START;
                    OP_STOP:  es <= E_STOP;
                    default: begin
                        es   <= E_BITS;
                        bitn <= '0;
                        rd   <= (e_op == OP_READ);
                        sh   <= (e_op == OP_READ) ? 8'hFF : e_data;
                    end
                endcase
            end
        end else if (qtick) begin
            // Clock stretching: don't leave phase 1 until SCL is really high.
            if (!(ph == 2'd1 && !scl_in)) ph <= ph + 2'd1;
            unique case (es)
                E_START: unique case (ph)       // also works as a repeated START
                    2'd0: sda_lo <= 1'b0;       // SDA high while SCL low
                    2'd1: scl_lo <= 1'b0;       // SCL high
                    2'd2: sda_lo <= 1'b1;       // SDA falls with SCL high = START
                    2'd3: begin scl_lo <= 1'b1; es <= E_IDLE; e_done <= 1'b1; end
                endcase
                E_STOP: unique case (ph)
                    2'd0: sda_lo <= 1'b1;
                    2'd1: scl_lo <= 1'b0;
                    2'd2: sda_lo <= 1'b0;       // SDA rises with SCL high = STOP
                    2'd3: begin es <= E_IDLE; e_done <= 1'b1; end
                endcase
                E_BITS: unique case (ph)
                    2'd0: begin
                        if (bitn == 4'd8) sda_lo <= 1'b0;   // release for ACK (write) / send NACK (read)
                        else              sda_lo <= rd ? 1'b0 : !sh[7];
                    end
                    2'd1: scl_lo <= 1'b0;
                    2'd2: begin
                        if (bitn == 4'd8) got_ack <= !sda_in;
                        else              sh <= {sh[6:0], sda_in};
                    end
                    2'd3: begin
                        scl_lo <= 1'b1;
                        if (bitn == 4'd8) begin es <= E_IDLE; e_done <= 1'b1; end
                        bitn <= bitn + 4'd1;
                    end
                endcase
                default: ;
            endcase
        end
    end

    // ------------------------------------------------------------------
    // Sequencer: init list, then periodic status polls
    // ------------------------------------------------------------------
    typedef enum logic [2:0] {Q_INIT, Q_WAIT, Q_POLL, Q_ISSUE, Q_BUSY} qstate_t;
    qstate_t     qs, ret;         // ret = which program (Q_INIT / Q_POLL) is running
    logic [4:0]  wi;              // write index
    logic [2:0]  si;              // op index within a transaction
    logic [21:0] wait_cnt;
    logic        hpd_prev;
    logic        nack_this_pass;
    logic [1:0]  pi;              // which status register this poll reads
    wire  [7:0]  poll_addr = (pi == 2'd0) ? 8'h42 : (pi == 2'd1) ? 8'h3E : 8'h9E;

    // Current op from (program, wi, si)
    wire [15:0] wentry = write_entry(wi);
    always_comb begin
        e_op   = OP_END;
        e_data = '0;
        if (ret == Q_INIT) begin
            if (wi < 5'(NW)) unique case (si)
                3'd0: e_op = OP_START;
                3'd1: begin e_op = OP_WRITE; e_data = ADDR_W; end
                3'd2: begin e_op = OP_WRITE; e_data = wentry[15:8]; end
                3'd3: begin e_op = OP_WRITE; e_data = wentry[7:0]; end
                3'd4: e_op = OP_STOP;
                default: ;
            endcase
        end else begin
            unique case (si)
                3'd0: e_op = OP_START;
                3'd1: begin e_op = OP_WRITE; e_data = ADDR_W; end
                3'd2: begin e_op = OP_WRITE; e_data = poll_addr; end
                3'd3: e_op = OP_START;
                3'd4: begin e_op = OP_WRITE; e_data = ADDR_R; end
                3'd5: e_op = OP_READ;
                3'd6: e_op = OP_STOP;
                default: ;
            endcase
        end
    end

    assign e_go = (qs == Q_ISSUE) && (e_op != OP_END);

    always_ff @(posedge clk) begin
        if (rst) begin
            qs <= Q_INIT; ret <= Q_INIT; wi <= '0; si <= '0;
            init_ok <= 1'b0; nack_count <= '0; init_count <= '0; status_reg <= '0;
            hpd_prev <= 1'b0; nack_this_pass <= 1'b0; wait_cnt <= '0;
            pi <= '0; vic_reg <= '0; pll_reg <= '0;
        end else unique case (qs)
            Q_INIT: begin
                ret <= Q_INIT; wi <= '0; si <= '0; nack_this_pass <= 1'b0;
                qs  <= Q_ISSUE;
            end
            Q_POLL: begin
                ret <= Q_POLL; si <= '0;
                qs  <= Q_ISSUE;
            end
            Q_ISSUE: begin
                if (e_op == OP_END) begin
                    // only the init program can reach END (the poll ends on its STOP)
                    init_ok    <= !nack_this_pass;
                    init_count <= init_count + 8'd1;
                    wait_cnt   <= '0;
                    qs         <= Q_WAIT;
                end else begin
                    qs <= Q_BUSY;
                end
            end
            Q_BUSY: if (e_done) begin
                if (e_op == OP_WRITE && !got_ack) begin
                    nack_this_pass <= 1'b1;
                    if (nack_count != 8'hFF) nack_count <= nack_count + 8'd1;
                end
                if (e_op == OP_READ) begin
                    if (pi == 2'd0)      status_reg <= sh;
                    else if (pi == 2'd1) vic_reg    <= sh;
                    else                 pll_reg    <= sh;
                end
                if (ret == Q_INIT) begin
                    if (si == 3'd4) begin si <= '0; wi <= wi + 5'd1; end
                    else si <= si + 3'd1;
                    qs <= Q_ISSUE;
                end else if (si == 3'd6 && pi != 2'd2) begin
                    pi <= pi + 2'd1;              // read the next status register
                    qs <= Q_POLL;
                end else if (si == 3'd6) begin
                    // all three polls finished
                    pi       <= '0;
                    hpd_prev <= status_reg[6];
                    wait_cnt <= '0;
                    if ((status_reg[6] && !hpd_prev) || !tx_int_n) qs <= Q_INIT;
                    else qs <= Q_WAIT;
                end else begin
                    si <= si + 3'd1;
                    qs <= Q_ISSUE;
                end
            end
            Q_WAIT: begin
                wait_cnt <= wait_cnt + 22'd1;
                if (&wait_cnt) qs <= Q_POLL;      // ~84 ms at 50 MHz
            end
            default: qs <= Q_INIT;
        endcase
    end
endmodule
