// Plain flip-flops only: qfit places registers without LAB-wide enables or
// clears, so dfflegalize folds those into the LUT logic first.
module \$_DFF_P_ (input C, input D, output Q);
    MISTRAL_FF _TECHMAP_REPLACE_ (.DATAIN(D), .CLK(C), .ACLR(1'b1), .ENA(1'b1), .SCLR(1'b0), .SLOAD(1'b0), .SDATA(1'b0), .Q(Q));
endmodule
