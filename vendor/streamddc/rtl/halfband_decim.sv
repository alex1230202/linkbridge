module halfband_decim (
    input wire clk, rst,
    input wire in_valid, output wire in_ready,
    input wire signed [17:0] in_i, in_q,
    output reg out_valid, input wire out_ready,
    output reg signed [17:0] out_i, out_q
);
    // Storage is indexed by accepted inputs, not elapsed clock cycles.
    reg signed [17:0] hist_i [0:29], hist_q [0:29];
    reg signed [18:0] pair_i [0:7], pair_q [0:7];
    reg signed [17:0] middle_i, middle_q;
    reg signed [39:0] product_i [0:7], product_q [0:7];
    reg signed [39:0] center_i, center_q;
    wire signed [39:0] a_i [0:3], a_q [0:3];
    wire signed [39:0] b_i [0:1], b_q [0:1];
    wire signed [39:0] sum_i = (b_i[0]+b_i[1])+center_i;
    wire signed [39:0] sum_q = (b_q[0]+b_q[1])+center_q;
    reg odd, vpairs, vproducts;
    integer j;
    genvar k;

    function automatic signed [17:0] hb_coefficient;
        input integer pair_index;
        begin
            case (pair_index)
            `include "hb_coeff.svh"
            default: hb_coefficient = 18'sd0;
            endcase
        end
    endfunction
    `include "round18.svh"
    assign in_ready = !rst && (!out_valid || out_ready);

    generate for(k=0;k<4;k=k+1) begin: add_pairs
        assign a_i[k] = product_i[2*k]+product_i[2*k+1];
        assign a_q[k] = product_q[2*k]+product_q[2*k+1];
    end endgenerate
    generate for(k=0;k<2;k=k+1) begin: add_halves
        assign b_i[k] = a_i[2*k]+a_i[2*k+1];
        assign b_q[k] = a_q[2*k]+a_q[2*k+1];
    end endgenerate

    always @(posedge clk) begin
        if (rst) begin
            odd <= 0;
            vpairs <= 0;
            vproducts <= 0;
            out_valid <= 0;
            for(j=0;j<30;j=j+1) begin hist_i[j]<=0; hist_q[j]<=0; end
        end else if (in_ready) begin
            vpairs <= in_valid && odd;
            vproducts <= vpairs;
            out_valid <= vproducts;
            if (in_valid) begin
                odd <= !odd;
                for(j=29;j>0;j=j-1) begin hist_i[j]<=hist_i[j-1]; hist_q[j]<=hist_q[j-1]; end
                hist_i[0]<=in_i; hist_q[0]<=in_q;
                if (odd) begin
                    pair_i[0] <= $signed(in_i) + $signed(hist_i[29]);
                    pair_q[0] <= $signed(in_q) + $signed(hist_q[29]);
                    for(j=1;j<8;j=j+1) begin
                        pair_i[j] <= $signed(hist_i[2*j-1]) + $signed(hist_i[29-2*j]);
                        pair_q[j] <= $signed(hist_q[2*j-1]) + $signed(hist_q[29-2*j]);
                    end
                    middle_i<=hist_i[14]; middle_q<=hist_q[14];
                end
            end
            if (vpairs) begin
                for(j=0;j<8;j=j+1) begin
                    product_i[j] <= $signed(pair_i[j]) * hb_coefficient(j);
                    product_q[j] <= $signed(pair_q[j]) * hb_coefficient(j);
                end
                center_i <= $signed({{22{middle_i[17]}},middle_i}) <<< 16;
                center_q <= $signed({{22{middle_q[17]}},middle_q}) <<< 16;
            end
            if (vproducts) begin
                out_i <= round_clip18(sum_i,17);
                out_q <= round_clip18(sum_q,17);
            end
        end
    end
endmodule
