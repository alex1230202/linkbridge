// A /2 halfband using LANES symmetric tap multipliers per I or Q path.
// Valid values: FOLD=2 (4 lanes), FOLD=4 (2 lanes).
module halfband_folded #(
    parameter integer FOLD = 2
) (
    input wire clk, rst,
    input wire in_valid, output wire in_ready,
    input wire signed [17:0] in_i, in_q,
    output reg out_valid, input wire out_ready,
    output reg signed [17:0] out_i, out_q
);
    localparam integer LANES=8/FOLD, GW=$clog2(FOLD);
    reg signed [17:0] hist_i [0:29], hist_q [0:29];
    reg signed [18:0] snapshot_i [0:7], snapshot_q [0:7];
    reg signed [17:0] middle_i,middle_q;
    reg [GW-1:0] group_index;
    reg working, odd;
    wire last_issue = group_index == FOLD-1;
    wire advance = !rst && (!out_valid || out_ready);
    // The engine advances even if this particular input must wait.
    // On the last issue edge, DSPs read the old snapshot while we may capture the next.
    assign in_ready = advance && (!odd || !working || last_issue);

    reg signed [35:0] product_i [0:LANES-1], product_q [0:LANES-1];
    reg signed [39:0] adjust_i [0:LANES-1], adjust_q [0:LANES-1];
    wire signed [39:0] fixed_i [0:3], fixed_q [0:3];
    reg pvalid,pfirst,plast,svalid,sfirst,slast,tvalid;
    reg signed [39:0] pcenter_i,pcenter_q,scenter_i,scenter_q;
    reg signed [39:0] sums_i,sums_q,acc_i,acc_q,total_i,total_q;
    wire signed [39:0] next_i = (sfirst ? scenter_i : acc_i) + sums_i;
    wire signed [39:0] next_q = (sfirst ? scenter_q : acc_q) + sums_q;

    function automatic signed [17:0] hb_coefficient;
        input [2:0] pair_index;
        begin
            case (pair_index)
            `include "hb_coeff.svh"
            default: hb_coefficient = 18'sd0;
            endcase
        end
    endfunction
    `include "round18.svh"

    genvar lane;
    generate for(lane=0;lane<4;lane=lane+1) begin: mac
        if(lane<LANES) begin: used_lane
            localparam integer SHIFT=$clog2(LANES);
            wire [SHIFT-1:0] lane_index=lane;
            wire [2:0] tap={group_index,lane_index};
            wire signed [18:0] si=snapshot_i[tap],sq=snapshot_q[tap];
            wire signed [17:0] c=hb_coefficient(tap);
            wire signed [39:0] wide_c=$signed({{22{c[17]}},c}) <<< 18;
            // The 19-bit preadd is exact. An 18x18 hard multiplier handles
            // its signed low word; +/- c*2^18 restores the displaced sign.
            always @(posedge clk) if(advance && working) begin
                product_i[lane] <= $signed(si[17:0])*c;
                product_q[lane] <= $signed(sq[17:0])*c;
                adjust_i[lane] <= si[18]==si[17] ? 40'sd0 : (si[18] ? -wide_c:wide_c);
                adjust_q[lane] <= sq[18]==sq[17] ? 40'sd0 : (sq[18] ? -wide_c:wide_c);
            end
            assign fixed_i[lane] = $signed({{4{product_i[lane][35]}},product_i[lane]}) + adjust_i[lane];
            assign fixed_q[lane] = $signed({{4{product_q[lane][35]}},product_q[lane]}) + adjust_q[lane];
        end else begin: unused_lane
            assign fixed_i[lane]=40'sd0;
            assign fixed_q[lane]=40'sd0;
        end
    end endgenerate
    integer j;
    always @(posedge clk) begin
        if(rst) begin
            out_valid<=0; pvalid<=0; svalid<=0; tvalid<=0;
            working<=0; group_index<=0; odd<=0;
            for(j=0;j<30;j=j+1) begin hist_i[j]<=0;hist_q[j]<=0;end
        end else if(advance) begin
            pvalid<=working;
            if(working) begin
                pfirst<=group_index==0;plast<=last_issue;
                pcenter_i<=$signed({{22{middle_i[17]}},middle_i}) <<< 16;
                pcenter_q<=$signed({{22{middle_q[17]}},middle_q}) <<< 16;
                if(last_issue) working<=0;
                else group_index<=group_index+1'b1;
            end
            if(in_valid && in_ready) begin
                odd<=!odd;
                for(j=29;j>0;j=j-1) begin hist_i[j]<=hist_i[j-1];hist_q[j]<=hist_q[j-1];end
                hist_i[0]<=in_i;hist_q[0]<=in_q;
                if(odd) begin
                    working<=1;
                    group_index<=0;
                    snapshot_i[0]<=$signed(in_i)+$signed(hist_i[29]);
                    snapshot_q[0]<=$signed(in_q)+$signed(hist_q[29]);
                    for(j=1;j<8;j=j+1) begin
                        snapshot_i[j]<=$signed(hist_i[2*j-1])+$signed(hist_i[29-2*j]);
                        snapshot_q[j]<=$signed(hist_q[2*j-1])+$signed(hist_q[29-2*j]);
                    end
                    middle_i<=hist_i[14];middle_q<=hist_q[14];
                end
            end
            svalid<=pvalid;
            if(pvalid) begin
                sums_i<=(fixed_i[0]+fixed_i[1])+(fixed_i[2]+fixed_i[3]);
                sums_q<=(fixed_q[0]+fixed_q[1])+(fixed_q[2]+fixed_q[3]);
                sfirst<=pfirst;slast<=plast;
                scenter_i<=pcenter_i;scenter_q<=pcenter_q;
            end
            tvalid<=svalid&&slast;
            if(svalid) begin
                acc_i<=next_i;acc_q<=next_q;
                if(slast)begin total_i<=next_i;total_q<=next_q;end
            end
            out_valid<=tvalid;
            if(tvalid) begin out_i<=round_clip18(total_i,17);out_q<=round_clip18(total_q,17);end
        end
    end
endmodule
