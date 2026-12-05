// Complex e^(-j phase) mixer, then two half-band /2 stages.
module stream_ddc #(parameter integer SHARED = 1) (
    input wire clk, rst,
    input wire in_valid, output wire in_ready,
    input wire signed [15:0] in_i, in_q,
    input wire [31:0] phase_step,
    output wire out_valid, input wire out_ready,
    output wire signed [15:0] out_i, out_q
);
    wire vm, rm, v1, r1;
    wire signed [17:0] mi, mq, h1i, h1q, h2i, h2q;
    ddc_mixer mixer (clk,rst,in_valid,in_ready,in_i,in_q,phase_step,vm,rm,mi,mq);
    generate if(SHARED) begin: folded
        halfband_folded #(.FOLD(2)) hb1 (clk,rst,vm,rm,mi,mq,v1,r1,h1i,h1q);
        halfband_folded #(.FOLD(4)) hb2 (clk,rst,v1,r1,h1i,h1q,out_valid,out_ready,h2i,h2q);
    end else begin: parallel_reference
        halfband_decim hb1 (clk,rst,vm,rm,mi,mq,v1,r1,h1i,h1q);
        halfband_decim hb2 (clk,rst,v1,r1,h1i,h1q,out_valid,out_ready,h2i,h2q);
    end endgenerate
    function automatic signed [15:0] clip16;
        input signed [17:0] sample;
        begin
            if (sample > 18'sd32767) clip16=16'sh7fff;
            else if (sample < -18'sd32768) clip16=16'sh8000;
            else clip16=sample[15:0];
        end
    endfunction
    assign out_i=clip16(h2i);
    assign out_q=clip16(h2q);
endmodule
