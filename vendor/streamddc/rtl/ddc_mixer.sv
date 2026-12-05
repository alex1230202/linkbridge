module ddc_mixer (
    input wire clk, rst,
    input wire in_valid, output wire in_ready,
    input wire signed [15:0] in_i, in_q,
    input wire [31:0] phase_step,
    output reg out_valid, input wire out_ready,
    output reg signed [17:0] out_i, out_q
);
    reg [31:0] phase;
    reg [15:0] sin_rom [0:1023];
    initial $readmemh("rtl/sine_q15.hex", sin_rom);

    wire [9:0] a = phase[31:22];
    wire [9:0] cosine_address = a + 10'd256;
    reg signed [15:0] cosine,sine, xi,xq;
    reg vrom,vprod;
    reg signed [31:0] ic, qs, qc, is_;
    wire signed [39:0] wide_ic = {{8{ic[31]}},ic};
    wire signed [39:0] wide_qs = {{8{qs[31]}},qs};
    wire signed [39:0] wide_qc = {{8{qc[31]}},qc};
    wire signed [39:0] wide_is = {{8{is_[31]}},is_};

    assign in_ready = !rst && (!out_valid || out_ready);
    `include "round18.svh"

    always @(posedge clk) begin
        if (rst) begin
            phase <= 0;
            vrom <= 0;
            vprod <= 0;
            out_valid <= 0;
        end else if (in_ready) begin
            vrom <= in_valid;
            vprod <= vrom;
            out_valid <= vprod;
            if (in_valid) begin
                cosine <= sin_rom[cosine_address];
                sine <= sin_rom[a];
                xi <= in_i;
                xq <= in_q;
                phase <= phase + phase_step;
            end
            if (vrom) begin
                ic <= xi * cosine;
                qs <= xq * sine;
                qc <= xq * cosine;
                is_ <= xi * sine;
            end
            if (vprod) begin
                out_i <= round_clip18(wide_ic + wide_qs,15);
                out_q <= round_clip18(wide_qc - wide_is,15);
            end
        end
    end
endmodule
