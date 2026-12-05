`timescale 1ns/1ps
module tb_bridge;
    reg clk=0;
    always #5 clk=~clk;
    reg rst=1, iv=0, rr=0;
    wire ir,ov;
    reg signed [15:0] ii=0,iq=0;
    wire signed [15:0] oi,oq;
    reg [31:0] step=32'h38000000;
    stream_ddc #(.SHARED(1)) dut(clk,rst,iv,ir,ii,iq,step,ov,rr,oi,oq);
    string source,destination;
    integer src,dst,n, got_i, got_q,in_count=0,out_count=0,cycle=0,blocked_in=0,blocked_out=0,mode=0;
    reg prev_stall=0,holds=0;
    reg [31:0] saved=0;

    initial begin
        if(!$value$plusargs("src=%s",source)||!$value$plusargs("dst=%s",destination)||!$value$plusargs("n=%d",n))
            $fatal(1,"src,dst,n required");
        if($value$plusargs("mode=%d",mode)) begin end
        src=$fopen(source,"r");dst=$fopen(destination,"w");
        if(!src||!dst||n%4)$fatal(1,"file error or input not divisible by 4");
        repeat(4) @(negedge clk);rst=0;
        for(cycle=0;cycle<4*n+256;cycle=cycle+1)begin
            rr= (mode==0) || (cycle%237>=70);
            if(!holds) begin
                iv=in_count<n;
                if(iv)begin
                    if($fscanf(src,"%d %d",got_i,got_q)!=2)$fatal(1,"input truncated");
                    ii=got_i[15:0];iq=got_q[15:0];
                end
            end
            @(posedge clk);
            if(prev_stall&&(ov!==1||{oi,oq}!==saved))$fatal(1,"output changed under backpressure");
            holds=iv&&!ir;
            if(holds)blocked_in=blocked_in+1;
            if(iv&&ir)in_count=in_count+1;
            if(ov&&rr)begin
                $fdisplay(dst,"%0d,%0d",$signed(oi),$signed(oq));
                out_count=out_count+1;
                if(out_count>n/4)$fatal(1,"extra output");
            end
            prev_stall=ov&&!rr;
            if(prev_stall)begin saved={oi,oq};blocked_out=blocked_out+1;end
            @(negedge clk);
            if(in_count==n&&out_count==n/4)begin
                iv=0;rr=1;
                repeat(30)begin @(posedge clk);if(ov)$fatal(1,"unexpected tail");@(negedge clk);end
                $fclose(src);$fclose(dst);
                $display("PASS input=%d output=%d in_stall=%d out_stall=%d",in_count,out_count,blocked_in,blocked_out);
                $finish;
            end
        end
        $fatal(1,"timeout in=%0d out=%0d",in_count,out_count);
    end
endmodule
