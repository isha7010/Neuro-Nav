`timescale 1ns/1ps
module tb_lif_neuron;
reg clk=0,rst=1,valid=0;reg signed [15:0] current=0;
wire spike;wire signed [15:0] membrane;
lif_neuron dut(.clk(clk),.rst(rst),.valid(valid),.synaptic_current(current),.spike(spike),.membrane(membrane));
always #5 clk=~clk;
integer count=0;
initial begin
 #12; rst=0;valid=1;current=60;
 repeat(20) begin @(negedge clk); if(spike)count=count+1; end
 if(count==0) $fatal(1,"No spikes emitted");
 $display("PASS: emitted %0d spikes",count);$finish;
end
endmodule
