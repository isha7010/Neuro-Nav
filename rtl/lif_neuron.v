// Signed Q8 integer LIF demonstrator. Reset is synchronous and active-high.
module lif_neuron #(parameter WIDTH=16, LEAK_SHIFT=3, THRESHOLD=128)(
 input wire clk, input wire rst, input wire valid,
 input wire signed [WIDTH-1:0] synaptic_current,
 output reg spike, output reg signed [WIDTH-1:0] membrane
);
 reg signed [WIDTH:0] next_v;
 always @* begin
  next_v = $signed(membrane) - ($signed(membrane) >>> LEAK_SHIFT) + $signed(synaptic_current);
 end
 always @(posedge clk) begin
  if(rst) begin membrane <= 0; spike <= 0; end
  else if(valid) begin
   if(next_v >= THRESHOLD) begin membrane <= 0; spike <= 1; end
   else begin membrane <= next_v[WIDTH-1:0]; spike <= 0; end
  end else spike <= 0;
 end
endmodule
