// Combinational trained readout: 11 unsigned Q8.8 features, 4 signed scores.
// Feature 0 is packed into input bits [15:0], feature 10 into [175:160].
// Scores are in scale/256 units. No LIF logic or physical FPGA timing here.
module readout(input wire [175:0] features, output reg [1:0] action);
  reg signed [7:0] weights [0:43];
  reg signed [31:0] bias [0:3];
  reg signed [31:0] scores [0:3];
  reg signed [31:0] best;
  integer i,j;
  initial begin
    $readmemh("rtl/weights.hex",weights);
    $readmemh("rtl/bias.hex",bias);
  end
  always @* begin
    for (i=0;i<4;i=i+1) begin
      scores[i]=bias[i];
      for (j=0;j<11;j=j+1)
        scores[i]=scores[i]+$signed(weights[i*11+j])*$signed({1'b0,features[j*16+:16]});
    end
    action=0;
    best=scores[0];
    for (i=1;i<4;i=i+1) begin
      if (scores[i]>best) begin best=scores[i];action=i;end
    end
  end
endmodule
