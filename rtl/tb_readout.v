module tb_readout;
  reg [175:0] features;
  wire [1:0] action;
  reg [175:0] vectors [0:99];
  reg [3:0] expected [0:99];
  integer i,errors;
  readout dut(.features(features),.action(action));
  initial begin
    $readmemh("rtl/vectors.hex",vectors);
    $readmemh("rtl/expected.hex",expected);
    errors=0;
    for(i=0;i<100;i=i+1) begin
      features=vectors[i]; #1;
      if(action !== expected[i][1:0]) begin
        $display("MISMATCH %0d got %0d expected %0d",i,action,expected[i]);
        errors=errors+1;
      end
    end
    if(errors==0) $display("PASS: 100/100 fixed-point readout vectors");
    else $display("FAIL: %0d mismatches",errors);
    $finish;
  end
endmodule
