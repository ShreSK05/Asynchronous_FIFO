`timescale 1ns / 1ps

module ram(
    input write_clk, read_clk,
    input write_rst, read_rst,
    input we, re,
    input [7:0] write_data,
    input [5:0] write_address,
    input [5:0] read_address,
    output reg [7:0] read_data
);

reg [7:0] mem [0:63];
integer i;

// Write port
always @(posedge write_clk or posedge write_rst) begin
    if(write_rst)
        // On reset, clear the memory.
        for(i=0; i<64; i=i+1) mem[i] <= 8'b0;
    else if(we)
        mem[write_address] <= write_data;
end

// Read port
always @(posedge read_clk or posedge read_rst) begin
    if(read_rst) 
        read_data <= 8'b0;
    else if(re) 
        read_data <= mem[read_address];
end

endmodule
`timescale 1ns / 1ps

module fifo_controller(
    input write_clk,
    input write_rst, read_rst,
    input write_en, read_en,
    input [7:0] write_data,
    output reg [6:0] seg,
    output [7:0] read_data,
    output reg dp,
    output reg [3:0] an,
    output full,
    output empty
    // The 'read_data' port has been removed from the output list.
    // It is an internal signal, not one that connects to an external pin.
);


// Internal registers
reg [5:0] wptr_bin = 0, rptr_bin = 0;           // Binary pointers
reg [5:0] wptr_gray = 0, rptr_gray = 0;          // Gray-coded pointers
reg [5:0] wptr_gray_sync = 0, rptr_gray_sync = 0; // Synchronized Gray pointers

reg [19:0] clk_div;
reg read_clk;

// Internal wire for data read from RAM
// This was previously an output port, but it's only used internally
// to drive the 7-segment display logic.

// Enable signals
wire we, re;

// Binary <-> Gray Conversion Functions
function [5:0] bin2gray;
    input [5:0] bin;
    bin2gray = bin ^ (bin >> 1);
endfunction

function [5:0] gray2bin;
    input [5:0] gray;
    integer i;
    begin
        gray2bin[5] = gray[5];
        for (i = 4; i >= 0; i = i - 1)
            gray2bin[i] = gray2bin[i + 1] ^ gray[i];
    end
endfunction


// Generate slower read clock from write clock
always @(posedge write_clk or posedge write_rst) begin
    if(write_rst) begin
        clk_div <= 0;
        read_clk <= 0;
    end else begin
        clk_div <= clk_div + 1;
        // The divisor value here (5) creates a read_clk that is 1/12th the frequency of write_clk
        if(clk_div == 5) begin
            clk_div <= 0;
            read_clk <= ~read_clk;
        end
    end
end

// Write pointer logic
always @(posedge write_clk or posedge write_rst) begin
    if(write_rst) begin
        wptr_bin <= 0;
        wptr_gray <= 0;
    end else if(we) begin
        wptr_bin <= wptr_bin + 1;
        wptr_gray <= bin2gray(wptr_bin + 1);
    end
end


// Read pointer logic
always @(posedge read_clk or posedge read_rst) begin
    if(read_rst) begin
        rptr_bin <= 0;
        rptr_gray <= 0;
    end else if(re) begin
        rptr_bin <= rptr_bin + 1;
        rptr_gray <= bin2gray(rptr_bin + 1);
    end
end


// Cross-domain synchronization
always @(posedge write_clk) rptr_gray_sync <= rptr_gray;
always @(posedge read_clk)  wptr_gray_sync <= wptr_gray;


// Convert synchronized Gray -> Binary for comparison
wire [5:0] rptr_bin_sync = gray2bin(rptr_gray_sync);
wire [5:0] wptr_bin_sync = gray2bin(wptr_gray_sync);

// FIFO control: full and empty
wire [5:0] wptr_bin_next = wptr_bin + 6'd1;   // 6-bit increment so 63+1 wraps to 0
assign full  = (wptr_bin_next == rptr_bin_sync);
assign empty = (rptr_bin == wptr_bin_sync);

assign we = write_en & ~full;
assign re = read_en & ~empty;

// Dual-port RAM for FIFO storage
ram ram_inst(
    .write_clk(write_clk),
    .read_clk(read_clk),
    .write_rst(write_rst),
    .read_rst(read_rst),
    .we(we),
    .re(re),
    .write_data(write_data),
    .write_address(wptr_bin),
    .read_address(rptr_bin),
    .read_data(read_data) // Connect to internal wire
);



// 7-Segment Display Driver Logic
reg [15:0] refresh_counter = 0;  // controls refresh rate
reg [3:0] digit;                 // current 4-bit nibble to display
wire [1:0] sel;                  // select which digit is active

// Split the read_data (8-bit) into two hex digits (hi & lo)
wire [3:0] hi = read_data[7:4];
wire [3:0] lo = read_data[3:0];

wire [3:0] d2 = 4'h0;  // you can show FIFO status here later
wire [3:0] d3 = 4'h0;  // or leave blank for now

// Refresh rate generator
always @(posedge read_clk)
    refresh_counter <= refresh_counter + 1;

// Select which digit to show (4 digits = 2 bits)
assign sel = refresh_counter[15:14];

// Digit selection logic
always @(*) begin
    an = 4'b1111; // all off by default
    case(sel)
        2'b00: begin an = 4'b1110; digit = lo; end   // Rightmost digit
        2'b01: begin an = 4'b1101; digit = hi; end   // Next digit
        2'b10: begin an = 4'b1011; digit = d2; end   // Optional data
        2'b11: begin an = 4'b0111; digit = d3; end   // Optional data
        default: begin an = 4'b1111; digit = 4'h0; end
    endcase
end

// Decimal point always off
always @(*) dp = 1'b1;

// 7-Segment Decoder (Hexadecimal 0-F)
always @(*) begin
    case(digit)
        4'h0: seg = 7'b0000001; // 0
        4'h1: seg = 7'b1001111; // 1
        4'h2: seg = 7'b0010010; // 2
        4'h3: seg = 7'b0000110; // 3
        4'h4: seg = 7'b1001100; // 4
        4'h5: seg = 7'b0100100; // 5
        4'h6: seg = 7'b0100000; // 6
        4'h7: seg = 7'b0001111; // 7
        4'h8: seg = 7'b0000000; // 8
        4'h9: seg = 7'b0000100; // 9
        4'hA: seg = 7'b0001000; // A
        4'hB: seg = 7'b1100000; // b
        4'hC: seg = 7'b0110001; // C
        4'hD: seg = 7'b1000010; // d
        4'hE: seg = 7'b0110000; // E
        4'hF: seg = 7'b0111000; // F
        default: seg = 7'b1111111; // Off
    endcase
end

endmodule
