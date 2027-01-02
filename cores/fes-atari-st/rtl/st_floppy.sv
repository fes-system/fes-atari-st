// SPDX-License-Identifier: GPL-3.0-or-later
// Original WD1772/ST DMA register model for bounded raw .st geometries.
// Primary contracts: WD177X-00 datasheet and EmuTOS VERSION_1_4 bios/{fdc,dma}.h
// https://info-coach.fr/atari/documents/general/fd/WD177x-00.pdf
// https://github.com/emutos/emutos/tree/978e37569bff95841e42675d11fcc6799aad8483/bios
//
// One connected drive A; drive B is absent. side is raw YM2149 port-A bit 0:
// 1 selects side 0, 0 selects side 1. Media and RAM must share clk with this
// interface (a board adapter owns any CDC). A request stays stable until its
// valid/ready handshake; a full idle cycle separates successive requests.
// MMIO reads/writes complete once per asserted request. CPU register changes
// cannot change a pending media or DMA transfer. DMA only writes words wholly
// inside the original 520ST RAM window, excluding the read-only vector alias.
//
// Sector images omit flux, CRC and deleted-sector metadata. Step/spin-up timing
// is reduced; read-address/track, formatting, PIO streams and ACSI are absent.
//
// With ENABLE_TRACKS an image of raw tracks (fes.media.atari-st-floppy-tracks)
// plays as the disk itself would: the head of the shared floppy parts reads it, and
// the commands take the time that a WD1772 and a drive take, for copy protections
// measure that. Such a disk is write protected. Formatting, PIO streams and ACSI
// are absent here too.
module st_floppy #(
    parameter bit ENABLE_WRITE = 0,
    parameter bit ENABLE_TRACKS = 0,
    parameter integer COMMAND_DELAY_CYCLES = 64,
    parameter integer SYSTEM_CLOCK_HZ = 52224000,
    parameter integer INDEX_PERIOD_CYCLES = SYSTEM_CLOCK_HZ / 5
) (
    input  wire        clk,
    input  wire        reset,
    input  wire        cold_reset,
    input  wire        media_frozen,
    input  wire        mmio_req,
    input  wire [3:0]  mmio_addr,
    input  wire        mmio_write,
    input  wire [15:0] mmio_wdata,
    input  wire [1:0]  mmio_byte_enable,
    output reg  [15:0] mmio_rdata,
    output reg         mmio_ack,
    input  wire [1:0]  drive_select,
    input  wire        side,
    input  wire        media_ready,
    input  wire [31:0] media_size,
    output wire        media_req,
    output wire [21:0] media_addr,
    input  wire [7:0]  media_data,
    input  wire        media_valid,
    output wire        media_write_req,
    output wire [19:1] media_write_addr,
    output wire [15:0] media_write_data,
    input  wire        media_write_ready,
    output wire        media_write_busy,
    output wire        media_changed,
    output wire        dma_req,
    output wire [23:0] dma_addr,
    output wire        dma_write,
    output wire [15:0] dma_wdata,
    output wire [1:0]  dma_byte_enable,
    input  wire        dma_ready,
    input  wire [15:0] dma_rdata,
    output reg         irq
);
    localparam integer DELAY_BITS = $clog2(COMMAND_DELAY_CYCLES + 1);
    localparam integer INDEX_BITS = INDEX_PERIOD_CYCLES > 1 ?
                                    $clog2(INDEX_PERIOD_CYCLES) : 1;
    typedef enum logic [3:0] {
        IDLE, TYPE_I_WAIT, MEDIA_WAIT, MEDIA_GAP, DMA_WAIT, DMA_GAP, NO_DMA, WRITE_WAIT,
        // Commands on raw tracks.
        RAW_SPIN, RAW_BEGIN, RAW_STEP, RAW_STEP_WAIT, RAW_SETTLE, RAW_READ
    } state_t;
    state_t state;
    reg [8:0] dma_mode;
    reg [23:0] dma_base, dma_cursor;
    reg [7:0] sector_count, track_reg, sector_reg, data_reg;
    reg [7:0] head_track;
    reg step_direction;
    reg type_i, motor_on, record_error, lost_data, dma_error, drq;
    reg multi_sector, have_high_byte, writing;
    reg [19:0] media_cursor;
    reg [15:0] word_buffer;
    reg [7:0] sector_word;
    reg [DELAY_BITS-1:0] command_delay;
    reg [7:0] new_track, new_head;
    reg new_direction, seek_error;
    reg immediate_irq, force_on_index;
    reg [INDEX_BITS-1:0] index_count;
    reg [3:0] idle_revolutions;

    wire drive_a = drive_select == 2'b10;
    wire busy = state != IDLE || media_write_busy;

    // The drive with a disk of raw tracks, and the reading half of the WD1772.
    localparam [31:0] TRACK_IMAGE_BYTES = 32'd2752512;
    localparam [7:0] LAST_CYLINDER = 8'd83;
    localparam integer MS_BITS = $clog2(SYSTEM_CLOCK_HZ / 1000);
    reg raw;
    always @(posedge clk) raw <= ENABLE_TRACKS && !reset && media_ready && media_size == TRACK_IMAGE_BYTES;
    wire raw_index, raw_hole, raw_media_req;
    wire [21:0] raw_media_addr;
    wire read_done, read_valid, read_not_found, read_crc_error, read_deleted;
    wire [7:0] read_byte, read_id_c;
    reg read_start;
    reg [1:0] read_op;
    reg [7:0] command;
    reg [MS_BITS-1:0] ms_part;
    reg [3:0] ms_left;
    reg [2:0] spin_left;
    reg spun, stepped, crc_error, deleted, write_fault;
    wire ms_end = ms_part == 0 && ms_left == 0;
    localparam [1:0] READ_ID = 2'd0, READ_FIND = 2'd1, READ_SECTOR = 2'd2, READ_TRACK = 2'd3;
    generate if (ENABLE_TRACKS) begin : tracks
        wire ce, pulse, cell_end, cell_bit, mem_req, read_busy;
        wire [7:0] read_id_h, read_id_r, read_id_n;
        wire [20:0] mem_addr;
        reg index_q, low_byte, gap, mem_ack;
        reg [7:0] high_data, low_data;
        assign raw_hole = raw_index && !index_q;
        // The image comes a byte at a time.
        assign raw_media_req = mem_req && !gap && !mem_ack;
        assign raw_media_addr = {mem_addr, low_byte};
        always @(posedge clk) begin
            index_q <= raw_index;
            mem_ack <= 1'b0;
            gap <= 1'b0;
            if (reset) {index_q, low_byte, high_data, low_data} <= '0;
            else if (raw && raw_media_req && media_valid) begin
                gap <= 1'b1;
                low_byte <= !low_byte;
                if (!low_byte) high_data <= media_data;
                else begin low_data <= media_data; mem_ack <= 1'b1; end
            end
        end
        floppy_clock #(.CLOCK_HZ(SYSTEM_CLOCK_HZ)) drive_clock (.clk(clk), .rst(reset), .ce(ce));
        floppy_tracks head (
            .clk(clk), .rst(reset), .ce(ce), .turning(raw && motor_on && drive_a),
            .listening(state == RAW_SETTLE || state == RAW_READ),
            .track({head_track > LAST_CYLINDER ? LAST_CYLINDER[6:0] : head_track[6:0], !side}),
            .pulse(pulse), .index(raw_index),
            .mem_req(mem_req), .mem_addr(mem_addr), .mem_ack(mem_ack), .mem_rdata({high_data, low_data})
        );
        floppy_separator #(.CLOCK_HZ(SYSTEM_CLOCK_HZ)) separator (
            .clk(clk), .rst(reset), .pulse(pulse), .cell_end(cell_end), .cell_bit(cell_bit));
        floppy_reader reader (
            .clk(clk), .rst(reset), .cell_end(cell_end), .cell_bit(cell_bit), .index(raw_index),
            .start(read_start), .cancel(state != RAW_READ), .op(read_op),
            .want_c(track_reg), .want_r(sector_reg), .busy(read_busy), .done(read_done),
            .byte_valid(read_valid), .byte_data(read_byte),
            .not_found(read_not_found), .crc_error(read_crc_error), .deleted(read_deleted),
            .id_c(read_id_c), .id_h(read_id_h), .id_r(read_id_r), .id_n(read_id_n)
        );
        wire unused_read = ^{read_busy, read_id_h, read_id_r, read_id_n};
    end else begin : no_tracks
        assign {raw_index, raw_hole, raw_media_req, raw_media_addr} = '0;
        assign {read_done, read_valid, read_not_found, read_crc_error, read_deleted, read_byte, read_id_c} = '0;
        wire unused_start = read_start;
    end endgenerate

    // Its bytes go to RAM sixteen at a time, as the ST's DMA chip sends them: a
    // rest of fewer stays behind.
    reg [15:0] fifo [0:15];
    reg [3:0] fifo_in, fifo_out;
    reg [1:0] fifo_bursts;
    reg fifo_low;
    reg [7:0] fifo_high, fifo_words;
    reg [1:0] burst;
    localparam [1:0] BURST_IDLE = 2'd0, BURST_LOAD = 2'd1, BURST_WRITE = 2'd2, BURST_GAP = 2'd3;
    wire fifo_on = dma_mode[7] && !dma_mode[8] && !dma_mode[6];
    wire fifo_takes = fifo_on && sector_count != 0;
    wire fifo_push = ENABLE_TRACKS && read_valid && fifo_takes && fifo_low;
    // Loaded with every dma_cursor update, so the DMA request needs no compare.
    reg dma_address_valid;
    // A burst outside RAM goes nowhere, and the DMA chip doesn't know.
    wire burst_done = burst == BURST_WRITE && (dma_ready || !dma_address_valid);
    always @(posedge clk) if (fifo_push) fifo[fifo_in] <= {fifo_high, read_byte};

    wire index_pulse = raw ? raw_hole : motor_on && media_ready && drive_a &&
                       index_count == INDEX_BITS'(INDEX_PERIOD_CYCLES - 1);
    // Even byte addresses 8-7fffe, tested on the bits those bounds depend on.
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic bit dma_word_valid(input [23:0] address);
    /* verilator lint_on UNUSEDSIGNAL */
        dma_word_valid = !address[0] && ~|address[23:19] && |address[18:3];
    endfunction
    // Ordinary IRQ clears on status/new-command. A D8 immediate IRQ remains
    // latched until D0, as specified for WD1772 Type IV commands.
    wire [7:0] raw_status = {
        motor_on, type_i || write_fault, type_i ? spun : deleted, record_error, crc_error,
        type_i ? head_track == 0 : lost_data, type_i ? raw_index : drq, busy
    };
    wire [7:0] fdc_status = raw && drive_a ? raw_status : {
        motor_on, drive_a && (!ENABLE_WRITE || !media_ready), type_i, record_error, 1'b0,
        type_i ? (drive_a && head_track == 0) : lost_data,
        type_i ? index_pulse : drq, busy
    };
    wire known_mmio = mmio_addr[3:1] == 3'd2 || mmio_addr[3:1] == 3'd3 ||
                      mmio_addr[3:1] == 3'd4 || mmio_addr[3:1] == 3'd5 ||
                      mmio_addr[3:1] == 3'd6;
    wire word_access = mmio_byte_enable == 2'b11;
    wire accept_mmio = mmio_req && !mmio_ack && known_mmio;
    wire write_command = accept_mmio && mmio_write && word_access &&
                         mmio_addr[3:1] == 3'd2 && !dma_mode[4] &&
                         !dma_mode[3] && dma_mode[2:1] == 2'd0;
    wire force_command = write_command && mmio_wdata[7:4] == 4'hd;
    reg [15:0] read_value;
    always @* begin
        read_value = 16'hffff;
        case (mmio_addr[3:1])
            3'd2: if (word_access) begin
                if (dma_mode[4]) read_value = {8'hff, sector_count};
                else if (!dma_mode[3]) begin
                    case (dma_mode[2:1])
                        2'd0: read_value = {8'hff, fdc_status};
                        2'd1: read_value = {8'hff, track_reg};
                        2'd2: read_value = {8'hff, sector_reg};
                        2'd3: read_value = {8'hff, data_reg};
                    endcase
                end
            end
            3'd3: read_value = {13'd0, drq, sector_count != 0, !dma_error};
            3'd4: read_value = {8'hff, dma_base[23:16]};
            3'd5: read_value = {8'hff, dma_base[15:8]};
            3'd6: read_value = {8'hff, dma_base[7:0]};
            default: ;
        endcase
    end

    assign media_req = raw ? raw_media_req : state == MEDIA_WAIT && !reset;
    assign media_addr = raw ? raw_media_addr : {2'd0, media_cursor};
    // Removal also withdraws a word that has not reached RAM yet. A shared
    // memory controller may drain a command it already issued, without
    // returning that old completion to this canceled transfer.
    wire writer_dma_req;
    wire [23:0] writer_dma_addr;
    wire writer_ready, writer_error;
    wire writer_req = ENABLE_WRITE && state == WRITE_WAIT && media_ready && drive_a && !reset;
    st_floppy_writer writer (
        .clk(clk), .cold_reset(cold_reset), .frozen(media_frozen),
        .job_req(writer_req), .job_ram_addr(dma_cursor), .job_media_addr(media_cursor[19:1]),
        .job_ready(writer_ready), .job_error(writer_error), .busy(media_write_busy), .changed(media_changed),
        .dma_req(writer_dma_req), .dma_addr(writer_dma_addr), .dma_ready(dma_ready), .dma_data(dma_rdata),
        .media_req(media_write_req), .media_addr(media_write_addr), .media_data(media_write_data),
        .media_ready(media_write_ready)
    );
    assign dma_req = writer_dma_req || (state == DMA_WAIT && dma_address_valid &&
                     media_ready && drive_a && !reset) ||
                     (ENABLE_TRACKS && burst == BURST_WRITE && dma_address_valid && !reset);
    assign dma_addr = writer_dma_req ? writer_dma_addr : dma_cursor;
    assign dma_write = !writer_dma_req;
    assign dma_wdata = word_buffer;
    assign dma_byte_enable = 2'b11;

    // Where the next step on raw tracks goes: a seek compares, a step repeats or says so.
    wire raw_inward = command[6:5] == 2'b00 ? data_reg > track_reg :
                      command[6] ? !command[5] : step_direction;

    integer computed_head;
    integer computed_track;
    reg computed_direction;
    // Physical geometry comes from the committed upload length, never from
    // the guest-writable boot sector. All supported sizes identify one shape.
    reg [7:0] media_tracks;
    reg two_heads, ten_sectors;
    always @* begin
        media_tracks = 0;
        two_heads = 0;
        ten_sectors = 0;
        case (media_size)
            32'd368640: begin media_tracks = 8'd80; two_heads = 1'b0; ten_sectors = 1'b0; end
            32'd409600: begin media_tracks = 8'd80; two_heads = 1'b0; ten_sectors = 1'b1; end
            32'd737280: begin media_tracks = 8'd80; two_heads = 1'b1; ten_sectors = 1'b0; end
            32'd819200: begin media_tracks = 8'd80; two_heads = 1'b1; ten_sectors = 1'b1; end
            32'd373248: begin media_tracks = 8'd81; two_heads = 1'b0; ten_sectors = 1'b0; end
            32'd414720: begin media_tracks = 8'd81; two_heads = 1'b0; ten_sectors = 1'b1; end
            32'd746496: begin media_tracks = 8'd81; two_heads = 1'b1; ten_sectors = 1'b0; end
            32'd829440: begin media_tracks = 8'd81; two_heads = 1'b1; ten_sectors = 1'b1; end
            32'd377856: begin media_tracks = 8'd82; two_heads = 1'b0; ten_sectors = 1'b0; end
            32'd419840: begin media_tracks = 8'd82; two_heads = 1'b0; ten_sectors = 1'b1; end
            32'd755712: begin media_tracks = 8'd82; two_heads = 1'b1; ten_sectors = 1'b0; end
            32'd839680: begin media_tracks = 8'd82; two_heads = 1'b1; ten_sectors = 1'b1; end
            default: ;
        endcase
    end
    wire [7:0] last_sector = ten_sectors ? 8'd10 : 8'd9;
    wire geometry_valid = media_tracks != 0 && (two_heads || side);
    wire [8:0] track_slot = two_heads ? {track_reg, 1'b0} + 9'(!side) : {1'b0, track_reg};
    wire [12:0] sector_slot = ten_sectors ?
        ({4'd0, track_slot} << 3) + ({4'd0, track_slot} << 1) :
        ({4'd0, track_slot} << 3) + {4'd0, track_slot};
    wire [19:0] sector_offset = ({7'd0, sector_slot} + 20'(sector_reg) - 20'd1) << 9;
    // These reserved/word-pair bits have no original-ST behavior.
    wire unused_inputs = mmio_addr[0] ^ (^mmio_wdata[15:9]) ^
                         dma_mode[5] ^ dma_mode[0] ^ command[3];
    always @* begin
        computed_head = int'(head_track);
        computed_track = int'(track_reg);
        computed_direction = step_direction;
        case (mmio_wdata[7:4])
            4'h0: begin
                computed_head = 0;
                computed_track = 0;
                computed_direction = 1'b0;
            end
            4'h1: begin
                computed_head = int'(head_track) + int'(data_reg) - int'(track_reg);
                computed_track = int'(data_reg);
                computed_direction = data_reg >= track_reg;
            end
            4'h2, 4'h3: begin
                computed_head = computed_head + (step_direction ? 1 : -1);
                if (mmio_wdata[4])
                    computed_track = computed_track + (step_direction ? 1 : -1);
            end
            4'h4, 4'h5: begin
                computed_head = computed_head + 1;
                if (mmio_wdata[4]) computed_track = computed_track + 1;
                computed_direction = 1'b1;
            end
            4'h6, 4'h7: begin
                computed_head = computed_head - 1;
                if (mmio_wdata[4]) computed_track = computed_track - 1;
                computed_direction = 1'b0;
            end
            default: ;
        endcase
        if (computed_head < 0) computed_head = 0;
        if (computed_head > 255) computed_head = 255;
        if (computed_track < 0) computed_track = 0;
        if (computed_track > 255) computed_track = 255;
    end
    always @(posedge clk) begin
        if (reset) begin
            state <= IDLE;
            dma_mode <= 9'd0;
            dma_base <= 24'd0;
            dma_cursor <= 24'd0;
            dma_address_valid <= 1'b0;
            sector_count <= 8'd0;
            track_reg <= 8'd0;
            sector_reg <= 8'd1;
            data_reg <= 8'd0;
            head_track <= 8'd0;
            step_direction <= 1'b0;
            type_i <= 1'b1;
            motor_on <= 1'b0;
            record_error <= 1'b0;
            lost_data <= 1'b0;
            dma_error <= 1'b0;
            drq <= 1'b0;
            irq <= 1'b0;
            multi_sector <= 1'b0;
            have_high_byte <= 1'b0;
            writing <= 1'b0;
            media_cursor <= 20'd0;
            word_buffer <= 16'd0;
            sector_word <= 8'd0;
            command_delay <= '0;
            new_track <= 8'd0;
            new_head <= 8'd0;
            new_direction <= 1'b0;
            seek_error <= 1'b0;
            immediate_irq <= 1'b0;
            force_on_index <= 1'b0;
            index_count <= '0;
            idle_revolutions <= 4'd0;
            {read_start, read_op, command, ms_part, ms_left, spin_left} <= '0;
            {spun, stepped, crc_error, deleted, write_fault} <= '0;
            {fifo_in, fifo_out, fifo_bursts, fifo_low, fifo_high, fifo_words, burst} <= '0;
            mmio_rdata <= 16'hffff;
            mmio_ack <= 1'b0;
        end else begin
            // A sector image has no index metadata; a 300 RPM virtual spindle
            // provides the Type I IP bit, D4 IRQ and idle motor shutdown.
            if (!motor_on || !media_ready || !drive_a || raw) index_count <= '0;
            else if (index_pulse) index_count <= '0;
            else index_count <= index_count + 1'b1;
            if (index_pulse && force_on_index) irq <= 1'b1;
            if (index_pulse && !busy) begin
                if (idle_revolutions == 4'd8) motor_on <= 1'b0;
                else idle_revolutions <= idle_revolutions + 1'b1;
            end
            if (!motor_on) spun <= 1'b0;
            read_start <= 1'b0;
            if (ms_part != 0) ms_part <= ms_part - 1'b1;
            else if (ms_left != 0) begin
                ms_left <= ms_left - 1'b1;
                ms_part <= MS_BITS'(SYSTEM_CLOCK_HZ / 1000 - 1);
            end
            // Backend progress is independent of CPU register selection.
            case (state)
                IDLE: ;
                TYPE_I_WAIT: begin
                    if (command_delay != 0) command_delay <= command_delay - 1'b1;
                    else begin
                        track_reg <= new_track;
                        head_track <= new_head;
                        step_direction <= new_direction;
                        record_error <= seek_error;
                        state <= IDLE;
                        irq <= 1'b1;
                    end
                end
                MEDIA_WAIT: begin
                    if (!media_ready || !drive_a) begin
                        state <= IDLE;
                        record_error <= 1'b1;
                        drq <= 1'b0;
                        irq <= 1'b1;
                    end else if (media_valid) begin
                        data_reg <= media_data;
                        media_cursor <= media_cursor + 1'b1;
                        drq <= 1'b1;
                        if (!have_high_byte) begin
                            word_buffer[15:8] <= media_data;
                            have_high_byte <= 1'b1;
                            state <= MEDIA_GAP;
                        end else begin
                            word_buffer[7:0] <= media_data;
                            have_high_byte <= 1'b0;
                            state <= DMA_WAIT;
                        end
                    end
                end
                MEDIA_GAP: begin
                    drq <= 1'b0;
                    state <= MEDIA_WAIT;
                end
                DMA_WAIT: begin
                    if (!media_ready || !drive_a) begin
                        state <= IDLE;
                        record_error <= 1'b1;
                        drq <= 1'b0;
                        irq <= 1'b1;
                    end else if (!dma_address_valid) begin
                        state <= IDLE;
                        dma_error <= 1'b1;
                        lost_data <= 1'b1;
                        drq <= 1'b0;
                        irq <= 1'b1;
                    end else if (dma_ready) begin
                        dma_cursor <= dma_cursor + 24'd2;
                        dma_address_valid <= dma_word_valid(dma_cursor + 24'd2);
                        dma_base <= dma_cursor + 24'd2;
                        drq <= 1'b0;
                        state <= DMA_GAP;
                        if (sector_word == 8'hff) begin
                            sector_count <= sector_count - 1'b1;
                            sector_word <= 8'd0;
                            if (!multi_sector) begin
                                state <= IDLE;
                                irq <= 1'b1;
                            end else begin
                                sector_reg <= sector_reg + 1'b1;
                                if (sector_reg == last_sector) begin
                                    record_error <= 1'b1;
                                    state <= IDLE;
                                    irq <= 1'b1;
                                end else if (sector_count == 8'd1) begin
                                    // The FDC keeps reading after DMA is full.
                                    // Software must terminate with D0/D8. No
                                    // additional RAM write may escape the count.
                                    state <= NO_DMA;
                                    drq <= 1'b1;
                                end
                            end
                        end else sector_word <= sector_word + 1'b1;
                    end
                end
                DMA_GAP: state <= writing ? WRITE_WAIT : MEDIA_WAIT;
                WRITE_WAIT: begin
                    if (!media_ready || !drive_a) begin
                        state <= IDLE; record_error <= 1; drq <= 0; irq <= 1;
                    end else if (writer_ready) begin
                        drq <= 0;
                        if (writer_error) begin
                            state <= IDLE; dma_error <= 1; lost_data <= 1; irq <= 1;
                        end else begin
                            dma_cursor <= dma_cursor + 24'd512;
                            dma_address_valid <= dma_word_valid(dma_cursor + 24'd512);
                            dma_base <= dma_cursor + 24'd512;
                            sector_count <= sector_count - 1'b1;
                            if (!multi_sector) begin state <= IDLE; irq <= 1; end
                            else begin
                                sector_reg <= sector_reg + 1'b1;
                                media_cursor <= media_cursor + 20'd512;
                                if (sector_reg == last_sector) begin
                                    record_error <= 1; state <= IDLE; irq <= 1;
                                end else if (sector_count == 1) begin
                                    state <= NO_DMA; drq <= 1;
                                end else state <= DMA_GAP;
                            end
                        end
                    end
                end
                NO_DMA: begin
                    if (!media_ready || !drive_a) begin
                        state <= IDLE;
                        record_error <= 1'b1;
                        drq <= 1'b0;
                        irq <= 1'b1;
                    end
                end
                RAW_SPIN: if (raw_hole) begin
                    spin_left <= spin_left - 1'b1;
                    if (spin_left == 3'd1) begin spun <= 1'b1; state <= RAW_BEGIN; end
                end
                RAW_BEGIN: begin
                    stepped <= 1'b0;
                    ms_left <= 4'd15; ms_part <= '0;
                    read_op <= !command[6] ? READ_SECTOR : command[5] ? READ_TRACK : READ_ID;
                    if (!command[7]) begin
                        read_op <= READ_FIND;
                        state <= RAW_STEP;
                        if (command[6:4] == 3'd0) begin track_reg <= 8'hff; data_reg <= 8'd0; end
                    end else if (command[6:5] == 2'b01 || command[6:4] == 3'b111) begin
                        write_fault <= 1'b1; state <= IDLE; irq <= 1'b1;
                    end else begin
                        state <= command[2] ? RAW_SETTLE : RAW_READ;
                        read_start <= !command[2];
                    end
                end
                // One step, or the end of a Type I command.
                RAW_STEP: begin
                    ms_left <= 4'd15; ms_part <= '0;
                    if (command[6:5] != 2'b00 ? stepped : track_reg == data_reg ||
                        (head_track == 0 && data_reg < track_reg)) begin
                        if (command[6:5] == 2'b00 && data_reg != track_reg) track_reg <= 8'd0;
                        state <= command[2] ? RAW_SETTLE : IDLE;
                        if (!command[2]) irq <= 1'b1;
                    end else begin
                        stepped <= 1'b1;
                        step_direction <= raw_inward;
                        if (command[6:5] == 2'b00 || command[4])
                            track_reg <= raw_inward ? track_reg + 1'b1 : track_reg - 1'b1;
                        if (raw_inward && head_track < LAST_CYLINDER) head_track <= head_track + 1'b1;
                        if (!raw_inward && head_track != 0) head_track <= head_track - 1'b1;
                        state <= RAW_STEP_WAIT;
                        case (command[1:0])
                            2'd0: ms_left <= 4'd6;
                            2'd1: ms_left <= 4'd12;
                            2'd2: ms_left <= 4'd2;
                            2'd3: ms_left <= 4'd3;
                        endcase
                    end
                end
                RAW_STEP_WAIT: if (ms_end) state <= RAW_STEP;
                RAW_SETTLE: if (ms_end) begin state <= RAW_READ; read_start <= 1'b1; end
                RAW_READ: if (read_done) begin
                    record_error <= read_not_found;
                    crc_error <= read_crc_error;
                    if (read_op == READ_SECTOR) deleted <= read_deleted;
                    if (read_op == READ_ID && !read_not_found) sector_reg <= read_id_c;
                    if (read_op == READ_SECTOR && command[4] && !read_not_found && !read_crc_error) begin
                        sector_reg <= sector_reg + 1'b1;
                        read_start <= 1'b1;
                    end else begin state <= IDLE; irq <= 1'b1; end
                end
                default: state <= IDLE;
            endcase
            if (state >= RAW_SPIN && (!raw || !drive_a)) begin       // no disk under the head
                state <= IDLE; record_error <= 1'b1; irq <= 1'b1;
            end
            if (ENABLE_TRACKS && read_valid) begin
                data_reg <= read_byte;
                if (fifo_takes) begin
                    fifo_low <= !fifo_low;
                    if (!fifo_low) fifo_high <= read_byte;
                    else fifo_in <= fifo_in + 1'b1;
                    dma_error <= 1'b0;
                end else if (fifo_on) dma_error <= 1'b1;     // it still takes the byte from the WD1772
                else begin lost_data <= 1'b1; drq <= 1'b1; end
            end
            if (ENABLE_TRACKS) begin
                fifo_bursts <= fifo_bursts + 2'(fifo_push && fifo_in[2:0] == 3'd7) -
                               2'(burst_done && fifo_out[2:0] == 3'd7);
                case (burst)
                    BURST_IDLE: if (fifo_bursts != 0) burst <= BURST_LOAD;
                    BURST_LOAD: begin
                        dma_cursor <= dma_base;
                        dma_address_valid <= dma_word_valid(dma_base);
                        word_buffer <= fifo[fifo_out];
                        burst <= BURST_WRITE;
                    end
                    BURST_WRITE: if (burst_done) begin
                        dma_base <= dma_cursor + 24'd2;
                        fifo_out <= fifo_out + 1'b1;
                        fifo_words <= fifo_words + 1'b1;
                        if (fifo_words == 8'hff) sector_count <= sector_count - 1'b1;
                        burst <= BURST_GAP;
                    end
                    BURST_GAP: burst <= fifo_out[2:0] == 0 ? BURST_IDLE : BURST_LOAD;
                endcase
            end

            if (!mmio_req) mmio_ack <= 1'b0;
            else if (accept_mmio) begin
                mmio_ack <= 1'b1;
                mmio_rdata <= read_value;
                if (!mmio_write && word_access && mmio_addr[3:1] == 3'd2 &&
                    !dma_mode[4] && !dma_mode[3] && dma_mode[2:1] == 2'd0 &&
                    !immediate_irq)
                    irq <= 1'b0;
                if (mmio_write) begin
                    case (mmio_addr[3:1])
                        3'd3: if (word_access) begin
                            dma_mode <= mmio_wdata[8:0];
                            if ((!busy || raw) && dma_mode[8] != mmio_wdata[8]) begin
                                {fifo_in, fifo_out, fifo_bursts, fifo_low, fifo_words, burst} <= '0;
                                dma_error <= 1'b0;
                                sector_count <= 8'd0;
                                drq <= 1'b0;
                            end
                        end
                        3'd4: if (mmio_byte_enable[0] && (!busy || raw))
                            dma_base[23:16] <= mmio_wdata[7:0];
                        3'd5: if (mmio_byte_enable[0] && (!busy || raw))
                            dma_base[15:8] <= mmio_wdata[7:0];
                        3'd6: if (mmio_byte_enable[0] && (!busy || raw))
                            dma_base[7:0] <= {mmio_wdata[7:1], 1'b0};
                        3'd2: if (word_access) begin
                            if (dma_mode[4]) begin
                                if (!busy || raw) begin sector_count <= mmio_wdata[7:0]; fifo_words <= 8'd0; end
                            end else if (!dma_mode[3] && (!busy || raw)) begin
                                case (dma_mode[2:1])
                                    2'd1: track_reg <= mmio_wdata[7:0];
                                    2'd2: sector_reg <= mmio_wdata[7:0];
                                    2'd3: data_reg <= mmio_wdata[7:0];
                                    default: ;
                                endcase
                            end
                        end
                        default: ;
                    endcase
                end
            end

            // A force command cancels future requests. A backend handshake on
            // this same edge is already accepted and still advances the cursor.
            if (force_command) begin
                state <= IDLE;
                if (!busy) begin
                    type_i <= 1'b1;
                    record_error <= 1'b0;
                    lost_data <= 1'b0;
                    drq <= 1'b0;
                end
                force_on_index <= mmio_wdata[2];
                if (mmio_wdata[3:0] == 4'd0) begin
                    immediate_irq <= 1'b0;
                    irq <= 1'b0;
                end else if (mmio_wdata[3]) begin
                    immediate_irq <= 1'b1;
                    irq <= 1'b1;
                end
                have_high_byte <= 1'b0;
            end else if (write_command && !busy) begin
                if (!immediate_irq) irq <= 1'b0;
                force_on_index <= 1'b0;
                drq <= 1'b0;
                record_error <= 1'b0;
                lost_data <= 1'b0;
                motor_on <= 1'b1;
                idle_revolutions <= 4'd0;
                have_high_byte <= 1'b0;
                type_i <= !mmio_wdata[7];
                {crc_error, deleted, write_fault} <= '0;
                if (raw && drive_a) begin
                    command <= mmio_wdata[7:0];
                    spin_left <= 3'd6;
                    state <= !motor_on && !mmio_wdata[3] ? RAW_SPIN : RAW_BEGIN;
                end else if (!mmio_wdata[7]) begin
                    new_direction <= computed_direction;
                    new_head <= 8'(computed_head);
                    new_track <= 8'(computed_track);
                    seek_error <= !drive_a ||
                        (mmio_wdata[2] && (!media_ready || !geometry_valid || computed_head >= int'(media_tracks) ||
                                          computed_head != computed_track));
                    command_delay <= DELAY_BITS'(COMMAND_DELAY_CYCLES);
                    state <= TYPE_I_WAIT;
                end else if (mmio_wdata[7:5] == 3'b100) begin
                    multi_sector <= mmio_wdata[4];
                    writing <= 0;
                    dma_cursor <= dma_base;
                    dma_address_valid <= dma_word_valid(dma_base);
                    sector_word <= 8'd0;
                    if (!drive_a || !media_ready || !geometry_valid || track_reg >= media_tracks ||
                        track_reg != head_track || sector_reg < 8'd1 || sector_reg > last_sector) begin
                        record_error <= 1'b1;
                        irq <= 1'b1;
                    end else if (!dma_mode[7] || dma_mode[8] || dma_mode[6] || sector_count == 0) begin
                        lost_data <= 1'b1;
                        dma_error <= 1'b1;
                        irq <= 1'b1;
                    end else begin
                        media_cursor <= sector_offset;
                        state <= MEDIA_WAIT;
                    end
                end else if (mmio_wdata[7:5] == 3'b101 && ENABLE_WRITE) begin
                    multi_sector <= mmio_wdata[4]; writing <= 1;
                    dma_cursor <= dma_base; media_cursor <= sector_offset;
                    dma_address_valid <= dma_word_valid(dma_base);
                    if (!drive_a || !media_ready || !geometry_valid || track_reg >= media_tracks ||
                        track_reg != head_track || sector_reg < 1 || sector_reg > last_sector || mmio_wdata[0]) begin
                        record_error <= 1; irq <= 1;
                    end else if (!dma_mode[7] || !dma_mode[8] || dma_mode[6] || sector_count == 0) begin
                        lost_data <= 1; dma_error <= 1; irq <= 1;
                    end else begin state <= WRITE_WAIT; drq <= 1; end
                end else if (mmio_wdata[7:5] == 3'b101 || mmio_wdata[7:4] == 4'hf) begin
                    // Legacy disks are write protected; raw .st has no track
                    // stream or deleted-sector metadata even in writable mode.
                    if (ENABLE_WRITE) record_error <= 1;
                    irq <= 1'b1;
                end else begin
                    record_error <= 1'b1;
                    irq <= 1'b1;
                end
            end
        end
    end
    initial begin
        if (COMMAND_DELAY_CYCLES < 1)
            $fatal(1, "st_floppy COMMAND_DELAY_CYCLES must be positive");
        if (INDEX_PERIOD_CYCLES < 1)
            $fatal(1, "st_floppy INDEX_PERIOD_CYCLES must be positive");
        if (SYSTEM_CLOCK_HZ < 1)
            $fatal(1, "st_floppy SYSTEM_CLOCK_HZ must be positive");
    end
endmodule
