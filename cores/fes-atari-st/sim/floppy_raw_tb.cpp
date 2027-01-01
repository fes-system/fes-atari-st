// SPDX-License-Identifier: GPL-3.0-or-later
// st_floppy with an image of raw tracks: what the WD1772 and the DMA chip do with a
// disk that no list of sectors can hold, and how long it takes.
#include "Vst_floppy.h"
#include "verilated.h"
#include "mfm_track.hpp"

#include <algorithm>
#include <cstdio>
#include <functional>
#include <stdexcept>
#include <string>

static void check(bool condition, const std::string &message)
{
    if (!condition) throw std::runtime_error(message);
}

constexpr double MS = 52224.0, TURN = 200 * MS;
constexpr unsigned TRACK_IMAGE = 2752512, SECTOR_IMAGE = 737280;
// Bits of the status register.
enum { BUSY = 1, INDEX = 2, TRACK0 = 4, LOST = 4, CRC = 8, MISSING = 16, SPUN = 32, DELETED = 32, PROTECTED = 64, MOTOR = 128 };

static uint8_t content(int cylinder, int side, int sector, int at)
{ return uint8_t(at * 7 + sector * 31 + cylinder * 59 + side * 101 + (at >> 5)); }

// edit changes a field as it is written: the ID's bytes, the mark, and whether its checksum is bad.
struct Field { uint8_t c, h, r, n, mark = 0xfb; bool bad = false; };
static Cells format(int cylinder, int side, int sectors, int total, const std::function<void(Field &)> &edit = {})
{
    Cells t;
    t.bytes(0x4e, 60);
    for (int s = 1; s <= sectors; ++s) {
        Field f{uint8_t(cylinder), uint8_t(side), uint8_t(s), 2};
        if (edit) edit(f);
        t.bytes(0, 12); t.field({0xfe, f.c, f.h, f.r, f.n}, false);
        t.bytes(0x4e, 22); t.bytes(0, 12);
        Bytes body{f.mark};
        for (int i = 0; i < 512; ++i) body.push_back(content(cylinder, side, s, i));
        t.field(body, f.bad);
        t.bytes(0x4e, 24);
    }
    while (int(t.cell.size()) < total) t.put(!t.cell.back());
    return t;
}

class Rig {
public:
    Vst_floppy dut;
    Bytes tracks = Bytes(TRACK_IMAGE), sectors = Bytes(SECTOR_IMAGE), ram = Bytes(512 * 1024, 0xa5);
    uint64_t clocks = 0;

    void put(int cylinder, int side, const Cells &t)
    {
        const auto words = t.image();
        for (size_t i = 0; i < words.size(); ++i) {
            tracks[(cylinder * 2 + side) * 16384 + 2 * i] = words[i] >> 8;
            tracks[(cylinder * 2 + side) * 16384 + 2 * i + 1] = uint8_t(words[i]);
        }
    }
    void insert(unsigned size)
    {
        dut.media_ready = 0; for (int i = 0; i < 100; ++i) tick();
        dut.media_size = size; dut.media_ready = 1; for (int i = 0; i < 4; ++i) tick();
    }
    void tick()
    {
        dut.clk = 0; dut.eval();
        const Bytes &media = dut.media_size == TRACK_IMAGE ? tracks : sectors;
        if (!dut.media_req) media_wait = 9;
        dut.media_valid = dut.media_req && media_wait-- == 0;
        if (dut.media_req) check(dut.media_addr < media.size(), "a read outside of the image");
        dut.media_data = dut.media_valid ? media[dut.media_addr] : 0xee;
        if (!dut.dma_req) dma_wait = 30;
        dut.dma_ready = dut.dma_req && dma_wait-- == 0;
        if (dut.dma_ready) {
            check(dut.dma_write && dut.dma_addr + 1 < ram.size(), "a DMA access that isn't a write to RAM");
            ram[dut.dma_addr] = dut.dma_wdata >> 8; ram[dut.dma_addr + 1] = uint8_t(dut.dma_wdata);
        }
        check(!dut.media_write_req && !dut.media_changed, "a write to a protected disk");
        dut.eval(); dut.clk = 1; dut.eval(); ++clocks;
    }
    void idle(double n) { for (uint64_t i = 0; i < uint64_t(n); ++i) tick(); }
    unsigned mmio(unsigned addr, bool write, unsigned value = 0)
    {
        dut.mmio_addr = addr; dut.mmio_write = write; dut.mmio_wdata = value; dut.mmio_byte_enable = 3; dut.mmio_req = 1;
        do tick(); while (!dut.mmio_ack);
        const unsigned result = dut.mmio_rdata;
        dut.mmio_req = 0; tick();
        return result;
    }
    void write(unsigned reg, unsigned value) { mmio(6, true, 0x80 + 2 * reg); mmio(4, true, value); }
    uint8_t read(unsigned reg) { mmio(6, true, 0x80 + 2 * reg); return uint8_t(mmio(4, false)); }
    unsigned address()
    { return (mmio(8, false) & 255) << 16 | (mmio(10, false) & 255) << 8 | (mmio(12, false) & 255); }
    void dma(unsigned to, unsigned count)
    {
        mmio(12, true, to & 255); mmio(10, true, to >> 8 & 255); mmio(8, true, to >> 16);
        mmio(6, true, 0x190); mmio(6, true, 0x090); mmio(4, true, count);
    }
    // Runs a command to its interrupt and returns how long it took.
    double run(unsigned command, double turns = 7)
    {
        write(0, command);
        const uint64_t from = clocks;
        while (!dut.irq) { tick(); check(clocks - from < turns * TURN, "command " + std::to_string(command) + " takes too long"); }
        return double(clocks - from);
    }
    void status(int mask, int want, const char *what)
    {
        const int is = read(0);
        check((is & mask) == want, std::string(what) + ": status " + std::to_string(is));
        check(!dut.irq, "the status register doesn't clear the interrupt");
    }
    void same(unsigned at, int cylinder, int side, int sector, const char *what)
    {
        for (int i = 0; i < 512; ++i)
            check(ram[at + i] == content(cylinder, side, sector, i), std::string(what) + ": byte " + std::to_string(i));
    }
private:
    int media_wait = 9, dma_wait = 30;
};

static void near(double is, double low, double high, const char *what)
{ check(is >= low && is <= high, std::string(what) + " takes " + std::to_string(is / MS) + " ms"); }

static void test(Rig &r)
{
    enum { RESTORE = 0x08, SEEK = 0x1b, VERIFY = 4, READ = 0x88, MULTI = 0x10, ID = 0xc8, WHOLE = 0xe8 };
    // The motor comes up to speed in six turns, then the command starts.
    near(r.run(0x00, 8), 5 * TURN, 6.1 * TURN, "a restore with a still motor");
    r.status(0xfd, MOTOR | PROTECTED | SPUN | TRACK0, "restore");
    // Three steps of 3 ms, or two of 6.
    r.write(3, 3); near(r.run(SEEK), 8.9 * MS, 9.2 * MS, "a seek of three steps");
    check(r.read(1) == 3, "the track after a seek"); r.status(0x1d, 0, "seek");
    r.write(3, 1); near(r.run(0x18 | VERIFY), 27 * MS, 27.2 * MS + TURN, "a seek with a check");
    r.status(0x1d, 0, "a seek to a track that is there");
    r.write(1, 5); r.write(3, 5); near(r.run(SEEK | VERIFY), 4 * TURN, 5.2 * TURN, "a check of the wrong track");
    r.status(0x1d, MISSING, "a check of the wrong track");
    r.write(1, 1);

    r.dma(0x1000, 1); r.write(2, 4); near(r.run(READ), 10 * MS, 1.2 * TURN, "a sector");
    r.status(0x7f, 0, "a sector"); r.same(0x1000, 1, 0, 4, "a sector");
    check(r.address() == 0x1200, "the DMA address after a sector"); check(r.ram[0x1200] == 0xa5, "bytes after a sector");
    r.mmio(6, true, 0x90); check((r.mmio(6, false) & 7) == 1, "the DMA status after a sector");
    r.dut.side = 0; r.dma(0x1400, 1); r.write(2, 9); r.run(READ); r.status(0x7f, 0, "side 1"); r.same(0x1400, 1, 1, 9, "side 1"); r.dut.side = 1;
    // Nine sectors pass in one turn, and the tenth is not there.
    r.dma(0x2000, 9); r.write(2, 1); near(r.run(READ | MULTI, 8), 4.5 * TURN, 7.2 * TURN, "a whole track of sectors");
    r.status(0x1f, MISSING, "the sector after the last"); check(r.read(2) == 10, "the sector register after the last");
    for (int s = 1; s <= 9; ++s) r.same(0x2000 + 512 * (s - 1), 1, 0, s, "one of nine");
    // The DMA chip stops at its count, and says so with its error bit. It goes on taking the
    // controller's bytes, so those aren't lost data, until software stops the command.
    r.dma(0x4000, 1); r.write(2, 2); r.write(0, READ | MULTI); r.idle(1.5 * TURN);
    r.status(BUSY | LOST, BUSY, "past the count"); check((r.mmio(6, false) & 7) == 0, "the DMA status past the count"); check(r.address() == 0x4200 && r.ram[0x4200] == 0xa5, "the DMA address past the count");
    r.write(0, 0xd0); r.idle(100); check(!r.dut.irq && !(r.read(0) & BUSY), "a stop without an interrupt");

    // Past the end of RAM the bytes go nowhere, and the DMA chip counts them as ever.
    r.dma(0x7ff00, 1); r.write(2, 4); r.run(READ); r.status(0x7f, 0, "a sector past RAM");
    check(r.address() == 0x80100, "the DMA address past RAM"); r.mmio(6, true, 0x90);
    check((r.mmio(6, false) & 7) == 1, "the DMA status past RAM");

    // Six bytes an ID: the DMA chip sends sixteen at once and keeps the rest.
    r.dma(0x5000, 1); int first = 0;
    for (int i = 0; i < 3; ++i) {
        near(r.run(ID), 0, 0.3 * TURN, "an ID"); r.status(0x1f, 0, "an ID");
        check(r.read(2) == 1, "the sector register after an ID");
        check(r.address() == (i == 2 ? 0x5010u : 0x5000u), "the DMA address after IDs");
    }
    first = r.ram[0x5002];
    check(r.ram[0x5000] == 1 && r.ram[0x5001] == 0 && r.ram[0x5003] == 2 && first >= 1 && first <= 9, "an ID");
    check(r.ram[0x5008] == first % 9 + 1 && r.ram[0x500e] == (first + 1) % 9 + 1, "the order of IDs");

    // A whole track, and a shorter one: software tells them apart by the DMA address.
    r.dma(0x8000, 14); near(r.run(WHOLE), TURN, 2.01 * TURN, "a whole track"); r.status(0x1f, 0, "a whole track");
    const int whole = r.address() - 0x8000; check(whole >= 6240 && whole <= 6272, "the length of a track: " + std::to_string(whole));
    r.write(3, 79); r.run(SEEK | VERIFY); r.status(0x1d, 0, "a seek to track 79");
    r.dma(0x8000, 14); r.run(WHOLE);
    const int brief = r.address() - 0x8000; check(brief >= 5952 && brief <= 6016, "the length of a short track: " + std::to_string(brief));

    // What a protection puts on a track.
    r.write(3, 2); r.run(SEEK | VERIFY);
    r.dma(0x1000, 1); r.write(2, 3); r.run(READ); r.status(0x3f, CRC, "a bad checksum"); r.same(0x1000, 2, 0, 3, "a bad checksum");
    r.dma(0x1000, 1); r.write(2, 4); r.run(READ); r.status(0x3f, DELETED, "deleted data"); r.same(0x1000, 2, 0, 4, "deleted data");
    r.dma(0x1000, 1); r.write(2, 247); r.run(READ); r.status(0x3f, 0, "sector 247"); r.same(0x1000, 2, 0, 5, "sector 247");
    r.dma(0x1000, 1); r.write(2, 6); near(r.run(READ), 4 * TURN, 5.1 * TURN, "a sector that isn't there"); r.status(0x3f, MISSING, "a sector of another track");

    r.run(0xa8); r.status(0x5d, PROTECTED, "a write");
    r.run(0xf8); r.status(0x5d, PROTECTED, "a format");
    // The index interrupt.
    r.write(0, 0xd4); const uint64_t from = r.clocks; while (!r.dut.irq) { r.tick(); check(r.clocks - from < 1.01 * TURN, "no index interrupt"); }
    r.read(0); r.write(0, 0xd0); near(r.run(RESTORE | 3), 5 * MS, 6.2 * MS, "a restore from track 2"); r.status(TRACK0, TRACK0, "a restore");

    // The next disk of a set can be a list of sectors. The head stays where it is.
    r.write(3, 1); r.run(SEEK); r.insert(SECTOR_IMAGE);
    r.dma(0x6000, 1); r.write(2, 2); r.run(0x80, 0.1); r.status(0x1d, 0, "a sector of a plain disk");
    check(std::equal(&r.ram[0x6000], &r.ram[0x6200], &r.sectors[(2 * 9 + 1) * 512]), "a plain disk after a raw one");
    r.insert(TRACK_IMAGE); r.dma(0x6000, 1); r.write(2, 2); r.run(READ); r.status(0x1d, 0, "a raw disk after a plain one"); r.same(0x6000, 1, 0, 2, "a raw disk after a plain one");
    // Nobody turns the disk for a while: the motor stops.
    r.idle(11 * TURN); check(!(r.read(0) & MOTOR), "the motor doesn't stop");
}

int main()
{
    try {
        Rig r;
        for (int side = 0; side < 2; ++side) for (int c = 0; c < 2; ++c) r.put(c, side, format(c, side, 9, 100000));
        r.put(2, 0, format(2, 0, 9, 101500, [](Field &f) {
            if (f.r == 3) f.bad = true;
            if (f.r == 4) f.mark = 0xf8;
            if (f.r == 5) f.r = 247;
            if (f.r == 6) f.c = 77;
        }));
        r.put(79, 0, format(79, 0, 9, 95368));
        for (size_t i = 0; i < r.sectors.size(); ++i) r.sectors[i] = uint8_t(i * 13 + (i >> 9));
        auto &d = r.dut;
        d.reset = d.cold_reset = 1; d.media_frozen = 0; d.mmio_req = 0; d.drive_select = 2; d.side = 1;
        d.media_ready = 1; d.media_size = TRACK_IMAGE; d.dma_rdata = 0; d.media_write_ready = 0;
        r.idle(10); d.reset = d.cold_reset = 0; r.idle(4);
        test(r);
        std::printf("raw tracks: ok after %.1f s of the machine\n", r.clocks / MS / 1000);
        return 0;
    } catch (const std::exception &error) {
        std::printf("FAILED: %s\n", error.what());
        return 1;
    }
}
