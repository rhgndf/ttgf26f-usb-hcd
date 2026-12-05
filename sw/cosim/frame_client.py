#!/usr/bin/env python3
"""Reference client for the cosim SPI frame protocol (plays the Linux side).

Drives instance H in host mode purely through request frames and waits for
completions on type-1 (INT) event frames, then enumerates the Gadget Zero
device: GET_DESCRIPTOR(device), SET_ADDRESS, GET_DESCRIPTOR(config).

  ./frame_client.py --unix /tmp/cosim.sock     # cosim --stream unix:/tmp/cosim.sock
  ./frame_client.py --spawn uctl               # socketpairs: client <-> cosim --uctl fd:N
  ./frame_client.py --spawn relay              # client <-> relay <-> cosim --stream fd:N

With --spawn, the SOCK_SEQPACKET pair stands in for /dev/spi-uctl (one frame
per read()/write()), so the uctl, stream and relay code paths are all used.
"""
import argparse, os, socket, struct, subprocess, sys, time

R_ID, R_CTRL, R_STATUS, R_IRQ, R_IRQ_EN, R_ADDR, R_CMD, R_RESULT, R_TOKEN, R_LEN, R_DATA = range(11)
NAK, STALL, ACK, DATA0, DATA1 = 0xA, 0xE, 0x2, 0x3, 0xB


class Link:
    """Frame transport: seqpacket (one frame per recv) or byte stream."""

    def __init__(self, sock, packet):
        self.s, self.packet, self.seq, self.irqs, self.buf = sock, packet, 0, 0, b""
        self.frames = 0

    def _read(self, n):
        while len(self.buf) < n:
            d = self.s.recv(65536)
            if not d:
                raise EOFError("connection closed")
            self.buf += d
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def _recv_frame(self, want_len):
        if self.packet:
            f = self.s.recv(8 + 4096)
            return struct.unpack("<II", f[:8]) + (f[8:],)
        t, seq = struct.unpack("<II", self._read(8))
        return t, seq, self._read(want_len) if t == 0 else b""

    def spi(self, tx):
        """One CS-framed SPI message; returns the CIPO bytes."""
        self.seq += 1
        self.s.sendall(struct.pack("<II", len(tx), self.seq) + bytes(tx))
        while True:
            t, seq, rx = self._recv_frame(len(tx))
            if t == 1:
                self.irqs += 1          # INT rising edge, may arrive any time
                continue
            assert t == 0 and seq == self.seq and len(rx) == len(tx), (t, seq, self.seq, len(rx))
            self.frames += 1
            return rx

    def wait_irq(self, timeout=10.0):
        """Block until at least one INT event frame arrived."""
        end = time.time() + timeout
        while self.irqs == 0:
            if time.time() > end:
                raise TimeoutError("no INT event")
            self.s.settimeout(max(0.01, end - time.time()))
            try:
                t, _, _ = self._recv_frame(0)
            except socket.timeout:
                continue
            finally:
                self.s.settimeout(None)
            assert t == 1, f"unsolicited frame type {t}"
            self.irqs += 1
        self.irqs -= 1


class Host:
    def __init__(self, link):
        self.l, self.addr = link, 0

    def wr(self, reg, *vals):
        self.l.spi([reg & 0x7F] + list(vals))

    def rd(self, reg, n=1):
        return list(self.l.spi([0x80 | reg] + [0] * n)[1:])

    def xact(self, cmd, out=None):
        if out is not None:
            self.wr(R_LEN, len(out), *out)        # LEN resets the pointer, then DATA burst
        self.wr(R_ADDR, self.addr, cmd)           # ADDR, CMD
        while True:
            irq = self.rd(R_IRQ)[0]
            if irq & 1:
                break
            self.l.wait_irq()                     # level INT: only 0->1 edges are reported
        r = self.rd(R_IRQ, 7)                     # IRQ .. LEN
        self.wr(R_IRQ, r[0])
        res, ln = r[4], r[6]
        data = self.rd(R_DATA, ln) if (cmd >> 4) & 3 == 2 and ln and res & 0x70 == 0 else []
        return res, data

    def control(self, setup, wlen):
        for _ in range(20):                       # no handshake while the device re-arms
            res, _ = self.xact(0x00, setup)
            if res == ACK:
                break
        else:
            raise RuntimeError("SETUP failed")
        data, tog = [], 1
        if setup[0] & 0x80:
            while len(data) < wlen:
                res, d = self.xact(0x20 | (tog << 6))
                if res & 0xF == NAK:
                    continue
                if res & 0xF == STALL:
                    return None
                assert res & 0x7F in (DATA0, DATA1), hex(res)
                if (res & 0xF == DATA1) != bool(tog):
                    continue
                data += d
                tog ^= 1
                if len(d) < 64:
                    break
            stat = 0x50                           # OUT DATA1
        else:
            stat = 0x60                           # IN DATA1
        while True:
            res, _ = self.xact(stat, [] if stat == 0x50 else None)
            if res & 0xF != NAK:
                break
        return data


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--unix", help="connect to cosim --stream unix:PATH")
    ap.add_argument("--spawn", choices=["uctl", "relay"], help="start cosim on socketpairs")
    ap.add_argument("--cosim", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "obj_dir/cosim"))
    a = ap.parse_args()
    procs = []
    if a.unix:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.connect(a.unix)
        link = Link(s, packet=False)
    elif a.spawn:
        mine, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        link = Link(mine, packet=True)
        if a.spawn == "uctl":
            procs.append(subprocess.Popen([a.cosim, "--uctl", f"fd:{theirs.fileno()}"], pass_fds=[theirs.fileno()]))
        else:
            r, sim = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
            procs.append(subprocess.Popen([a.cosim, "--stream", f"fd:{sim.fileno()}"], pass_fds=[sim.fileno()]))
            procs.append(subprocess.Popen([a.cosim, "--relay", "--uctl", f"fd:{theirs.fileno()}",
                                           "--stream", f"fd:{r.fileno()}"], pass_fds=[theirs.fileno(), r.fileno()]))
    else:
        ap.error("need --unix or --spawn")

    t0 = time.time()
    h = Host(link)
    try:
        assert h.rd(R_ID) == [0x5B], "bad ID"
        h.wr(R_CTRL, 0x21)                        # host, VBUS on
        h.wr(R_IRQ, 0x0F)
        h.wr(R_IRQ_EN, 0x05)                      # DONE | LINE
        while True:                               # attach: SE0_LONG=0, DP=1
            st = h.rd(R_STATUS)[0]
            if st & 0x06 == 0x02:
                break
            link.wait_irq()
            h.wr(R_IRQ, 0x04)
        print(f"attached, STATUS=0x{st:02x}")
        h.wr(R_CTRL, 0x29)                        # bus reset
        time.sleep(0.05)
        h.wr(R_CTRL, 0x25)                        # SOF on
        time.sleep(0.02)
        h.wr(R_IRQ, 0x0F)
        d = h.control([0x80, 6, 0, 1, 0, 0, 64, 0], 64)
        print("device descriptor:", " ".join(f"{b:02x}" for b in d))
        assert d[8:12] == [0x25, 0x05, 0xA0, 0xA4]
        h.control([0x00, 5, 7, 0, 0, 0, 0, 0], 0)
        h.addr = 7
        time.sleep(0.01)
        c = h.control([0x80, 6, 0, 2, 0, 0, 255, 0], 255)
        print("config descriptor:", " ".join(f"{b:02x}" for b in c))
        assert len(c) == 46 and c[18 + 2] == 0x81 and c[32 + 2] == 0x82 and c[32 + 3] == 3
        dt = time.time() - t0
        print(f"PASS: {link.frames} SPI frames, {link.irqs} spare INT events, {link.frames / dt:.0f} frames/s")
        rc = 0
    except Exception as e:
        print("FAIL:", repr(e))
        rc = 1
    for p in procs:
        p.terminate()
        p.wait()
    sys.exit(rc)


if __name__ == "__main__":
    main()
