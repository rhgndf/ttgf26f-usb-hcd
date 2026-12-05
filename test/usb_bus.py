"""Small bit-level USB full-speed bus helpers for cocotb."""
from cocotb.triggers import First, RisingEdge, Timer, ValueChange
from cocotb.utils import get_sim_time

BIT_PS = 83333


def pid_byte(pid):
    return (((~pid) & 0xF) << 4) | (pid & 0xF)


def crc5(token11):
    crc = 0x1F
    for bit in range(11):
        mix = (crc ^ (token11 >> bit)) & 1
        crc >>= 1
        if mix:
            crc ^= 0x14
    return (~crc) & 0x1F


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        for bit in range(8):
            mix = (crc ^ (byte >> bit)) & 1
            crc >>= 1
            if mix:
                crc ^= 0xA001
    return (~crc) & 0xFFFF


def token11_bytes(pid, token):
    """Token packet with an 11-bit payload (sent LSB first) and its CRC5."""
    c5 = crc5(token)
    return [0x80, pid_byte(pid), token & 0xFF,
            ((token >> 8) & 0x07) | (c5 << 3)]


def token_bytes(pid, address, endpoint):
    # USB 2.0 8.4.1: ADDR[6:0] goes out first, then ENDP[3:0]
    return token11_bytes(pid, (address & 0x7F) | ((endpoint & 0xF) << 7))


def sof_bytes(frame):
    return token11_bytes(0x5, frame & 0x7FF)


def token_fields(pkt):
    """(address, endpoint) of a decoded token packet [pid, b1, b2]."""
    token = pkt[1] | ((pkt[2] & 0x07) << 8)
    return token & 0x7F, token >> 7


def handshake_bytes(pid):
    return [0x80, pid_byte(pid)]


def data_bytes(pid, payload):
    c16 = crc16(payload)
    return [0x80, pid_byte(pid), *payload, c16 & 0xFF, c16 >> 8]


def packet_bits(packet):
    bits = [(0x80 >> bit) & 1 for bit in range(8)]
    ones = 0
    for byte in packet[1:]:
        for bit in range(8):
            value = (byte >> bit) & 1
            bits.append(value)
            if value:
                ones += 1
                if ones == 6:
                    bits.append(0)
                    ones = 0
            else:
                ones = 0
    return bits


async def dut_eop_end(dut):
    """Wait for the end of the SE0 of the DUT's next EOP; return sim time (ns)."""
    seen_se0 = False
    while True:
        await RisingEdge(dut.clk)
        pins = int(dut.uio_in.value)
        if (pins & 3) == 0 and (int(dut.uio_oe.value) & 3):
            seen_se0 = True
        elif seen_se0 and (pins & 3) == 1:
            return get_sim_time(unit="ns")


async def send_packet(dut, packet):
    """Drive a packet through the external USB line model; release to FS J."""
    dp = 1  # full-speed idle J; NRZI: a 0 bit toggles the line
    cells = []
    for bit in packet_bits(packet):
        dp ^= bit == 0
        cells.append((dp, 1 - dp))
    cells += [(0, 0), (0, 0), (1, 0)]  # EOP: 2 bits SE0, 1 bit J
    dut.model_usb_oe.value = 3
    for line_dp, line_dm in cells:
        dut.model_usb_dp.value = line_dp
        dut.model_usb_dm.value = line_dm
        await Timer(BIT_PS, unit="ps")
    dut.model_usb_oe.value = 0
    dut.model_fs_pullup.value = 1
    await Timer(4 * 20834, unit="ps")


async def recv_packet(dut, limit_cycles=100000):
    """Decode one DUT-driven packet. Returns destuffed byte list, or None.
    Event-driven: wakes only on pin changes, timestamps each D+/D- level."""
    def tx_active():
        return (int(dut.uo_out.value) >> 4) & 1

    timeout = Timer(limit_cycles * 20, unit="ns")
    while not tx_active():
        if await First(ValueChange(dut.uo_out), timeout) is timeout:
            return None

    def line():
        pins = int(dut.uio_in.value)
        return (pins & 1, (pins >> 1) & 1)

    levels = [(get_sim_time("ps"), line())]
    cap = Timer(52480, unit="ns")  # ~630 bit times: covers a 70-byte packet
    while True:
        trig = await First(ValueChange(dut.uio_in), ValueChange(dut.uo_out),
                           ValueChange(dut.uio_oe), cap)
        now, lv = get_sim_time("ps"), line()
        if lv != levels[-1][1]:
            if now - levels[-1][0] < BIT_PS // 4 and len(levels) > 1:
                levels[-1] = (levels[-1][0], lv)   # merge sub-bit glitch (GL skew)
            else:
                levels.append((now, lv))
        if trig is cap or (not tx_active() and (int(dut.uio_oe.value) & 3) == 0):
            break

    # Keep levels from the first SYNC K through the EOP SE0.
    i = 0
    while i < len(levels) and levels[i][1] == (1, 0):
        i += 1
    j = i
    while j < len(levels) and levels[j][1] != (0, 0):
        j += 1
    if i >= len(levels) or j >= len(levels) or levels[j][0] - levels[i][0] < 4 * BIT_PS:
        return None
    bits = []
    for k in range(i, j):
        n = max(1, round((levels[k + 1][0] - levels[k][0]) / BIT_PS))
        bits += [0] + [1] * (n - 1)

    out = []
    byte = 0
    count = 0
    ones = 0
    for bit in bits[8:]:  # drop the SYNC byte
        if ones == 6:
            if bit:
                return None
            ones = 0
            continue
        byte |= bit << count
        count += 1
        ones = ones + 1 if bit else 0
        if count == 8:
            out.append(byte)
            byte = 0
            count = 0
    return out
