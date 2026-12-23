// Uplink wire format — bit-identical to firmware udp_link.cpp
// <I H I f f f f B H> little-endian, packed, 29 bytes.

export const MAGIC = 0x44524f4e; // "DRON"
export const PACKET_LEN = 29;
export const EVENT_REPEAT = 5; // 5 packets @ 50 Hz = 100 ms

export const EV = { NONE: 0, ARM: 4, TAKEOFF: 5, STAB: 8, ALT: 9, ABORT: 12, LAND: 14 } as const;

export function crc16(data: Uint8Array): number {
  let crc = 0xffff;
  for (let i = 0; i < data.length; i++) {
    crc ^= data[i];
    for (let b = 0; b < 8; b++) crc = crc & 1 ? (crc >>> 1) ^ 0xa001 : crc >>> 1;
  }
  return crc & 0xffff;
}

export function buildPacket(seq: number, tsMs: number, x: number, y: number, z: number, yaw: number, mode: number): Uint8Array {
  const u = new Uint8Array(PACKET_LEN);
  const v = new DataView(u.buffer);
  v.setUint32(0, MAGIC, true);
  v.setUint16(4, seq & 0xffff, true);
  v.setUint32(6, tsMs >>> 0, true);
  v.setFloat32(10, x, true);
  v.setFloat32(14, y, true);
  v.setFloat32(18, z, true);
  v.setFloat32(22, yaw, true);
  v.setUint8(26, mode & 0xff);
  v.setUint16(27, crc16(u), true); // CRC over all 29 bytes with [27:29] = 0
  return u;
}

/** Local packetizer — used for the in-browser preview when no bridge is attached.
 *  Mirrors the bridge: wrapping seq, 5× event repeat, ABORT preempts everything. */
export class Packetizer {
  seq = 0;
  private evId = 0;
  private evLeft = 0;

  fire(id: number) {
    if (id !== EV.ABORT && this.evId === EV.ABORT && this.evLeft > 0) return;
    this.evId = id;
    this.evLeft = EVENT_REPEAT;
  }

  next(x: number, y: number, z: number, yaw: number) {
    const mode = this.evLeft > 0 ? this.evId : 0;
    if (this.evLeft > 0) this.evLeft--;
    const seq = this.seq;
    this.seq = (seq + 1) & 0xffff;
    return { bytes: buildPacket(seq, Date.now() % 0x100000000, x, y, z, yaw, mode), seq, mode };
  }
}

export function hexToBytes(hex: string): Uint8Array {
  const out = new Uint8Array(hex.length >> 1);
  for (let i = 0; i < out.length; i++) out[i] = parseInt(hex.substr(i * 2, 2), 16);
  return out;
}
