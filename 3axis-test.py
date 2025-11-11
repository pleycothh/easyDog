#!/usr/bin/env python3
import os, time, math, struct, subprocess, sys

try:
    import can
except ImportError:
    print("python-can not found. Install with: sudo apt install python3-can")
    sys.exit(1)

# ---------- Mini-ODrive CAN (from your protocol) ----------
# arbitration_id = (node_id << 5) | cmd_id
CMD_HEARTBEAT            = 0x01  # ODrive -> Host
CMD_ESTOP                = 0x02  # Host -> ODrive (no payload)
CMD_SET_NODE_ID          = 0x06  # Host -> ODrive, u32 new_id
CMD_SET_AXIS_STATE       = 0x07  # Host -> ODrive, u32 state          :contentReference[oaicite:2]{index=2}
CMD_SET_CONTROLLER_MODE  = 0x0B  # Host -> ODrive, u32 ctrl, u32 input :contentReference[oaicite:3]{index=3}
CMD_SET_INPUT_POS        = 0x0C  # Host -> ODrive, f32 pos, u16 velFF(0.001 turns/s), u16 tqFF(0.001 Nm) :contentReference[oaicite:4]{index=4}

AXIS_STATE_IDLE          = 1
AXIS_STATE_CLOSED_LOOP   = 8     # :contentReference[oaicite:5]{index=5}

CONTROL_MODE_POSITION    = 3
INPUT_MODE_PASSTHROUGH   = 1

NODES         = [1, 2, 3]
CAN_IFACE     = "can0"
CAN_BITRATE   = 1_000_000

DURATION_SEC  = 10.0
UPDATE_HZ     = 50.0
AMPL_TURNS    = 0.50    # +/- 0.10 turns
FREQ_HZ       = 0.25

def sudo_ip(*args):
    return subprocess.run(["sudo", "ip", *args], capture_output=True, text=True)

def bring_can_up():
    sudo_ip("link", "set", CAN_IFACE, "down")
    r = sudo_ip("link", "set", CAN_IFACE, "type", "can", "bitrate", str(CAN_BITRATE), "berr-reporting", "on")
    if r.returncode != 0 and "Operation not supported" not in (r.stderr or ""):
        print(f"[WARN] ip set type can: {r.stderr or r.stdout}".strip())
    r = sudo_ip("link", "set", CAN_IFACE, "up")
    if r.returncode != 0:
        print(f"[ERROR] bring up {CAN_IFACE}: {r.stderr or r.stdout}".strip()); sys.exit(1)
    print(f"[OK] {CAN_IFACE} up @ {CAN_BITRATE} bps")

def bring_can_down():
    r = sudo_ip("link", "set", CAN_IFACE, "down")
    if r.returncode == 0:
        print(f"[OK] {CAN_IFACE} down")
    else:
        print(f"[WARN] down {CAN_IFACE}: {r.stderr or r.stdout}".strip())

def can_id(node_id, cmd_id): return (node_id << 5) | cmd_id

def send(bus, node, cmd, data=b""):
    msg = can.Message(arbitration_id=can_id(node, cmd), is_extended_id=False, data=data)
    bus.send(msg)

def set_axis_state(bus, node, state_u32):
    send(bus, node, CMD_SET_AXIS_STATE, struct.pack("<I", state_u32))

def set_controller_mode(bus, node, ctrl_u32, input_u32):
    send(bus, node, CMD_SET_CONTROLLER_MODE, struct.pack("<II", ctrl_u32, input_u32))

def set_input_pos(bus, node, pos_turns, vel_ff_turns_per_s=0.0, torque_ff_nm=0.0):
    # Per spec: [0..3]=float32 pos, [4..5]=u16 velFF in 0.001 turns/s, [6..7]=u16 tqFF in 0.001 Nm  :contentReference[oaicite:6]{index=6}
    vel_ff_u16 = max(0, min(0xFFFF, int(round(vel_ff_turns_per_s * 1000.0))))
    tq_ff_u16  = max(0, min(0xFFFF, int(round(torque_ff_nm * 1000.0))))
    payload = struct.pack("<fHH", float(pos_turns), vel_ff_u16, tq_ff_u16)  # 8 bytes
    send(bus, node, CMD_SET_INPUT_POS, payload)

def all_idle(bus):
    for n in NODES:
        try: set_axis_state(bus, n, AXIS_STATE_IDLE)
        except Exception: pass

def main():
    bring_can_up()
    # python-can v4.2+: use interface=
    bus = can.interface.Bus(channel=CAN_IFACE, interface="socketcan")

    try:
        # Controller to POSITION / PASSTHROUGH
        for n in NODES:
            set_controller_mode(bus, n, CONTROL_MODE_POSITION, INPUT_MODE_PASSTHROUGH)

        # Enter CLOSED_LOOP
        for n in NODES:
            set_axis_state(bus, n, AXIS_STATE_CLOSED_LOOP)
        print(f"[OK] CLOSED_LOOP requested on nodes {NODES}")

        time.sleep(0.25)

        # 10s sine position command
        print(f"[RUN] {DURATION_SEC}s ±{AMPL_TURNS} turns @ {FREQ_HZ} Hz")
        t0 = time.monotonic(); dt = 1.0/UPDATE_HZ
        while True:
            t = time.monotonic() - t0
            if t >= DURATION_SEC: break
            sp = AMPL_TURNS * math.sin(2.0*math.pi*FREQ_HZ*t)
            for n in NODES:
                set_input_pos(bus, n, sp, vel_ff_turns_per_s=0.0, torque_ff_nm=0.0)
            time.sleep(dt)

        # Back to IDLE
        all_idle(bus)
        print("[OK] Returned all nodes to IDLE")

    except KeyboardInterrupt:
        print("\n[INTERRUPTED] Idling all nodes…")
        try: all_idle(bus)
        finally: bring_can_down()
        sys.exit(130)
    except Exception as e:
        print(f"[ERROR] {e}\nIdling all nodes…")
        try: all_idle(bus)
        finally: bring_can_down()
        sys.exit(1)
    else:
        bring_can_down()

if __name__ == "__main__":
    main()
