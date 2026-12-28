"""Tum devrenin hizli testi: haberlesme, enkoder, motor, hiz dongusu. Topu cikar, hoop serbest olsun.
Calistirma:  python devre_test.py     (4 bip, sonra motor ~20 s calisir)"""
import re, sys, time
import numpy as np, serial, winsound
from serial.tools import list_ports

PAT = re.compile(r"encoder count=(-?\d+) a=(\d) b=(\d) mode=(\d) flags=(\w+)")
FAULT = 0b1001110            # pc timeout, sensor, overspeed, saturated
port = [p.device for p in list_ports.comports() if p.vid == 0x0403]
if not port:
    sys.exit("FTDI bulunamadi")
s = serial.Serial(port[0], 460800, timeout=.005)
buf, bad = b"", 0


def run(sec, poll=True):
    """collect telemetry rows and A/B samples for sec seconds"""
    global buf, bad
    T, E, t0, tp = [], [], time.time(), 0
    while time.time() - t0 < sec:
        if time.time() - tp > .01:
            s.write(b"hb\ni\n" if poll else b"hb\n")
            tp = time.time()
        buf += s.read(s.in_waiting or 1)
        *ls, buf = buf.split(b"\n")
        for l in ls:
            l = l.decode(errors="replace").strip()
            v, m = l.split(), PAT.search(l)
            if m:
                E.append([time.time()] + [int(m[k]) for k in (1, 2, 3)])
            elif len(v) == 12 and v[0] == "T":
                try:
                    T.append([int(x) for x in v[1:]])
                except ValueError:
                    bad += 1
            elif l and v[0] not in ("OK", "P", "I"):
                bad += 1
    if not T:
        raise SystemExit("telemetri kesildi, kart cevap vermiyor")
    return np.array(T, float), np.array(E, float)


def send(*c):
    for x in c:
        s.write((x + "\n").encode())
        time.sleep(.02)


def note(T, last):
    f = sorted({int(x) & FAULT for x in T[:, 9]})
    return f"flags {f}" + ("  KART RESETLENDI" if (np.diff(np.r_[last, T[:, 0]]) < 0).any() else "")


try:
    send("x", "t 0")
    time.sleep(.2)
    s.reset_input_buffer()
    send("?")
    time.sleep(.2)
    print(s.read(1500).decode(errors="replace").strip())
    send("t 1")
    time.sleep(.1)
    s.reset_input_buffer()
    T, E = run(3)
    print(f"[motor kapali] telemetri {len(T)/3:.0f}/s, en buyuk bosluk {np.diff(T[:, 0]).max():.0f} ms, "
          f"sayim {E[:, 1].min():.0f}..{E[:, 1].max():.0f}, bozuk satir {bad}", flush=True)
    if np.ptp(E[:, 1]) > 2:
        raise SystemExit("motor kapaliyken sayim oynuyor, motoru calistirmadim")
    for _ in range(4):
        winsound.Beep(900, 200)
        run(.8)
    send("z")
    last = T[-1, 0]
    print("duty   hiz rad/s (sayimdan)  dalga  beyaz sari")
    for d in (.25, -.25, .5, -.5):
        send(f"s duty {d}", "m 1")
        run(.7)
        T, E = run(2.2)
        w = T[:, 2] / 1000
        cnt = (E[-1, 1] - E[0, 1]) / (E[-1, 0] - E[0, 0]) * 2 * np.pi / 336
        print(f"{d:+.2f}  {w.mean():+6.2f} ({cnt:+.2f})  {w.std():5.2f}  {100*E[:, 2].mean():4.0f} {100*E[:, 3].mean():4.0f}   {note(T, last)}", flush=True)
        last = T[-1, 0]
        send("x")
        run(.7)
        if w.mean() * d < 0:
            raise SystemExit("YON TERS: arti gucte aci azaliyor. Motorun kirmizi/siyah kablosu yer degismis olabilir")
    print("istenen  olculen  dalga  duty")
    send("s kp 0.106", "s ti 0.095", "s ff 0.0557", "s wmax 10", "s wref 0", "m 2")
    for r in (4, -4, 8, -8):
        send(f"s wref {r}")
        run(.8, False)
        T, _ = run(1.8, False)
        w = T[:, 2] / 1000
        print(f"  {r:+d}    {w.mean():+6.2f}  {w.std():5.2f}  {T[:, 4].mean()/1000:+.3f}  {note(T, last)}", flush=True)
        last = T[-1, 0]
    send("s wref 0")
    run(.6, False)
    send("x")
    run(.5)
    T, E = run(1.5)
    print(f"[durduktan sonra] sayim {E[0, 1]:.0f} -> {E[-1, 1]:.0f}, toplam bozuk satir {bad}")
finally:
    for _ in range(3):
        send("x")
    s.close()
    winsound.Beep(600, 500)
