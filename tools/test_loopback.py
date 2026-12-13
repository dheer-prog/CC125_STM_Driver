import io
import random
import fx25_gnuradio as fx25

payload = b"hello"
octets = fx25.encode(payload)          # 110-byte raw FX.25 frame

# Same NRZI encoding as the TX flow: a 0 bit toggles the level, a 1 holds it
level, symbols = 0, []
for octet in octets:
    for i in range(8):
        if ((octet >> i) & 1) == 0:
            level ^= 1
        symbols.append(level)

# Idle lead-in and tail, like a real channel would have
symbols = [0] * 200 + symbols + [level] * 200

# Optional: simulate channel errors (each flipped symbol causes 2 bit errors after NRZI decode)
# for _ in range(5):
#     k = random.randrange(len(symbols))
#     symbols[k] ^= 1

out = io.BytesIO()
rx = fx25.BitReceiver(out)

# Same NRZI decode as the BitSink in the RX flow: steady level = 1, transition = 0
previous = None
for s in symbols:
    if previous is not None:
        rx.push(int(s == previous))
    previous = s

print(f"tags={rx.tags} blocks={rx.blocks} bad={rx.bad_blocks} payloads={rx.payloads}")
data = out.getvalue()
if data:
    n = int.from_bytes(data[:2], "little")
    print("payload:", data[2:2 + n])
