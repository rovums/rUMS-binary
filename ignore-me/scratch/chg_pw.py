import hashlib, secrets
p = "q2wo0p"
s = secrets.token_bytes(16)
h = hashlib.sha256(s + p.strip().encode("utf-8")).digest()
print("const GATE_SALT: [u8; 16] = [" + ", ".join(f"0x{b:02x}" for b in s) + "];")
print("const GATE_HASH: [u8; 32] = [" + ", ".join(f"0x{b:02x}" for b in h) + "];")