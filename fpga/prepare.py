"""Restore local PDS-generated dependencies without distributing vendor RTL."""
from pathlib import Path
import argparse, hashlib, json, re

ROOT = Path(__file__).resolve().parent
def digest(lines):
    return hashlib.sha256(re.sub(r'\s+', '', ''.join(lines)).encode()).hexdigest()

def adapt(src, spec):
    before, after, edits = spec
    # Preserve the copyright notice and the original text of unmodified files.
    data = src.read_bytes()
    try:
        text = data.decode('utf-8-sig')
    except UnicodeDecodeError:
        text = data.decode('gb18030')
    text = text.replace('\r', '')
    stripped = re.sub(r'//[^\n]*|/\*.*?\*/', '', text, flags=re.S)
    lines = [s.strip() for s in stripped.splitlines() if s.strip()]
    if digest(lines) != before:
        raise ValueError(f'Unexpected IP revision: {src}')
    if not edits:
        return data
    notice = text[:text.index(lines[0])]
    for start, end, replacement in reversed(edits):
        lines[start:end] = replacement
    if digest(lines) != after:
        raise ValueError(f'DMA customization mismatch: {src}')
    return (notice + '\n'.join(lines) + '\n').encode()

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ipcore', type=Path, default=ROOT/'project/ipcore')
    ap.add_argument('--check', action='store_true', help='dry run, no generated files')
    args = ap.parse_args()
    dma = Path('pcie_test/example_design/rtl/pcie_dma_ctrl')
    specs = json.loads((ROOT/'dma_changes.json').read_text(encoding='utf8'))
    generated = {}
    for name, spec in specs.items():
        src = args.ipcore / dma / name
        if not src.is_file():
            raise SystemExit(f'Generate PCIe example design in PDS first: {src}')
        generated[ROOT/'source/pcie/pcie_dma_ctrl'/name] = adapt(src, spec)
    tcl = (ROOT/'project/build_full_eth.tcl').read_text(encoding='utf8')
    inputs = re.findall(r'add_(?:design|constraint)\s+"([^"]+)"', tcl)
    missing = []
    for name in inputs:
        p = (args.ipcore / name[7:] if name.startswith('ipcore/') else ROOT/'project'/name).resolve()
        if p not in generated and not p.is_file():
            missing.append(name)
    if missing:
        raise SystemExit('Missing PDS inputs:\n' + '\n'.join(missing))
    if not args.check:
        for p, data in generated.items():
            if p.exists() and p.read_bytes() != data:
                raise SystemExit(f'Refusing to overwrite local changes: {p}')
        for p, data in generated.items():
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_bytes(data)
    print(f'PASS: {len(inputs)} PDS inputs, {len(generated)} DMA files. Dry run: {args.check}')

if __name__ == '__main__':
    main()
