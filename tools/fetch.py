"""Fetch v1.0.0 assets, or install verified local downloads. Python 3.9+."""
from pathlib import Path
import argparse, hashlib, json, shutil, subprocess, zipfile

root = Path(__file__).resolve().parents[1]
base = 'https://github.com/Macchiato-7782/rk3568-fpga-adas/releases/download/v1.0.0/'
app = root/'rk3568/ADAS_sw_test'
hashes = {n:h for h,n in (s.split() for s in (root/'SHA256SUMS').read_text().splitlines())}

def sha(p):
    result = hashlib.sha256()
    with p.open('rb') as f:
        for chunk in iter(lambda: f.read(1024*1024), b''):
            result.update(chunk)
    return result.hexdigest()

def install(name, target, cache):
    if target.is_file() and sha(target) == hashes[name]:
        print('OK', name)
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp = target.with_suffix(target.suffix+'.part')
    if cache:
        shutil.copyfile(cache/name, tmp)
    else:
        subprocess.run(['curl','-fL','--retry','3','-o',str(tmp),base+name],check=True)
    if sha(tmp) != hashes[name]:
        raise ValueError('Checksum mismatch: '+name)
    if target.exists():
        raise FileExistsError(f'Move your modified file before reinstall: {target}')
    tmp.replace(target)
    print('OK',name)

def sdk():
    url = "https://raw.githubusercontent.com/airockchip/rknn-toolkit2/v2.3.2/rknpu2/runtime/Linux/librknn_api/"
    for part, name, digest in [
        ("include", "rknn_api.h", "c48e11a6f41b451a5fd1e4ad774ea60252d3d94f78bee9b21ea3d21b21deba9a"),
        ("aarch64", "librknnrt.so", "d31fc19c85b85f6091b2bd0f6af9d962d5264a4e410bfb536402ec92bac738e8")
    ]:
        dest = app/("include" if part=="include" else "lib")/name
        if not dest.exists():
            dest.parent.mkdir(parents=True,exist_ok=True)
            tmp = dest.with_suffix(".part")
            subprocess.run(["curl","-fL","--retry","3","-o",str(tmp),url+part+"/"+name],check=True)
            if sha(tmp)!=digest:
                raise ValueError(name)
            tmp.replace(dest)
        if sha(dest)!=digest:
            raise ValueError(f"Check local SDK version: {name}")
        print("OK",name)

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('group',choices=['sdk','vision','voice','offline','lane-onnx','all'],default='vision',nargs='?')
    ap.add_argument('--from-dir',type=Path,help='local directory of Release assets')
    args = ap.parse_args()
    if args.group == "sdk":
        sdk()
    if args.group in ('vision','all'):
        for name in hashes:
            if name.endswith('.rknn'):
                install(name,app/name,args.from_dir)
    if args.group in ('lane-onnx','all'):
        name = next(n for n in hashes if n.endswith('.onnx'))
        install(name,root/'training/lane'/name,args.from_dir)
    if args.group in ('voice','offline','all'):
        manifest = json.loads((root/'tools/voice.json').read_text())
        packs = ['voice-runtime.zip']
        if args.group != 'voice':
            packs.append('voice-offline.zip')
        for name in packs:
            expected = {k:v for k,v in manifest.items() if ('paraformer' in k)==('offline' in name)}
            archive = root/'.cache'/name
            install(name,archive,args.from_dir)
            with zipfile.ZipFile(archive) as z:
                for key,h in expected.items():
                    dest = root/'voice'/key
                    if dest.exists():
                        if sha(dest) != h:
                            raise FileExistsError(f'Modified: {dest}')
                        continue
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    tmp = dest.with_suffix('.part')
                    with z.open(key) as src, tmp.open('wb') as dst:
                        shutil.copyfileobj(src,dst)
                    if sha(tmp)!=h:
                        raise ValueError(key)
                    tmp.replace(dest)
            print('Installed',len(expected),'files from',name)

if __name__ == '__main__':
    main()
