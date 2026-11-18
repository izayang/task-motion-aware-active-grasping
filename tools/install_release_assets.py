"""Install hash-checked weights from pinned upstream URLs or a private Release."""
import argparse, hashlib, json, shutil, subprocess, tempfile, urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

def digest(path):
    with path.open('rb') as stream:
        value=hashlib.sha256()
        for block in iter(lambda:stream.read(1024*1024),b''): value.update(block)
        return value.hexdigest()

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--from-dir',type=Path,help='Directory containing files downloaded through the browser')
    parser.add_argument('--check-only',action='store_true')
    parser.add_argument('--source',choices=['upstream','release'],default='upstream',
                        help='Download from the pinned author revision by default; release requires GitHub CLI authentication')
    args=parser.parse_args()
    spec=json.loads((ROOT/'environment/release_assets.json').read_text())
    for item in spec['assets']:
        target=ROOT/item['path']
        if target.exists() and target.stat().st_size==item['bytes'] and digest(target)==item['sha256']:
            print('OK',item['path']);continue
        if args.check_only:raise SystemExit('Missing or mismatched asset: '+item['path'])
        target.parent.mkdir(parents=True,exist_ok=True)
        with tempfile.TemporaryDirectory(prefix='download-',dir=target.parent) as directory:
            source=(args.from_dir/item['name']) if args.from_dir else Path(directory)/item['name']
            if args.from_dir is None and args.source=='upstream':
                print('Downloading from pinned author revision:',item['name'],flush=True)
                with urllib.request.urlopen(item['source_url'],timeout=60) as response, source.open('wb') as stream:
                    shutil.copyfileobj(response,stream,length=1024*1024)
            elif args.from_dir is None:
                subprocess.run(['gh','release','download',spec['tag'],'--repo',spec['repository'],
                                '--pattern',item['name'],'--dir',directory],check=True)
            if source.stat().st_size!=item['bytes'] or digest(source)!=item['sha256']:
                raise SystemExit('SHA-256 mismatch: '+str(source))
            shutil.copy2(source,Path(directory)/'verified')
            (Path(directory)/'verified').replace(target)
        print('Installed',item['path'])

if __name__=='__main__':main()
