"""Restore and SHA-256 verify the archived original robot-project files. Python standard library only."""
from pathlib import Path
import argparse,hashlib,json,zipfile
ROOT=Path(__file__).resolve().parent

def main():
 ap=argparse.ArgumentParser(description=__doc__)
 ap.add_argument('--output',default='restored-materials',help='Destination directory (default: restored-materials)')
 ap.add_argument('--verify-only',action='store_true',help='Check all payloads without writing restored files')
 a=ap.parse_args();destination=Path(a.output).resolve()
 index=json.loads((ROOT/'archives/source_inventory.json').read_text(encoding='utf-8'))
 containers={};checked={};count=0
 try:
  for item in index['archives']:
   p=ROOT/item['path']
   if hashlib.sha256(p.read_bytes()).hexdigest()!=item['sha256']:raise ValueError('Archive checksum mismatch: '+str(p))
  for item in index['files']:
   relative=Path(item['path'])
   if relative.is_absolute() or '..' in relative.parts:raise ValueError('Unsafe original path: '+item['path'])
   h=item['sha256']
   if h not in checked:
    if 'repo_path' in item:data=(ROOT/item['repo_path']).read_bytes()
    else:
     arc=item['archive']
     if arc not in containers:containers[arc]=zipfile.ZipFile(ROOT/arc)
     data=containers[arc].read(item['entry'])
    if len(data)!=item['size'] or hashlib.sha256(data).hexdigest()!=h:raise ValueError('Payload checksum mismatch: '+item['path'])
    checked[h]=data if not a.verify_only else True
   if not a.verify_only:
    data=checked[h];target=destination/relative;target.parent.mkdir(parents=True,exist_ok=True)
    if target.exists() and hashlib.sha256(target.read_bytes()).hexdigest()!=h:raise ValueError('Refusing to overwrite a different existing file: '+str(target))
    target.write_bytes(data)
   count+=1
  print(('VERIFIED ' if a.verify_only else 'RESTORED ')+str(count)+' original files; '+str(len(checked))+' unique SHA-256 payloads')
 finally:
  for z in containers.values():z.close()
if __name__=='__main__':main()
