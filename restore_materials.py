"""Restore and SHA-256 verify all archived robot-project files. Python standard library only."""
from pathlib import Path
import argparse,hashlib,json,zipfile,tempfile
ROOT=Path(__file__).resolve().parent

def checked_data(item,containers):
 if 'repo_path' in item:return (ROOT/item['repo_path']).read_bytes()
 return containers[item['archive']].read(item['entry'])

def main():
 ap=argparse.ArgumentParser(description=__doc__)
 ap.add_argument('--output',default='restored-materials',help='Destination directory')
 ap.add_argument('--verify-only',action='store_true',help='Check all payloads without restoring files')
 a=ap.parse_args();destination=Path(a.output).resolve()
 index=json.loads((ROOT/'archives/source_inventory.json').read_text(encoding='utf-8'))
 containers={};temporary=[];checked=set();count=0
 try:
  for item in index['archives']:
   if 'chunks' in item:
    stream=tempfile.TemporaryFile();temporary.append(stream);digest=hashlib.sha256();total=0
    for chunk in item['chunks']:
     data=(ROOT/chunk['path']).read_bytes()
     if len(data)!=chunk['size'] or hashlib.sha256(data).hexdigest()!=chunk['sha256']:raise ValueError('Chunk checksum mismatch: '+chunk['path'])
     stream.write(data);digest.update(data);total+=len(data)
    if total!=item['size'] or digest.hexdigest()!=item['sha256']:raise ValueError('Reassembled archive mismatch: '+item['path'])
    stream.seek(0);containers[item['path']]=zipfile.ZipFile(stream)
   else:
    p=ROOT/item['path'];data=p.read_bytes()
    if len(data)!=item['size'] or hashlib.sha256(data).hexdigest()!=item['sha256']:raise ValueError('Archive checksum mismatch: '+item['path'])
    containers[item['path']]=zipfile.ZipFile(p)
  for item in index['files']:
   relative=Path(item['path'])
   if relative.is_absolute() or '..' in relative.parts:raise ValueError('Unsafe original path: '+item['path'])
   h=item['sha256'];data=None
   if h not in checked:
    data=checked_data(item,containers)
    if len(data)!=item['size'] or hashlib.sha256(data).hexdigest()!=h:raise ValueError('Payload checksum mismatch: '+item['path'])
    checked.add(h)
   if not a.verify_only:
    if data is None:data=checked_data(item,containers)
    target=destination/relative;target.parent.mkdir(parents=True,exist_ok=True)
    if target.exists() and hashlib.sha256(target.read_bytes()).hexdigest()!=h:raise ValueError('Refusing to overwrite a different file: '+str(target))
    target.write_bytes(data)
   count+=1
  print(('VERIFIED ' if a.verify_only else 'RESTORED ')+str(count)+' original files; '+str(len(checked))+' unique SHA-256 payloads')
 finally:
  for z in containers.values():z.close()
  for stream in temporary:stream.close()
if __name__=='__main__':main()
