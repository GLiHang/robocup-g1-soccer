#!/usr/bin/python3
"""Package real source files and verify the resulting ZIP."""
import hashlib,json,stat,zipfile
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
EXCLUDED={'build','devel','install','.venv','.git','__pycache__','.pytest_cache'}

def main():
 target=ROOT.parent/(ROOT.name+'.zip');manifest={};links=[]
 paths=sorted(p for p in ROOT.rglob('*') if not any(part in EXCLUDED for part in p.relative_to(ROOT).parts) and p.suffix not in {'.pyc','.pyo'})
 for path in paths:
  if path.is_symlink():links.append(str(path.relative_to(ROOT)))
 if links:raise RuntimeError('Source links must be replaced by real files: '+str(links))
 for path in paths:
  if path.is_file() and path.name!='CONTENTS.sha256':manifest[str(path.relative_to(ROOT))]=hashlib.sha256(path.read_bytes()).hexdigest()
 (ROOT/'CONTENTS.sha256').write_text(''.join(value+'  '+name+'\n' for name,value in manifest.items()))
 with zipfile.ZipFile(str(target),'w',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as archive:
  for path in paths:
   if path.is_file() and path.name!='CONTENTS.sha256':archive.write(str(path),str(Path(ROOT.name)/path.relative_to(ROOT)))
  archive.write(str(ROOT/'CONTENTS.sha256'),ROOT.name+'/CONTENTS.sha256')
 with zipfile.ZipFile(str(target)) as archive:
  bad=archive.testzip()
  if bad:raise RuntimeError('ZIP integrity failed: '+bad)
  for name,expected in manifest.items():
   info=archive.getinfo(ROOT.name+'/'+name)
   if stat.S_ISLNK(info.external_attr>>16):raise RuntimeError('ZIP contains symlink: '+name)
   if hashlib.sha256(archive.read(info)).hexdigest()!=expected:raise RuntimeError('Mismatch: '+name)
 print(json.dumps(dict(zip=str(target),files=len(manifest)+1,bytes=target.stat().st_size,sha256=hashlib.sha256(target.read_bytes()).hexdigest(),source_links=0),indent=2))

if __name__=='__main__':main()
