import os, subprocess, shutil, tempfile
from pathlib import Path

def desktop():
    value=subprocess.check_output(['powershell.exe','-NoProfile','-Command',"[Console]::OutputEncoding=[System.Text.Encoding]::UTF8; [Environment]::GetFolderPath('Desktop')"],encoding='utf-8-sig').strip()
    if not value or not Path(value).is_dir(): raise RuntimeError('Desktop not found')
    return Path(value)

def reports_folder():
    p=desktop()/'SAILWINT Mission Reports'; p.mkdir(exist_ok=True); return p

def deliver(pdf):
    pdf=Path(pdf)
    if os.environ.get('SAILWINT_DESKTOP_REPORT','1')!='1': return None
    folder=reports_folder()
    target=folder/('SAILWINT_Mission_'+pdf.parent.name+'.pdf')
    with pdf.open('rb') as f:
        if f.read(5)!=b'%PDF-': raise ValueError('Invalid PDF header')
    fd,tmp=tempfile.mkstemp(dir=folder,suffix='.tmp'); os.close(fd)
    try:
        shutil.copyfile(pdf,tmp)
        os.replace(tmp,target)
    finally:
        if os.path.exists(tmp): os.unlink(tmp)
    print('DESKTOP REPORT READY:',target,flush=True)
    if os.environ.get('SAILWINT_OPEN_REPORT','1')=='1':
        try: os.startfile(str(target))
        except OSError as exc: print('PDF OPEN FAILED:',exc,flush=True)
    return target
