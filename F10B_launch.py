"""Simulation launcher: manual wind or one recorded Open-Meteo snapshot."""
import argparse, datetime, json, math, pathlib, subprocess, sys, os
from urllib.parse import urlencode
from urllib.request import urlopen
ROOT=pathlib.Path(__file__).resolve().parent

def fetch(lat,lon):
    q=urlencode(dict(latitude=lat,longitude=lon,current='wind_speed_10m,wind_direction_10m',wind_speed_unit='ms',timezone='GMT'))
    with urlopen('https://api.open-meteo.com/v1/forecast?'+q,timeout=12) as r: raw=json.load(r)
    c=raw['current']; units=raw['current_units']
    if units['wind_speed_10m']!='m/s' or units['wind_direction_10m']!='°': raise ValueError('Unexpected weather units')
    s,d=float(c['wind_speed_10m']),float(c['wind_direction_10m'])
    now=datetime.datetime.now(datetime.timezone.utc)
    stamp=datetime.datetime.fromisoformat(c['time']).replace(tzinfo=datetime.timezone.utc)
    if abs((now-stamp).total_seconds())>3600: raise ValueError('Weather model timestamp outside one-hour window')
    if not math.isfinite(s) or s<0 or not math.isfinite(d) or not 0<=d<=360: raise ValueError('Invalid wind')
    return s,d,dict(provider='Open-Meteo',requested_lat=lat,requested_lon=lon,retrieved_utc=now.isoformat(),raw=raw)

def main():
    import tkinter as tk
    from tkinter import ttk,messagebox
    import threading
    root=tk.Tk(); root.title('SAILWINT | Simulation launcher'); root.geometry('540x620')
    fields={}
    for i,(name,default) in enumerate([('Latitude','54.18'),('Longitude','12.09'),('Deadline (s)','3600'),('Initial SOC (%)','80'),('Manual wind (m/s)','7'),('Manual wind from (deg)','270')]):
        ttk.Label(root,text=name).grid(row=i,column=0,padx=12,pady=8,sticky='w'); v=tk.StringVar(value=default); fields[name]=v; ttk.Entry(root,textvariable=v).grid(row=i,column=1,padx=12)
    mode=tk.StringVar(value='API snapshot'); ttk.Combobox(root,textvariable=mode,values=['API snapshot','API continuous','Manual','Controlled test'],state='readonly').grid(row=6,column=1,pady=8)
    ttk.Label(root,text='Weather source').grid(row=6,column=0,sticky='w',padx=12)
    refresh=tk.StringVar(value=os.environ.get('SAILWINT_WEATHER_INTERVAL','300')); ttk.Label(root,text='Refresh interval (s)').grid(row=7,column=0,sticky='w',padx=12); ttk.Entry(root,textvariable=refresh).grid(row=7,column=1)
    status=tk.StringVar(value='Controlled test uses synthetic wind changes; API continuous polls at the entered interval.'); ttk.Label(root,textvariable=status,wraplength=430).grid(row=9,column=0,columnspan=2,pady=12)
    save_report=tk.BooleanVar(value=True); open_report=tk.BooleanVar(value=True)
    ttk.Checkbutton(root,text='Save PDF to Desktop',variable=save_report).grid(row=10,column=0,columnspan=2,sticky='w',padx=12)
    ttk.Checkbutton(root,text='Open PDF after completion',variable=open_report).grid(row=11,column=0,columnspan=2,sticky='w',padx=12)
    def open_folder():
        try:
            from sailwint_desktop_reports import reports_folder
            os.startfile(str(reports_folder()))
        except Exception as exc: messagebox.showerror('Reports',str(exc))
    ttk.Button(root,text='Open Mission Reports',command=open_folder).grid(row=12,column=0,columnspan=2,pady=12)
    def start():
        try:
            lat,lon,deadline,soc,s,d=[float(v.get()) for v in fields.values()]
            if not all(map(math.isfinite,(lat,lon,deadline,soc,s,d))) or not (-89<lat<89 and -180<=lon<=180 and deadline>10 and 0<=soc<=100 and s>=0 and 0<=d<=360): raise ValueError('Invalid configuration')
            interval=float(refresh.get())
            if not math.isfinite(interval) or interval<1: raise ValueError('Refresh interval must be at least 1 second')
            selected=mode.get(); save_flag=str(int(save_report.get())); open_flag=str(int(open_report.get())); button.config(state='disabled'); status.set('Preparing startup...')
        except Exception as e: messagebox.showerror('Configuration',str(e)); return
        def work():
            try:
                ws,wd,meta=fetch(lat,lon) if selected in ('API snapshot','API continuous') else ((7.,270.,{'provider':'controlled simulation'}) if selected=='Controlled test' else (s,d,{'provider':'manual'}))
                folder=ROOT/'data'/'launcher'; folder.mkdir(parents=True,exist_ok=True)
                path=folder/(datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json'); path.write_text(json.dumps(dict(meta,wind_speed_mps=ws,wind_direction_deg=wd),indent=2),encoding='utf-8')
                root.after(0,lambda: launch(ws,wd,path,selected))
            except Exception as e: root.after(0,lambda msg=str(e): fail(msg))
        def fail(msg): status.set(msg); button.config(state='normal')
        def launch(ws,wd,path,selected):
            proc=None
            try:
                if not (ROOT/'F10B_interactive.py').is_file(): raise FileNotFoundError('F10B_interactive.py')
                if not (ROOT/'Launch_SAILWINT_QGC.ps1').is_file(): raise FileNotFoundError('Launch_SAILWINT_QGC.ps1')
                import socket
                with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
                    sock.bind(('127.0.0.1',14551))
                proc=subprocess.Popen([sys.executable,'-u',str(ROOT/'F10B_interactive.py'),'--run','--latitude',str(lat),'--longitude',str(lon),'--deadline',str(deadline),'--soc',str(soc),'--wind-speed',str(ws),'--wind-direction',str(wd)],cwd=ROOT,env=dict(os.environ,SAILWINT_WEATHER_MODE=selected,SAILWINT_WEATHER_FILE=str(path),SAILWINT_WEATHER_INTERVAL=str(interval),SAILWINT_DESKTOP_REPORT=save_flag,SAILWINT_OPEN_REPORT=open_flag),creationflags=subprocess.CREATE_NEW_CONSOLE)
                qgc=subprocess.Popen(['powershell.exe','-NoProfile','-ExecutionPolicy','Bypass','-File',str(ROOT/'Launch_SAILWINT_QGC.ps1')],cwd=ROOT,creationflags=subprocess.CREATE_NEW_CONSOLE)
                status.set(f'Launched: {ws:.2f} m/s from {wd:.0f}°. Weather saved: {path.name}. Check both consoles.')
            except Exception as e:
                if proc is not None: proc.terminate()
                fail(str(e))
        threading.Thread(target=work,daemon=True).start()
    button=ttk.Button(root,text='Launch simulator + QGC',command=start); button.grid(row=8,column=0,columnspan=2,pady=12)
    root.mainloop()
if __name__=='__main__': main()
