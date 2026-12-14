import csv,json,math,os,sys,time,tkinter as tk
from bisect import bisect_right
from pathlib import Path
from PIL import Image,ImageTk
out=Path(sys.argv[1])
rows=list(csv.DictReader((out/'drive_telemetry.csv').open()))
times=[float(r['t_s']) for r in rows]
root=tk.Tk();root.title('MuJoCo | 3030 行驶诊断 | ProcTHOR val_2')
label=tk.Label(root,text='载入同步诊断视图…');label.pack()
bar=tk.Frame(root);bar.pack(fill='x')
playing=False;clock=0;last=None;editing=False
cfg=dict(index=len(rows)-1,azimuth=40.,elevation=-32.,distance=2.)
def send():
    tmp=out/'debug-control.tmp';tmp.write_text(json.dumps(cfg));os.replace(tmp,out/'debug-control.json')
def seek(v):
    global playing
    i=int(float(v))
    if i!=cfg['index']:
        cfg['index']=i;send()
def play(*args):
    global playing,clock
    if not playing and cfg['index']==len(rows)-1:slider.set(0);cfg['index']=0
    playing=not playing;clock=time.monotonic()-times[cfg['index']];button.configure(text='暂停' if playing else '播放')
def scrub(e):
    global playing
    playing=False;button.configure(text='播放')
def end():
    scrub(None);slider.set(len(rows)-1);seek(len(rows)-1)
button=tk.Button(bar,text='播放',command=play);button.pack(side='left')
tk.Button(bar,text='定位停车现场',command=end).pack(side='left')
slider=tk.Scale(bar,from_=0,to=len(rows)-1,orient='horizontal',showvalue=False,command=seek)
slider.set(len(rows)-1);slider.pack(side='left',expand=True,fill='x');slider.bind('<Button-1>',scrub,add='+')
root.bind('<space>',play)
def down(e):
    global prev
    prev=(e.x,e.y)
def drag(e):
    global prev
    cfg['azimuth']-=(e.x-prev[0])*.45;cfg['elevation']=min(5,max(-85,cfg['elevation']-(e.y-prev[1])*.35));prev=(e.x,e.y);send()
def zoom(f):cfg['distance']=min(4,max(.8,cfg['distance']*f));send()
label.bind('<Button-1>',down);label.bind('<B1-Motion>',drag);label.bind('<Button-4>',lambda e:zoom(.88));label.bind('<Button-5>',lambda e:zoom(1.14))
def tick():
    global last,playing
    if playing:
        i=min(len(rows)-1,max(0,bisect_right(times,time.monotonic()-clock)-1))
        slider.set(i);seek(i)
        if i==len(rows)-1:scrub(None)
    p=out/'debug.jpg'
    if p.exists() and p.stat().st_mtime_ns!=last:
        last=p.stat().st_mtime_ns
        with Image.open(p) as im:label.img=ImageTk.PhotoImage(im)
        label.configure(image=label.img)
    root.after(60,tick)
def close():(out/'debug-close').touch();root.destroy()
root.protocol('WM_DELETE_WINDOW',close);send();tick();root.mainloop()
