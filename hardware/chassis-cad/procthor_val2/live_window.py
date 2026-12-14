import json,os,sys,tkinter as tk
from pathlib import Path
from PIL import Image,ImageTk
out=Path(sys.argv[1])
root=tk.Tk()
root.title('MuJoCo | ProcTHOR val_2 | LightNav-0.5')
label=tk.Label(root,text='Opening apartment and rover cameras...',width=0)
label.pack()
status=tk.StringVar(value='Left drag: orbit   |   Scroll: zoom   |   Space: pause')
tk.Label(root,textvariable=status,font=('Sans',12)).pack()
camera=dict(azimuth=45.,elevation=-25.,distance=2.,paused=False)
def send():
    tmp=out/'camera.tmp'
    tmp.write_text(json.dumps(camera))
    os.replace(tmp,out/'camera.json')
def down(e):
    global prev
    prev=e.x,e.y
def drag(e):
    global prev
    camera['azimuth']-=(e.x-prev[0])*.45
    camera['elevation']=max(-85,min(5,camera['elevation']-(e.y-prev[1])*.35))
    prev=e.x,e.y
    send()
def zoom(f):
    camera['distance']=max(.8,min(4.,camera['distance']*f));send()
def pause(e):
    camera['paused']=not camera['paused'];send()
label.bind('<Button-1>',down);label.bind('<B1-Motion>',drag)
label.bind('<Button-4>',lambda e:zoom(.88));label.bind('<Button-5>',lambda e:zoom(1.14))
root.bind('<space>',pause)
def close():
    (out/'close').touch()
    root.destroy()
root.protocol('WM_DELETE_WINDOW',close)
prev=(0,0)
last=0
def tick():
    global last
    p=out/'frame.jpg'
    if p.exists() and p.stat().st_mtime_ns!=last:
        last=p.stat().st_mtime_ns
        with Image.open(p) as im:label.photo=ImageTk.PhotoImage(im)
        label.configure(image=label.photo)
    root.after(65,tick)
send();tick();root.mainloop()
